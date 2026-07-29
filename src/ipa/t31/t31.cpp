/* SPDX-License-Identifier: LGPL-2.1-or-later */
/* Copyright (C) 2026 Bob Lobllm */
/* Ingenic T31 image algorithms. */

#include <algorithm>
#include <cmath>
#include <ctype.h>
#include <errno.h>
#include <fstream>
#include <map>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <string>

#include <linux/t31-isp.h>

#include <libcamera/base/log.h>

#include <libcamera/control_ids.h>
#include <libcamera/framebuffer.h>

#include <libcamera/ipa/ipa_interface.h>
#include <libcamera/ipa/ipa_module_info.h>
#include <libcamera/ipa/t31_ipa_interface.h>

#include "libcamera/internal/mapped_framebuffer.h"

namespace libcamera {

LOG_DEFINE_CATEGORY(IPAT31)

namespace {

std::string trim(const std::string &value)
{
	std::string::size_type first = 0;
	while (first < value.size() &&
	       std::isspace(static_cast<unsigned char>(value[first])))
		++first;

	std::string::size_type last = value.size();
	while (last > first &&
	       std::isspace(static_cast<unsigned char>(value[last - 1])))
		--last;

	return value.substr(first, last - first);
}

bool parseNumber(const std::string &text, double *value)
{
	char *end = NULL;
	const char *start = text.c_str();
	*value = std::strtod(start, &end);
	return end != start && trim(std::string(end)).empty() &&
	       std::isfinite(*value);
}

/* GC2053 analogue-gain control values are table indices, not linear gains.
 * This is sensor control characterization from the GPL GC2053 driver, not ISP
 * image tuning.  Keeping the logarithmic transfer function here lets AE move
 * by a bounded exposure ratio instead of crawling one uneven table entry at a
 * time.
 */
/* clang-format off */
static const uint32_t gc2053GainLog2Q16[] = {
	0, 5776, 11553, 17330, 23450, 29570, 36240, 42910,
	49580, 57187, 64793, 72266, 79739, 88754, 97768, 106442,
	115115, 122907, 130699, 138382, 146065, 154815, 163565, 171002,
	178439, 186777, 195116, 202863, 210610, 216774, 222937, 229100,
	236816, 244531, 252603, 260674, 268190, 275706, 283977, 292248,
	300872, 309495, 317963, 326431, 334373, 342315, 350616, 358918,
	366834, 374750, 382687, 390624, 399464, 408304, 416945, 421145,
	440355, 444858,
};
/* clang-format on */

struct AeRatio {
	uint32_t numerator;
	uint32_t denominator;
};

constexpr AeRatio boundedAeRatio(uint32_t numerator, uint32_t denominator)
{
	return static_cast<uint64_t>(numerator) * 5 >
			       static_cast<uint64_t>(denominator) * 6
		       ? AeRatio{ 6, 5 }
	       : static_cast<uint64_t>(numerator) * 5 <
			       static_cast<uint64_t>(denominator) * 4
		       ? AeRatio{ 4, 5 }
		       : AeRatio{ numerator, denominator };
}

/* In particular, low histogram bins must not truncate the upward step to 1x. */
static_assert(boundedAeRatio(60, 1).numerator == 6 &&
		      boundedAeRatio(60, 1).denominator == 5,
	      "dark-frame AE ratio must retain a 20 percent upward step");
static_assert(boundedAeRatio(60, 200).numerator == 4 &&
		      boundedAeRatio(60, 200).denominator == 5,
	      "bright-frame AE ratio must retain a 20 percent downward step");
static_assert(boundedAeRatio(60, 58).numerator == 60 &&
		      boundedAeRatio(60, 58).denominator == 58,
	      "in-range AE ratios must not be quantized");

/* Transitional MDNS oracle, split by the four bounded parameter families in
 * ABI v7. These 160 words were measured from the physical linear GC2053 path
 * (capture 193, daylight at three integration lines / gain index 11), contain
 * no addresses, and are intentionally owned by the IPA
 * rather than the kernel. This is marked technical debt: tisp_mdns_* already
 * gives us names for the underlying controls, and this table must be replaced
 * incrementally by a gain-aware sensor-noise/motion model that synthesizes the
 * same typed fields. Keeping the known-good endpoint now lets us validate the
 * history routing and quantify each later generated substitution.
 */
/* clang-format off */
static const uint32_t gc2053MdnsReference[] = {
	0x00000002, 0x78441010, 0x000014f1, 0xff0200b4, 0x00080000, 0x04300780, 0x00000000, 0x78431010,
	0x000014f0, 0xff0200b4, 0x00000008, 0x04380778, 0x00000003, 0x78441010, 0x000014f0, 0xff0200b4,
	0x00080008, 0x04300778, 0x00000001, 0x78431010, 0x000014f1, 0xff0200b4, 0x00000000, 0x001c0018,
	0x00240020, 0x00070006, 0x00090008, 0x00000000, 0x0a0a0a0a, 0x00008e8e, 0x00000100, 0x80808080,
	0x80808080, 0x80807e7c, 0x80808080, 0x00000104, 0x80808080, 0x80808080, 0x80808080, 0x80808080,
	0x00000106, 0x80808080, 0x80808080, 0x80808080, 0x80808080, 0x00000130, 0x80808080, 0x80808080,
	0x80808080, 0x80808080, 0x00000002, 0x80808080, 0x80808080, 0xff023059, 0xc0b38005, 0xe0dbd5cd,
	0xf5f0ebe6, 0xfafafafa, 0xc0b38005, 0xe0dbd5cd, 0xf5f0ebe6, 0xfafafafa, 0xc0b38005, 0xe0dbd5cd,
	0xf5f0ebe6, 0xfafafafa, 0xc0b38005, 0xe0dbd5cd, 0xf5f0ebe6, 0xfafafafa, 0xc0b38005, 0xe0dbd5cd,
	0xf5f0ebe6, 0xfafafafa, 0x00141402, 0x00d214e1, 0x000000ff, 0x00000509, 0x00000000, 0x00000509,
	0x00000000, 0x00000000, 0xa9a9a9a9, 0xa9a9a9a9, 0x77a9a9a9, 0x00001345, 0xa9a9a9a9, 0xa9a9a9a9,
	0x77a9a9a9, 0x00131345, 0x00281e14, 0x000000dc, 0x00000000, 0x00281e14, 0x000000dc, 0x00000000,
	0x07070707, 0x07070707, 0x04070707, 0x00000000, 0x00004300, 0x00008080, 0x00000000, 0x80808080,
	0x80808080, 0x80808080, 0x80808080, 0x00000000, 0x80808080, 0x80808080, 0x80808080, 0x80808080,
	0x00000000, 0x80808080, 0x80808080, 0x80808080, 0x80808080, 0x00000000, 0x80808080, 0x80808080,
	0x80808080, 0x80808080, 0x00000001, 0x00808080, 0x00000000, 0xffff3141, 0x00141400, 0x00c20aff,
	0x000000ff, 0x09091480, 0x00000000, 0x00000000, 0x0017ffa1, 0x00060000, 0x021003c0, 0x00000000,
	0xffffffff, 0xffffffff, 0xffffffff, 0x00ffffff, 0xffffffff, 0xffffffff, 0xffffffff, 0x00ffffff,
	0x001e140a, 0x000000c8, 0x00000000, 0x001e140a, 0x000000c8, 0x00000001, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x1e140a80, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00200040,
};
/* clang-format on */

/* Transitional ADR/defog endpoint measured from the physical GC2053 path.
 * It is deliberately userspace-owned: the kernel exposes only a fixed,
 * bounded register layout. This remains technical debt until the IPA derives
 * all 572 values from scene statistics and an open local-tone algorithm.
 */
/* clang-format off */
static const uint32_t gc2053LocalContrastReference[] = {
	0x00000000, 0x00000000, 0x00000000, 0x006c0000, 0x014400d8, 0x021c01b0, 0x02f40288, 0x03cc0360,
	0x00000438, 0x006b0000, 0x014100d6, 0x021701ac, 0x02ed0282, 0x03c30358, 0x0499042e, 0x056e0504,
	0x064205d8, 0x071606ac, 0x00000780, 0x00210010, 0x00440032, 0x006b0057, 0x00970081, 0x00c800af,
	0x010100e4, 0x01440121, 0x0194016a, 0x01fb01c4, 0x0287023b, 0x036802e8, 0x05cf042b, 0x00440022,
	0x008e0068, 0x00dc00b4, 0x01310106, 0x018e015f, 0x01f401c0, 0x0264022a, 0x02e302a2, 0x03730328,
	0x041a03c3, 0x04e10478, 0x05d70555, 0x071a066c, 0x08da07eb, 0x0c630a4f, 0x000010dc, 0x00000000,
	0x01010000, 0x03020202, 0x04040303, 0x07060505, 0x0b0a0908, 0x0d0d0c0b, 0x0d0d0d0d, 0x00000000,
	0x01010000, 0x03020202, 0x04040303, 0x07060505, 0x0a090807, 0x0d0d0c0b, 0x0d0d0d0d, 0x00000000,
	0x01010000, 0x02020201, 0x04030303, 0x07060504, 0x0a0a0908, 0x0a0a0a0a, 0x0a0a0a0a, 0x00000000,
	0x01010000, 0x02020201, 0x04030303, 0x07060505, 0x0b0b0908, 0x0b0b0b0b, 0x0b0b0b0b, 0x00000000,
	0x00000000, 0x01000000, 0x02010101, 0x02020202, 0x03030303, 0x03030303, 0x03030303, 0x0000f241,
	0x1010100d, 0x101e0a10, 0x28201808, 0x3c3c3c3c, 0x003c0038, 0x04030304, 0x03030303, 0x00181008,
	0x00201c0a, 0x07060505, 0x00804020, 0x00201a08, 0x00000203, 0x00100c04, 0x0000041f, 0x00050506,
	0x00806040, 0x00201c05, 0x00060505, 0x00804020, 0x20201810, 0x00060505, 0x00804020, 0x20201812,
	0x00ab0054, 0x7b7b7be3, 0x808080e1, 0x828282de, 0x848484dc, 0x878787dc, 0x878787dc, 0x888888d9,
	0x888888d9, 0x858585dc, 0x818181de, 0x838383de, 0x898989d9, 0x8c8c8cd9, 0x8d8d8dd9, 0x8e8e8ed6,
	0x8e8e8ed6, 0x8f8f8fd6, 0x8c8c8cd9, 0x8c8c8cd9, 0x878787dc, 0xabababcf, 0xbebebed9, 0xbcbcbcd9,
	0xb0b0b0d1, 0x9c9c9cd1, 0x8d8d8dd9, 0x838383de, 0x878787dc, 0x8f8f8fd6, 0x8c8c8cd9, 0xd7d7d7e3,
	0xe3e3e3e6, 0xd8d8d8e3, 0xd5d5d5e3, 0xa7a7a7cc, 0x868686dc, 0x838383de, 0x969696d4, 0x8b8b8bd9,
	0x7a7a7ae3, 0xd4d4d4e3, 0xe5e5e5e6, 0xd5d5d5e3, 0xadadadcf, 0x939393d6, 0x828282de, 0xa4a4a4cf,
	0xa7a7a7cc, 0xa1a1a1cf, 0x8a8a8ad9, 0xd8d8d8e3, 0xd5d5d5e3, 0xa1a1a1cf, 0x8a8a8ad9, 0x838383de,
	0x8a8a8ad9, 0xa0a0a0d1, 0xafafafd1, 0xbfbfbfdc, 0xbababad6, 0xe4e4e4e6, 0xbebebed9, 0x8a8a8ad9,
	0x747474e6, 0x868686dc, 0x7e7e7ee1, 0x8f8f8fd6, 0xa8a8a8cc, 0xb9b9b9d6, 0xbcbcbcd9, 0xd3d3d3e3,
	0xa0a0a0d1, 0x898989d9, 0x7b7b7be3, 0x777777e6, 0x858585dc, 0x9b9b9bd1, 0xadadadcf, 0xc1c1c1dc,
	0xbbbbbbd9, 0xbfbfbfdc, 0x939393d6, 0x838383de, 0x737373e6, 0x8b8b8bd9, 0x878787dc, 0x9e9e9ed1,
	0x979797d4, 0xbfbfbfdc, 0xb8b8b8d6, 0xb2b2b2d1, 0x898989d9, 0x7d7d7de1, 0x727272e6, 0xb6b6b6d4,
	0x8a8a8ad9, 0xa1a1a1cf, 0xa6a6a6cf, 0xbcbcbcd9, 0xb9b9b9d6, 0xb5b5b5d4, 0x838383de, 0x787878e6,
	0x737373e6, 0xcccccce1, 0x919191d6, 0x9f9f9fd1, 0x8d8d8dd9, 0xa8a8a8cc, 0xb4b4b4d4, 0xbebebed9,
	0xb6b6b6d4, 0xafafafd1, 0x9e9e9ed1, 0xb1b1b1d1, 0x868686dc, 0x929292d6, 0x8f8f8fd6, 0xa1a1a1cf,
	0xb2b2b2d1, 0xbcbcbcd9, 0xc3c3c3de, 0xcdcdcde1, 0xabababcc, 0x969696d4, 0x939393d6, 0xa1a1a1cf,
	0xa0a0a0d1, 0xa8a8a8cc, 0xa0a0a0d1, 0xa7a7a7cc, 0x9a9a9ad4, 0x888888d9, 0x9b9b9bd1, 0x9e9e9ed1,
	0xcdcdcde1, 0xafafafd1, 0xb0b0b0d1, 0xb4b4b4d4, 0x979797d4, 0x7b7b7be3, 0x7b7b7be3, 0x787878e6,
	0x808080e1, 0xa5a5a5cf, 0xb5b5b5d4, 0xa4a4a4cf, 0x999999d4, 0xadadadcf, 0xb7b7b7d6, 0x767676e6,
	0x767676e6, 0x808080e1, 0x878787dc, 0x8e8e8ed6, 0xa1a1a1cf, 0x9c9c9cd1, 0x969696d4, 0xa4a4a4cf,
	0xb4b4b4d4, 0x858585dc, 0x868686dc, 0xa5a5a5cf, 0x929292d6, 0x919191d6, 0x8e8e8ed6, 0x939393d6,
	0x969696d4, 0x9e9e9ed1, 0xa8a8a8cc, 0x999999d4, 0x959595d4, 0x8d8d8dd9, 0x9e9e9ed1, 0x949494d4,
	0x898989d9, 0x919191d6, 0x949494d6, 0x878787dc, 0x8d8d8dd9, 0x010e0140, 0x010e0000, 0x032a021c,
	0x00000438, 0x01400000, 0x03c00280, 0x06400500, 0x00000780, 0x03f60042, 0x07300050, 0x00420021,
	0x00c60083, 0x018e0108, 0x03200215, 0x06230428, 0x0000081c, 0x06000600, 0x06000600, 0x06000600,
	0x06000600, 0x00000400, 0x0075003a, 0x014c00e4, 0x02d101cb, 0x04ca0393, 0x076005a7, 0x003e091a,
	0x00f6007e, 0x0209016b, 0x03f00317, 0x05da0501, 0x093c078b, 0x00940049, 0x01ce0124, 0x03b50296,
	0x055c048b, 0x07d1062e, 0x004a0974, 0x01290096, 0x02a601d9, 0x049203c9, 0x06340563, 0x097807d6,
	0x00540029, 0x00e800a8, 0x01a80128, 0x03290229, 0x06230429, 0x002f081c, 0x00ba005f, 0x01520106,
	0x029c01f6, 0x04cf03c3, 0x088a06ac, 0x007b003d, 0x015f00ef, 0x02fc01f0, 0x04ee03cc, 0x077c05c8,
	0x00390930, 0x00df0073, 0x01bb0145, 0x037802b9, 0x059504b7, 0x090e0751, 0x0055002a, 0x00e900a9,
	0x01aa0129, 0x032e022b, 0x062a0430, 0x00480822, 0x011f0092, 0x028701c3, 0x048003a4, 0x06250553,
	0x096e07c9, 0x00810040, 0x017500fc, 0x032a021b, 0x050e040a, 0x079505e6, 0x00290944, 0x00a80054,
	0x012800e8, 0x022901a8, 0x04290329, 0x081c0623, 0x00720038, 0x014000dc, 0x02ac01b1, 0x04ad0368,
	0x074a058c, 0x00330908, 0x00c90067, 0x0176011f, 0x02f90241, 0x05320442, 0x08cc06ff, 0x0080003f,
	0x016e00f9, 0x031d020f, 0x050503f9, 0x078d05dd, 0x002d093e, 0x00b3005b, 0x014100fa, 0x026a01d5,
	0x04960386, 0x0864067d, 0x00730039, 0x014500df, 0x02b901bb, 0x04b70378, 0x07510595, 0x0039090e,
	0x00e10074, 0x01c10148, 0x038102c1, 0x059b04bd, 0x09120756, 0x00650032, 0x011900c5, 0x022d016d,
	0x042002e2, 0x06eb051a, 0x003608bc, 0x00d3006d, 0x01930130, 0x03330275, 0x05650483, 0x08ee0729,
	0x008c0045, 0x01af0115, 0x0383026d, 0x0542046f, 0x07bd0616, 0x00420964, 0x01080086, 0x02450192,
	0x04460356, 0x0601052c, 0x095607ab, 0x00860042, 0x01920108, 0x03560245, 0x052c0446, 0x07ab0601,
	0x003a0956, 0x00e40075, 0x01cb014c, 0x039302d1, 0x05a704ca, 0x091a0760, 0x014000a0, 0x03330266,
	0x04cd0400, 0x0000059a, 0x0f3c14c3, 0x0af90caa, 0x08b309b5, 0x072307dc, 0x05f30682, 0x04fd0572,
	0x042f0492, 0x037d03d3, 0x02e0032c, 0x02550299, 0x01d70215, 0x0165019d, 0x00fc012f, 0x009a00ca,
	0x0040006c, 0x00000015, 0x00800000, 0x02000100, 0x06000400, 0x0e000a00, 0x00000f00, 0x00070007,
	0x00090008, 0x000a0009, 0x0008000a, 0x00400020, 0x00c00080, 0x01800100, 0x03000200, 0x06000400,
	0x00000800, 0x06060505, 0x08070706, 0x0b090908, 0x00000000, 0x00000000, 0x01010000, 0x01010101,
	0x02020202, 0x04030303, 0x04040404, 0x04040404, 0x00000000, 0x00000000, 0x00000000, 0x01010000,
	0x01010101, 0x02020201, 0x02020202, 0x02020202, 0x00000000, 0x00000000, 0x01010000, 0x01010101,
	0x02010101, 0x02020202, 0x02020202, 0x02020202, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x01000000, 0x01010101, 0x02020201,
	0x03030302, 0x03030303, 0x03030303, 0x03030303, 0x00400020, 0x00c00080, 0x01800100, 0x03000200,
	0x06000400, 0x00000800, 0x06060505, 0x08070706, 0x0b090908, 0x004a0000, 0x008e006f, 0x00c100a9,
	0x00ec00d7, 0x01840100, 0x037b024c, 0x00310000, 0x00750054, 0x00b00093, 0x00e600cb, 0x01be0100,
	0x05470308, 0x00200000, 0x00600040, 0x00a00080, 0x00e000c0, 0x02000100, 0x08000400, 0x00150000,
	0x004f0031, 0x0092006f, 0x00da00b5, 0x024c0100, 0x0c200547, 0x000e0000, 0x00410025, 0x00850061,
	0x00d400ab, 0x02a40100, 0x126106f7, 0x04000400, 0x08000600, 0x00000800, 0x03d403d4, 0x03d403d4,
	0x000003d4, 0x00090900, 0x015e009d, 0x03f90260,
};
/* clang-format on */

uint32_t scaleGc2053Gain(uint32_t current, uint32_t numerator,
			 uint32_t denominator)
{
	current = std::min<uint32_t>(current,
				     sizeof(gc2053GainLog2Q16) /
						     sizeof(gc2053GainLog2Q16[0]) -
					     1);
	double ratio = static_cast<double>(numerator) / denominator;
	double wanted = gc2053GainLog2Q16[current] +
			std::log(ratio) / std::log(2.0) * 65536.0;
	wanted = std::max(0.0, std::min(444858.0, wanted));

	uint32_t best = 0;
	double bestError = std::abs(wanted - gc2053GainLog2Q16[0]);
	for (uint32_t index = 1;
	     index < sizeof(gc2053GainLog2Q16) /
			     sizeof(gc2053GainLog2Q16[0]);
	     ++index) {
		double error = std::abs(wanted - gc2053GainLog2Q16[index]);
		if (error >= bestError)
			continue;
		best = index;
		bestError = error;
	}
	return best;
}

} /* namespace */

class IPAT31 : public ipa::t31::IPAT31Interface
{
public:
	IPAT31()
		: exposure_(1120), gain_(0), digitalGainQ16_(1U << 16),
		  initialExposure_(1120), initialGain_(0),
		  initialDigitalGainQ16_(1U << 16),
		  frameCount_(0), autoExposure_(true),
		  gammaConfigured_(false), redGainQ16_(1U << 16),
		  blueGainQ16_(1U << 16), autoWhiteBalance_(true),
		  blackLevelConfigured_(false), ccmConfigured_(false), bcshConfigured_(false),
		  pipelineConfigured_(false), filtersConfigured_(false),
		  gammaExponent_(0.5), aeTarget_(112), aeTargetHighGain_(112),
		  brightness_(0.0),
		  contrast_(1.0), saturation_(1.0), toneToeSlope_(1.0),
		  toneLowKnot_(0.25), toneHighKnot_(0.75), toneWhiteLevel_(1.0),
		  brightnessControl_(0.0), contrastControl_(1.0),
		  saturationControl_(1.0), denoiseStrength_(1.0),
		  sharpness_(0.5), sdnsGaussianBasis_(false),
		  mdnsReferenceProfile_(false), localContrastReferenceProfile_(false),
		  awbRedCalibrationQ16_(1U << 16),
		  awbBlueCalibrationQ16_(1U << 16)
	{
		for (unsigned int index = 0; index < 9; ++index)
			ccm_[index] = index % 4 == 0 ? 1.0 : 0.0;
		for (unsigned int index = 0;
		     index < T31_BCSH_SATURATION_POINTS; ++index)
			saturationCurve_[index] = 1.0;
		for (unsigned int index = 0; index < T31_BLACK_LEVEL_CHANNELS; ++index)
			blackLevel_[index] = 64.0;
	}

	int init(const IPASettings &settings,
		 const IPACameraSensorInfo &sensorInfo,
		 const ControlInfoMap &sensorControls,
		 ControlInfoMap *ipaControls) override;
	int start() override { return 0; }
	void stop() override {}

	int configure(const ipa::t31::IPAConfigInfo &configInfo,
		      const std::map<unsigned int, IPAStream> &streamConfig,
		      ControlInfoMap *ipaControls) override;
	void mapBuffers(const std::vector<IPABuffer> &buffers) override;
	void unmapBuffers(const std::vector<unsigned int> &ids) override;
	void queueRequest(uint32_t frame, const ControlList &controls) override;
	int fillParams(uint32_t frame, uint32_t bufferId, bool initial,
		       uint32_t *bytesused) override;
	void processStats(uint32_t frame, uint32_t statsBufferId,
			  uint32_t paramsBufferId) override;

private:
	int processStatistics(const struct t31_isp_stats *stats,
			      unsigned int paramsId, bool initial);

	std::map<unsigned int, FrameBuffer> buffers_;
	std::map<unsigned int, MappedFrameBuffer> mappings_;
	uint32_t exposure_;
	uint32_t gain_;
	uint32_t digitalGainQ16_;
	uint32_t initialExposure_;
	uint32_t initialGain_;
	uint32_t initialDigitalGainQ16_;
	unsigned int frameCount_;
	bool autoExposure_;
	bool gammaConfigured_;
	uint32_t redGainQ16_;
	uint32_t blueGainQ16_;
	bool autoWhiteBalance_;
	bool blackLevelConfigured_;
	bool ccmConfigured_;
	bool bcshConfigured_;
	bool pipelineConfigured_;
	bool filtersConfigured_;
	double gammaExponent_;
	uint32_t aeTarget_;
	uint32_t aeTargetHighGain_;
	double brightness_;
	double contrast_;
	double saturation_;
	double saturationCurve_[T31_BCSH_SATURATION_POINTS];
	double toneToeSlope_;
	double toneLowKnot_;
	double toneHighKnot_;
	double toneWhiteLevel_;
	double brightnessControl_;
	double contrastControl_;
	double saturationControl_;
	double denoiseStrength_;
	double sharpness_;
	bool sdnsGaussianBasis_;
	bool mdnsReferenceProfile_;
	bool localContrastReferenceProfile_;
	uint32_t awbRedCalibrationQ16_;
	uint32_t awbBlueCalibrationQ16_;
	double blackLevel_[T31_BLACK_LEVEL_CHANNELS];
	double ccm_[9];
};

int IPAT31::init(const IPASettings &settings,
		 [[maybe_unused]] const IPACameraSensorInfo &sensorInfo,
		 [[maybe_unused]] const ControlInfoMap &sensorControls,
		 ControlInfoMap *ipaControls)
{
	ControlInfoMap::Map controlsMap;
	controlsMap.emplace(&controls::AeEnable,
			    ControlInfo{ false, true, true });
	controlsMap.emplace(&controls::AwbEnable,
			    ControlInfo{ false, true, true });
	controlsMap.emplace(&controls::Brightness,
			    ControlInfo{ -1.0f, 1.0f, 0.0f });
	controlsMap.emplace(&controls::Contrast,
			    ControlInfo{ 0.0f, 4.0f, 1.0f });
	controlsMap.emplace(&controls::Saturation,
			    ControlInfo{ 0.0f, 4.0f, 1.0f });
	*ipaControls = ControlInfoMap(std::move(controlsMap), controls::controls);
	if (settings.configurationFile.empty()) {
		LOG(IPAT31, Warning) << "No sensor tuning configuration; using generic defaults";
		return 0;
	}

	std::ifstream file(settings.configurationFile.c_str());
	if (!file.is_open()) {
		LOG(IPAT31, Error) << "Cannot open tuning configuration "
				   << settings.configurationFile;
		return -ENOENT;
	}

	std::string line;
	unsigned int lineNumber = 0;
	while (std::getline(file, line)) {
		++lineNumber;
		std::string::size_type comment = line.find('#');
		if (comment != std::string::npos)
			line.erase(comment);
		line = trim(line);
		if (line.empty())
			continue;

		std::string::size_type separator = line.find('=');
		if (separator == std::string::npos) {
			LOG(IPAT31, Error) << settings.configurationFile << ':'
					   << lineNumber << ": expected key=value";
			return -EINVAL;
		}

		const std::string key = trim(line.substr(0, separator));
		double value;
		if (!parseNumber(trim(line.substr(separator + 1)), &value)) {
			LOG(IPAT31, Error) << settings.configurationFile << ':'
					   << lineNumber << ": invalid number";
			return -EINVAL;
		}

		if (key == "gamma_exponent" && value > 0.1 && value <= 2.0) {
			gammaExponent_ = value;
		} else if (key == "ae_target" && value >= 16.0 && value <= 240.0) {
			aeTarget_ = static_cast<uint32_t>(value + 0.5);
		} else if (key == "ae_target_high_gain" &&
			   value >= 16.0 && value <= 240.0) {
			aeTargetHighGain_ = static_cast<uint32_t>(value + 0.5);
		} else if (key == "initial_exposure_lines" &&
			   value >= 1.0 && value <= 1346.0) {
			initialExposure_ = static_cast<uint32_t>(value + 0.5);
		} else if (key == "initial_analogue_gain_index" &&
			   value >= 0.0 && value <= 57.0) {
			initialGain_ = static_cast<uint32_t>(value + 0.5);
		} else if (key == "initial_digital_gain" &&
			   value >= 1.0 && value <= 4.0) {
			initialDigitalGainQ16_ = static_cast<uint32_t>(
				value * 65536.0 + 0.5);
		} else if (key == "awb_red_calibration" && value >= 0.25 && value <= 4.0) {
			awbRedCalibrationQ16_ = static_cast<uint32_t>(value * 65536.0 + 0.5);
		} else if (key == "awb_blue_calibration" && value >= 0.25 && value <= 4.0) {
			awbBlueCalibrationQ16_ = static_cast<uint32_t>(value * 65536.0 + 0.5);
		} else if (key.compare(0, 12, "black_level_") == 0 &&
			   value >= 0.0 && value <= 1023.0) {
			static const char *names[T31_BLACK_LEVEL_CHANNELS] = {
				"black_level_r", "black_level_gr", "black_level_gb",
				"black_level_b", "black_level_ir"
			};
			unsigned int index;
			for (index = 0; index < T31_BLACK_LEVEL_CHANNELS; ++index)
				if (key == names[index]) {
					blackLevel_[index] = value;
					break;
				}
			if (index == T31_BLACK_LEVEL_CHANNELS) {
				LOG(IPAT31, Error) << settings.configurationFile << ':'
						   << lineNumber << ": unknown black-level channel: "
						   << key;
				return -EINVAL;
			}
		} else if (key == "brightness" && value >= -1.0 && value <= 1.0) {
			brightness_ = value;
		} else if (key == "contrast" && value >= 0.0 && value <= 4.0) {
			contrast_ = value;
		} else if (key == "saturation" && value >= 0.0 && value <= 4.0) {
			saturation_ = value;
		} else if (key.size() == 17 &&
			   key.compare(0, 16, "saturation_curve") == 0 &&
			   key[16] >= '0' && key[16] <= '3' &&
			   value >= 0.0 && value <= 2.0) {
			saturationCurve_[key[16] - '0'] = value;
		} else if (key == "denoise_strength" && value >= 0.0 && value <= 1.0) {
			denoiseStrength_ = value;
		} else if (key == "sharpness" && value >= 0.0 && value <= 2.0) {
			sharpness_ = value;
		} else if (key == "sdns_gaussian_basis" &&
			   (value == 0.0 || value == 1.0)) {
			sdnsGaussianBasis_ = value != 0.0;
		} else if (key == "mdns_reference_profile" &&
			   (value == 0.0 || value == 1.0)) {
			mdnsReferenceProfile_ = value != 0.0;
		} else if (key == "local_contrast_reference_profile" &&
			   (value == 0.0 || value == 1.0)) {
			localContrastReferenceProfile_ = value != 0.0;
		} else if (key == "tone_toe_slope" && value >= 0.0 && value <= 4.0) {
			toneToeSlope_ = value;
		} else if (key == "tone_low_knot" && value > 0.0 &&
			   value < toneHighKnot_) {
			toneLowKnot_ = value;
		} else if (key == "tone_high_knot" && value > toneLowKnot_ &&
			   value < 1.0) {
			toneHighKnot_ = value;
		} else if (key == "tone_white_level" && value >= 0.5 &&
			   value <= 1.0) {
			toneWhiteLevel_ = value;
		} else if (key.size() == 7 && key.compare(0, 5, "ccm_m") == 0 &&
			   key[5] >= '0' && key[5] <= '2' &&
			   key[6] >= '0' && key[6] <= '2' &&
			   value >= -8.0 && value < 8.0) {
			unsigned int row = key[5] - '0';
			unsigned int column = key[6] - '0';
			ccm_[row * 3 + column] = value;
		} else {
			LOG(IPAT31, Error) << settings.configurationFile << ':'
					   << lineNumber << ": unknown key or value out of range: "
					   << key;
			return -EINVAL;
		}
	}

	LOG(IPAT31, Info) << "Loaded " << settings.configurationFile
			  << ": gamma exponent " << gammaExponent_
			  << ", AE target " << aeTarget_
			  << ", initial exposure/gain " << initialExposure_
			  << '/' << initialGain_ << '/'
			  << static_cast<double>(initialDigitalGainQ16_) / 65536.0
			  << ", AWB calibration Q16 " << awbRedCalibrationQ16_
			  << '/' << awbBlueCalibrationQ16_
			  << ", BCS " << brightness_ << '/' << contrast_
			  << '/' << saturation_ << ", saturation curve "
			  << saturationCurve_[0] << '/' << saturationCurve_[1]
			  << '/' << saturationCurve_[2] << '/'
			  << saturationCurve_[3] << ", tone " << toneToeSlope_
			  << '/' << toneLowKnot_ << '/' << toneHighKnot_
			  << '/' << toneWhiteLevel_
			  << ", denoise/sharpness " << denoiseStrength_
			  << '/' << sharpness_ << ", SDNS Gaussian basis "
			  << sdnsGaussianBasis_ << ", MDNS reference profile "
			  << mdnsReferenceProfile_ << ", local-contrast reference profile "
			  << localContrastReferenceProfile_;
	return 0;
}

void IPAT31::mapBuffers(const std::vector<IPABuffer> &buffers)
{
	for (const IPABuffer &buffer : buffers) {
		auto inserted = buffers_.emplace(std::piecewise_construct,
						 std::forward_as_tuple(buffer.id),
						 std::forward_as_tuple(buffer.planes));
		MappedFrameBuffer mapping(&inserted.first->second,
					  MappedFrameBuffer::MapFlag::ReadWrite);

		if (!mapping.isValid()) {
			LOG(IPAT31, Error) << "Failed to map buffer " << buffer.id
					   << ": " << strerror(mapping.error());
			buffers_.erase(inserted.first);
			continue;
		}
		mappings_.emplace(buffer.id, std::move(mapping));
	}
}

void IPAT31::unmapBuffers(const std::vector<unsigned int> &ids)
{
	for (unsigned int id : ids) {
		auto mapping = mappings_.find(id);
		if (mapping == mappings_.end())
			continue;
		mappings_.erase(mapping);
		buffers_.erase(id);
	}
}

int IPAT31::configure(
	[[maybe_unused]] const ipa::t31::IPAConfigInfo &configInfo,
	[[maybe_unused]] const std::map<unsigned int, IPAStream> &streamConfig,
	ControlInfoMap *ipaControls)
{
	/* Every configured stream starts from a complete generated state.  Static
	 * tuning is filled synchronously by fillParams() so the pipeline can queue
	 * it before video STREAMON; frame events remain asynchronous.
	 */
	frameCount_ = 0;
	exposure_ = initialExposure_;
	gain_ = initialGain_;
	digitalGainQ16_ = initialDigitalGainQ16_;
	gammaConfigured_ = false;
	blackLevelConfigured_ = false;
	ccmConfigured_ = false;
	bcshConfigured_ = false;
	pipelineConfigured_ = false;
	filtersConfigured_ = false;
	redGainQ16_ = 1U << 16;
	blueGainQ16_ = 1U << 16;
	brightnessControl_ = 0.0;
	contrastControl_ = 1.0;
	saturationControl_ = 1.0;
	/* The control contract is stable across reconfiguration. */
	(void)ipaControls;
	return 0;
}

void IPAT31::queueRequest([[maybe_unused]] uint32_t frame,
			  const ControlList &requestControls)
{
	if (const auto value = requestControls.get(controls::AeEnable))
		autoExposure_ = *value;
	if (const auto value = requestControls.get(controls::AwbEnable))
		autoWhiteBalance_ = *value;
	if (const auto control = requestControls.get(controls::Brightness)) {
		double value = *control;
		if (value != brightnessControl_) {
			brightnessControl_ = value;
			bcshConfigured_ = false;
		}
	}
	if (const auto control = requestControls.get(controls::Contrast)) {
		double value = *control;
		if (value != contrastControl_) {
			contrastControl_ = value;
			bcshConfigured_ = false;
		}
	}
	if (const auto control = requestControls.get(controls::Saturation)) {
		double value = *control;
		if (value != saturationControl_) {
			saturationControl_ = value;
			bcshConfigured_ = false;
		}
	}
}

int IPAT31::fillParams([[maybe_unused]] uint32_t frame, uint32_t bufferId,
		       bool initial, uint32_t *bytesused)
{
	struct t31_isp_stats initialStats = {};

	if (!initial)
		return -EINVAL;
	initialStats.abi_version = T31_ISP_ABI_VERSION;
	initialStats.size = sizeof(initialStats);
	int ret = processStatistics(&initialStats, bufferId, true);
	*bytesused = ret ? 0 : sizeof(struct t31_isp_params);
	return ret;
}

void IPAT31::processStats(uint32_t frame,
			  uint32_t statsId, uint32_t paramsId)
{
	auto statsMapping = mappings_.find(statsId);
	auto paramsMapping = mappings_.find(paramsId);
	if (statsMapping == mappings_.end() || paramsMapping == mappings_.end()) {
		LOG(IPAT31, Error) << "Missing mapped statistics or parameter buffer";
		paramsComputed.emit(frame, statsId, paramsId, 0);
		return;
	}
	if (statsMapping->second.planes().empty() ||
	    paramsMapping->second.planes().empty() ||
	    statsMapping->second.planes()[0].size() < sizeof(struct t31_isp_stats) ||
	    paramsMapping->second.planes()[0].size() < sizeof(struct t31_isp_params)) {
		LOG(IPAT31, Error) << "Statistics or parameter buffer is too small";
		paramsComputed.emit(frame, statsId, paramsId, 0);
		return;
	}

	const struct t31_isp_stats *stats =
		reinterpret_cast<const struct t31_isp_stats *>(
			statsMapping->second.planes()[0].data());
	if (stats->abi_version != T31_ISP_ABI_VERSION ||
	    stats->size != sizeof(*stats)) {
		LOG(IPAT31, Error) << "Statistics ABI mismatch";
		paramsComputed.emit(frame, statsId, paramsId, 0);
		return;
	}

	int ret = processStatistics(stats, paramsId, false);
	paramsComputed.emit(stats->sequence, statsId, paramsId,
			    ret ? 0 : sizeof(struct t31_isp_params));
}

int IPAT31::processStatistics(const struct t31_isp_stats *stats,
			      unsigned int paramsId, bool initial)
{
	auto paramsMapping = mappings_.find(paramsId);
	if (paramsMapping == mappings_.end() ||
	    paramsMapping->second.planes().empty() ||
	    paramsMapping->second.planes()[0].size() < sizeof(struct t31_isp_params)) {
		if (initial)
			LOG(IPAT31, Error)
				<< "Initial params buffer " << paramsId
				<< " is absent or too small (need "
				<< sizeof(struct t31_isp_params) << ")";
		return -EINVAL;
	}

	/* Use a histogram mean for the first open AE loop.  It is deliberately
	 * damped and updated every third frame; later tuning can replace this
	 * policy without changing the kernel ABI or pipeline handler.
	 */
	uint64_t weighted = 0;
	uint64_t samples = 0;
	for (unsigned int bin = 0; bin < T31_AE_HIST_BINS; ++bin) {
		weighted += static_cast<uint64_t>(stats->ae_histogram[bin]) * bin;
		samples += stats->ae_histogram[bin];
	}
	const uint32_t mean = samples ? weighted / samples : 0;
	/* At the sensor ceiling, a higher histogram target trades unavoidable
	 * high-gain noise for useful IR-off visibility. Once digital gain is back
	 * at unity and analogue gain has headroom, smoothly return to the cleaner
	 * IR-illuminated target. This is based only on current controls, not a
	 * day/night table or knowledge of the board's LED state.
	 */
	double highGainWeight = std::max(
		std::max(0.0, (static_cast<double>(gain_) - 52.0) / 5.0),
		(static_cast<double>(digitalGainQ16_) / 65536.0) - 1.0);
	highGainWeight = std::min(1.0, highGainWeight);
	const uint32_t target = static_cast<uint32_t>(
		aeTarget_ + (static_cast<double>(aeTargetHighGain_) - aeTarget_) * highGainWeight + 0.5);
	ControlList metadata(controls::controls);
	bool aeConverged = autoExposure_ &&
			   (stats->valid & T31_STATS_VALID_AE) &&
			   mean > target - 4 && mean < target + 4;
	metadata.set(controls::AeState,
		     autoExposure_ ? (aeConverged ? controls::AeStateConverged
						  : controls::AeStateSearching)
				   : controls::AeStateIdle);
	metadata.set(controls::Brightness,
		     static_cast<float>(brightnessControl_));
	metadata.set(controls::Contrast,
		     static_cast<float>(contrastControl_));
	metadata.set(controls::Saturation,
		     static_cast<float>(saturationControl_));
	if (!initial)
		metadataReady.emit(stats->sequence, metadata);
	bool cadence = !(++frameCount_ % 3);
	bool updateSensor = initial;
	bool updateDigitalGain = initial;
	if (samples && (stats->valid & T31_STATS_VALID_AE) && autoExposure_ &&
	    cadence &&
	    (mean <= target - 4 || mean >= target + 4)) {
		/* Limit each correction to 20 percent. Prefer exposure time while it
		 * remains available, then move through the sensor's discrete gain
		 * table.
		 */
		AeRatio ratio = boundedAeRatio(target, std::max(mean, 1U));
		uint32_t numerator = ratio.numerator;
		uint32_t denominator = ratio.denominator;
		/* Preserve the bounded ratio exactly.  Computing
		 * denominator * 120 / 100 first truncates 1.2 to 1.0 for dark
		 * histogram means below five.  With the daylight profile's
		 * four-line starting exposure that made AE unable to leave its
		 * initial state in an indoor scene.  Express the limits as the
		 * reduced rational values 6/5 and 4/5 instead.
		 */

		uint32_t nextExposure = exposure_;
		uint32_t nextGain = gain_;
		uint32_t nextDigitalGainQ16 = digitalGainQ16_;
		if (mean < target) {
			nextExposure = std::min<uint32_t>(1346,
							  (static_cast<uint64_t>(exposure_) * numerator +
							   denominator / 2) /
								  denominator);
			if (nextExposure == exposure_ && nextExposure == 1346) {
				nextGain = scaleGc2053Gain(gain_, numerator,
							   denominator);
				if (nextGain == gain_ && gain_ == 57)
					nextDigitalGainQ16 = std::min<uint32_t>(
						4U << 16,
						(static_cast<uint64_t>(digitalGainQ16_) *
							 numerator +
						 denominator / 2) /
							denominator);
			}
		} else if (digitalGainQ16_ > (1U << 16)) {
			nextDigitalGainQ16 = std::max<uint32_t>(
				1U << 16,
				(static_cast<uint64_t>(digitalGainQ16_) * numerator +
				 denominator / 2) /
					denominator);
		} else if (gain_) {
			nextGain = scaleGc2053Gain(gain_, numerator, denominator);
		} else {
			nextExposure = std::max<uint32_t>(1,
							  (static_cast<uint64_t>(exposure_) * numerator +
							   denominator / 2) /
								  denominator);
		}

		updateSensor = updateSensor || nextExposure != exposure_ ||
			       nextGain != gain_;
		updateDigitalGain = updateDigitalGain ||
				    nextDigitalGainQ16 != digitalGainQ16_;
		exposure_ = nextExposure;
		gain_ = nextGain;
		digitalGainQ16_ = nextDigitalGainQ16;
	}

	bool updateWhiteBalance = false;
	if (cadence && autoWhiteBalance_ &&
	    (stats->valid & T31_STATS_VALID_AWB)) {
		struct AwbCandidate {
			double redGain;
			double blueGain;
			double luma;
		};
		AwbCandidate candidates[T31_AWB_GRID_WIDTH *
					T31_AWB_GRID_HEIGHT];
		unsigned int candidateCount = 0;
		double maximumLuma = 0.0;
		const double redCalibration =
			static_cast<double>(awbRedCalibrationQ16_) / 65536.0;
		const double blueCalibration =
			static_cast<double>(awbBlueCalibrationQ16_) / 65536.0;

		for (unsigned int row = 0; row < T31_AWB_GRID_HEIGHT; ++row) {
			for (unsigned int column = 0; column < T31_AWB_GRID_WIDTH;
			     ++column) {
				const struct t31_awb_cell &cell = stats->awb[row][column];
				if (!cell.samples || !cell.red_sum || !cell.green_sum ||
				    !cell.blue_sum)
					continue;

				double red = static_cast<double>(cell.red_sum) /
					     cell.samples;
				double green = static_cast<double>(cell.green_sum) /
					       cell.samples;
				double blue = static_cast<double>(cell.blue_sum) /
					      cell.samples;
				double redGain = green / red * redCalibration;
				double blueGain = green / blue * blueCalibration;
				double luma = (red + 2.0 * green + blue) / 4.0;

				/* Reject impossible chromaticities here; low and clipped
				 * cells are rejected after the frame-relative luma range is
				 * known.  Each remaining grid cell gets one vote so a bright
				 * lamp cannot outweigh a large neutral background.
				 */
				if (redGain < 0.5 || redGain > 4.0 ||
				    blueGain < 0.5 || blueGain > 4.0)
					continue;
				candidates[candidateCount++] = { redGain, blueGain, luma };
				maximumLuma = std::max(maximumLuma, luma);
			}
		}

		if (candidateCount && maximumLuma > 0.0) {
			/* Neutral surfaces illuminated by the same source form a dense
			 * cluster in log(R/G,B/G) space.  Select that cluster instead of
			 * averaging the whole scene: whole-frame gray-world interprets a
			 * warm lamp or a large colored object as an illuminant error and
			 * was the main cause of the washed-out, blue-shadow result.
			 */
			const double darkLimit = maximumLuma * 0.04;
			const double clipLimit = maximumLuma * 0.96;
			const double clusterRadius = 0.16;
			unsigned int best = candidateCount;
			unsigned int bestNeighbors = 0;
			for (unsigned int center = 0; center < candidateCount; ++center) {
				if (candidates[center].luma <= darkLimit ||
				    candidates[center].luma >= clipLimit)
					continue;
				unsigned int neighbors = 0;
				for (unsigned int index = 0; index < candidateCount; ++index) {
					if (candidates[index].luma <= darkLimit ||
					    candidates[index].luma >= clipLimit)
						continue;
					double dr = std::log(candidates[index].redGain /
							     candidates[center].redGain);
					double db = std::log(candidates[index].blueGain /
							     candidates[center].blueGain);
					if (dr * dr + db * db <=
					    clusterRadius * clusterRadius)
						++neighbors;
				}
				if (neighbors > bestNeighbors) {
					bestNeighbors = neighbors;
					best = center;
				}
			}

			double redLogSum = 0.0;
			double blueLogSum = 0.0;
			unsigned int selected = 0;
			if (best < candidateCount) {
				for (unsigned int index = 0; index < candidateCount; ++index) {
					if (candidates[index].luma <= darkLimit ||
					    candidates[index].luma >= clipLimit)
						continue;
					double dr = std::log(candidates[index].redGain /
							     candidates[best].redGain);
					double db = std::log(candidates[index].blueGain /
							     candidates[best].blueGain);
					if (dr * dr + db * db >
					    clusterRadius * clusterRadius)
						continue;
					redLogSum += std::log(candidates[index].redGain);
					blueLogSum += std::log(candidates[index].blueGain);
					++selected;
				}
			}

			/* A cluster smaller than four zones is not scene evidence.  In
			 * that case retain the previous gains instead of chasing an
			 * isolated saturated or strongly colored patch.
			 */
			if (selected >= 4) {
				const uint32_t minimum = 1U << 15;
				const uint32_t maximum = 4U << 16;
				uint32_t targetRed = std::max(minimum,
							      std::min(maximum, static_cast<uint32_t>(
											std::exp(redLogSum / selected) * 65536.0 + 0.5)));
				uint32_t targetBlue = std::max(minimum,
							       std::min(maximum, static_cast<uint32_t>(
											 std::exp(blueLogSum / selected) * 65536.0 + 0.5)));
				/* A half-step filter settles to 98% in six updates (18 frames)
			 * without exposing single-frame statistics noise directly.
			 */
				uint32_t nextRed = (redGainQ16_ + targetRed + 1) / 2;
				uint32_t nextBlue = (blueGainQ16_ + targetBlue + 1) / 2;

				updateWhiteBalance = nextRed != redGainQ16_ ||
						     nextBlue != blueGainQ16_;
				redGainQ16_ = nextRed;
				blueGainQ16_ = nextBlue;
			}
		}
	}

	/* Periodic settled-state telemetry must precede the no-update fast path so
	 * physical A/B captures remain self-describing after 3A has converged.
	 */
	if (initial || (!initial && stats->sequence && !(stats->sequence % 30)))
		LOG(IPAT31, Info) << "3A frame " << stats->sequence
				  << " mean " << mean << " exposure " << exposure_
				  << " gain index " << gain_
				  << " digital gain "
				  << static_cast<double>(digitalGainQ16_) / 65536.0
				  << " AWB Q16 " << redGainQ16_ << '/'
				  << blueGainQ16_
				  << " gate ae=" << autoExposure_
				  << " valid=0x" << std::hex << stats->valid
				  << std::dec << " samples=" << samples
				  << " cadence=" << cadence;

	if (!updateSensor && !updateDigitalGain && !updateWhiteBalance &&
	    gammaConfigured_ &&
	    blackLevelConfigured_ &&
	    ccmConfigured_ && bcshConfigured_ && pipelineConfigured_ &&
	    filtersConfigured_)
		return -EAGAIN;

	struct t31_isp_params *params =
		reinterpret_cast<struct t31_isp_params *>(
			paramsMapping->second.planes()[0].data());
	memset(params, 0, sizeof(*params));
	params->abi_version = T31_ISP_ABI_VERSION;
	params->size = sizeof(*params);
	/* Sequence zero is an explicit pre-stream transaction.  The kernel
	 * applies it as soon as the params queue starts, before video STREAMON.
	 */
	params->target_sequence = initial ? 0 : stats->sequence + 2;
	if (updateSensor) {
		params->update_mask |= T31_PARAMS_UPDATE_SENSOR;
		params->sensor_exposure_lines = exposure_;
		params->sensor_analogue_gain = gain_;
	}
	if (updateDigitalGain) {
		params->update_mask |= T31_PARAMS_UPDATE_DIGITAL_GAIN;
		params->digital_gain_q16 = digitalGainQ16_;
	}
	if (updateWhiteBalance) {
		params->update_mask |= T31_PARAMS_UPDATE_WHITE_BALANCE;
		params->white_balance_q16[0] = redGainQ16_;
		params->white_balance_q16[1] = 1U << 16;
		params->white_balance_q16[2] = blueGainQ16_;
	}
	if (!blackLevelConfigured_) {
		for (unsigned int index = 0; index < T31_BLACK_LEVEL_CHANNELS; ++index)
			params->black_level[index] = static_cast<uint16_t>(
				blackLevel_[index] + 0.5);
		params->update_mask |= T31_PARAMS_UPDATE_BLACK_LEVEL;
		blackLevelConfigured_ = true;
	}
	if (!gammaConfigured_) {
		/* Open power-law curve from the sensor configuration: y = x^e.
		 * This is generated here as typed tuning data and contains no values
		 * copied from a firmware tuning payload.
		 */
		for (unsigned int index = 0; index < T31_GAMMA_ENTRIES; ++index) {
			double x = static_cast<double>(index) /
				   (T31_GAMMA_ENTRIES - 1);
			params->gamma[index] = static_cast<uint16_t>(
				4095.0 * std::pow(x, gammaExponent_) + 0.5);
		}
		params->update_mask |= T31_PARAMS_UPDATE_GAMMA;
		gammaConfigured_ = true;
	}
	if (!ccmConfigured_) {
		for (unsigned int index = 0; index < 9; ++index) {
			double scaled = ccm_[index] * 1024.0;
			params->ccm_q10[index] = static_cast<int16_t>(
				scaled + (scaled >= 0.0 ? 0.5 : -0.5));
		}
		params->update_mask |= T31_PARAMS_UPDATE_CCM;
		ccmConfigured_ = true;
	}
	if (!pipelineConfigured_) {
		auto configureGrid = [](struct t31_stats_grid_params *grid,
					unsigned int xOffset, unsigned int yOffset,
					unsigned int columns, unsigned int rows,
					unsigned int cellWidth,
					unsigned int cellHeight) {
			grid->x_offset = xOffset;
			grid->y_offset = yOffset;
			grid->columns = columns;
			grid->rows = rows;
			std::fill(std::begin(grid->x_cell_width),
				  std::end(grid->x_cell_width), cellWidth);
			std::fill(std::begin(grid->y_cell_height),
				  std::end(grid->y_cell_height), cellHeight);
		};
		auto packPair = [](uint32_t low, uint32_t high) {
			return low | high << 16;
		};

		/* AE/AWB observe a mathematically uniform half-resolution 15x15
		 * partition. The high AE threshold is converted by the hardware writer's
		 * documented 2/3 transfer before packing.
		 */
		params->statistics.ae.enabled = 1;
		configureGrid(&params->statistics.ae.grid, 1, 1, 15, 15, 64, 36);
		params->statistics.ae.threshold_control =
			30U | (((230U * 2) / 3) << 8) | (1U << 16) | (1U << 20);
		params->statistics.awb.enabled = 1;
		configureGrid(&params->statistics.awb.grid, 1, 1, 15, 15, 64, 36);
		/* The Q8 ratio windows are an open Planckian-locus acceptance envelope.
		 * Their current endpoints remain IPA technical debt until the tuning
		 * parser supplies them directly from illuminant temperatures.
		 */
		params->statistics.awb.ratio_threshold[0] = packPair(16, 240);
		params->statistics.awb.ratio_threshold[1] = packPair(180, 822);
		params->statistics.awb.ratio_threshold[2] = packPair(256, 37);
		params->statistics.awb.ratio_threshold[3] = packPair(256, 442);
		params->statistics.awb.luma_frequency_control =
			10U | (240U << 8) | (1U << 16);

		params->statistics.af.enabled = 1;
		configureGrid(&params->statistics.af.grid, 3, 1, 8, 8, 238, 134);
		/* These bounded filter-bank words are derived from the binomial smoother
		 * and zero-sum second derivative used by the open AF metric. Keeping their
		 * encoder representation here is explicit IPA debt, not kernel policy.
		 */
		params->statistics.af.metric_control = 0x0000c831;
		params->statistics.af.threshold_control = 0;
		params->statistics.af.fir0[0] = 0x00800020;
		params->statistics.af.fir0[1] = 0x008000c0;
		params->statistics.af.fir0[2] = 0x00000020;
		params->statistics.af.fir1[0] = 0x07c007e0;
		params->statistics.af.fir1[1] = 0x07c000c0;
		params->statistics.af.fir1[2] = 0x000007e0;
		params->statistics.af.fir0_leading[0] = 0xff001000;
		params->statistics.af.fir0_leading[1] = 0x20c0ffe0;
		params->statistics.af.fir1_leading[0] = 0xff001000;
		params->statistics.af.fir1_leading[1] = 0x20c0ffe0;
		params->statistics.af.fir0_coring[0] = 0x01fe00ff;
		params->statistics.af.fir0_coring[1] = 0x00ff0010;
		params->statistics.af.fir1_coring[0] = 0x01fe00ff;
		params->statistics.af.fir1_coring[1] = 0x00ff0010;

		/* Full-range BT.601, generated in conventional signed Q10. */
		params->csc.enabled = 1;
		params->csc.luma_min = 0;
		params->csc.luma_max = 255;
		params->csc.chroma_min = 0;
		params->csc.chroma_max = 255;
		params->csc.chroma_offset = 128;
		const int16_t csc[] = {
			306,
			601,
			117,
			-173,
			-339,
			512,
			512,
			-429,
			-83,
		};
		std::copy(std::begin(csc), std::end(csc), params->csc.matrix_q10);

		/* Independently synthesized directional special-pixel baseline. These
		 * round values map one-for-one to tisp_dmsc_sp_d_par_cfg and deliberately
		 * live in the IPA until a scene/noise model replaces them.
		 */
		params->dmsc.enabled = 1;
		params->dmsc.mode = 8;
		params->dmsc.neighborhood_threshold = 10;
		params->dmsc.white_strength = 32;
		params->dmsc.black_strength = 32;
		params->dmsc.secondary_white_strength = 192;
		params->dmsc.secondary_black_strength = 192;
		params->dmsc.bright_threshold = 4095;
		params->dmsc.dark_threshold = 0;
		params->dmsc.white_slope_numerator = 1;
		params->dmsc.white_slope_denominator = 0;
		params->dmsc.black_slope_numerator = 1;
		params->dmsc.black_slope_denominator = 0;
		params->dmsc.edge_limit = 63;
		params->dmsc.v2_window5_threshold = 4095;
		params->dmsc.flat_threshold = 4;
		params->dmsc.flat_transition = 64;
		params->dmsc.flat_strength = 16;
		params->dmsc.overexposure_strength = 64;
		params->update_mask |= T31_PARAMS_UPDATE_STATISTICS |
				       T31_PARAMS_UPDATE_CSC | T31_PARAMS_UPDATE_DMSC;
		pipelineConfigured_ = true;
	}
	if (!bcshConfigured_) {
		double brightness = std::max(-1.0, std::min(1.0,
							    brightness_ + brightnessControl_));
		double contrast = std::min(4.0, contrast_ * contrastControl_);
		double saturation = std::min(4.0,
					     saturation_ * saturationControl_);
		double x0 = toneLowKnot_ * 1023.0;
		double x1 = toneHighKnot_ * 1023.0;
		double y0 = toneToeSlope_ * x0 + brightness * 1023.0;
		double y1;
		double slope0;
		double slope2;
		double white = toneWhiteLevel_ * 1023.0;

		y0 = std::max(0.0, std::min(1023.0, y0));
		y1 = y0 + contrast * (x1 - x0);
		y1 = std::max(y0, std::min(white, y1));
		slope0 = x0 > 0.0 ? y0 / x0 : 0.0;
		slope2 = x1 < 1023.0 ? (white - y1) / (1023.0 - x1) : 0.0;

		params->bcsh_curve_x[0] = static_cast<uint16_t>(x0 + 0.5);
		params->bcsh_curve_x[1] = static_cast<uint16_t>(x1 + 0.5);
		params->bcsh_curve_y[0] = static_cast<uint16_t>(y0 + 0.5);
		params->bcsh_curve_y[1] = static_cast<uint16_t>(y1 + 0.5);
		params->bcsh_curve_slope_q10[0] = static_cast<uint16_t>(
			std::min(16383.0, slope0 * 1024.0) + 0.5);
		params->bcsh_curve_slope_q10[1] = static_cast<uint16_t>(
			std::min(16383.0, contrast * 1024.0) + 0.5);
		params->bcsh_curve_slope_q10[2] = static_cast<uint16_t>(
			std::min(16383.0, slope2 * 1024.0) + 0.5);
		/* Tiziano BCSH offset identity. These six values remain marked IPA
		 * technical debt until their signed input/output convention is decoded.
		 */
		params->bcsh_offset_pair[0][0] = 1024;
		params->bcsh_offset_pair[0][1] = 1022;
		params->bcsh_offset_pair[1][0] = 1024;
		params->bcsh_offset_pair[1][1] = 1025;
		params->bcsh_offset_pair[2][0] = 1024;
		params->bcsh_offset_pair[2][1] = 1019;
		params->bcsh_saturation_threshold[0] = 11;
		params->bcsh_saturation_threshold[1] = 40;
		for (unsigned int index = 0;
		     index < T31_BCSH_SATURATION_POINTS; ++index)
			params->saturation_q16[index] = static_cast<uint32_t>(
				std::min(4.0, saturation * saturationCurve_[index]) *
					65536.0 +
				0.5);
		params->hue_q16 = 0;
		params->update_mask |= T31_PARAMS_UPDATE_BCSH;
		bcshConfigured_ = true;
	}
	if (!filtersConfigured_) {
		/* Generate the complete denoise and sharpen parameter banks here in
		 * userspace. The kernel ABI carries named, unpacked fields and the
		 * driver only validates and encodes them into MMIO registers.
		 */
		if (denoiseStrength_ > 0.0) {
			/* The T31 SDNS Gaussian engine uses sixteen piecewise rows. Generate
			 * a smooth reciprocal-square basis rather than retaining the vendor
			 * driver's fixed coefficient table. The four base breakpoints define
			 * increasing squared-distance regions; the slopes are simple Q16
			 * fractions and scale inversely with radius squared. This model is
			 * provisional pending impulse-chart fitting, but every value has an
			 * explicit mathematical source.
			 */
			static const unsigned int gaussianBaseX[4] = { 7, 15, 30, 51 };
			static const unsigned int gaussianSlopeDenominator[4] = {
				5, 8, 15, 48
			};
			double sdns = denoiseStrength_;
			params->sdns.enabled = 1;
			params->sdns.aa_motion_detection_option = 0;
			params->sdns.gradient_option = 1;
			params->sdns.standard_option = 1;
			params->sdns.gradient_zx_threshold = static_cast<uint16_t>(
				std::max(1.0, 2.0 * sdns) + 0.5);
			params->sdns.gradient_zy_threshold =
				params->sdns.gradient_zx_threshold;
			params->sdns.standard_threshold_low = static_cast<uint16_t>(
				2000.0 - 1000.0 * sdns + 0.5);
			params->sdns.standard_threshold_high = static_cast<uint16_t>(
				2500.0 + 500.0 * sdns + 0.5);
			for (unsigned int index = 0; index < 4; ++index)
				params->sdns.horizontal_motion_weight[index] =
					static_cast<uint8_t>(8.0 * sdns + 0.5);
			params->sdns.motion_segment_option = 1;
			for (unsigned int index = 0; index < 4; ++index)
				params->sdns.motion_count_threshold[index] =
					static_cast<uint8_t>(10 * (index + 1));
			params->sdns.gradient_detection_divisor = 1U << 19;
			params->sdns.dark_threshold = static_cast<uint8_t>(
				10.0 + 20.0 * sdns + 0.5);
			params->sdns.light_threshold = 255;
			params->sdns.horizontal_value_max = 16;
			params->sdns.sharpen_temporal_option = sdns >= 0.5 ? 5 : 4;
			params->sdns.average_threshold_low = static_cast<uint16_t>(
				4.0 * sdns + 0.5);
			params->sdns.average_threshold_high = static_cast<uint16_t>(
				2048.0 * sdns + 0.5);

			/* Generate monotone radius/noise curves. These formulae reproduce
			 * the physically useful core shape without retaining a register
			 * table. They are normalized policy and can later become gain-aware.
			 */
			for (unsigned int index = 0;
			     index < T31_SDNS_RADIUS_POINTS; ++index) {
				unsigned int motion;
				unsigned int detail;

				if (index == 0)
					motion = 5;
				else if (index == 1)
					motion = 7;
				else if (index < 7)
					motion = 10 + 5 * (index - 2);
				else
					motion = 40 + 10 * (index - 7);
				params->sdns.spatial_motion_threshold[index] = motion;
				params->sdns.motion_threshold[index] = motion;

				if (index == 0)
					detail = 16;
				else if (index == 1)
					detail = 32;
				else if (index == 2)
					detail = 60;
				else if (index == 3)
					detail = 80;
				else if (index < 7)
					detail = 120 + 40 * (index - 4);
				else if (index == 7)
					detail = 220;
				else if (index < 14)
					detail = 260 + 40 * (index - 8);
				else
					detail = 600;
				params->sdns.detail_threshold[index] = detail;
			}
			for (unsigned int index = 0;
			     index < T31_SDNS_STRENGTH_POINTS; ++index) {
				/* Radial strength follows an exponential noise-correlation
				 * envelope; temporal motion gets a slightly longer tail.
				 */
				unsigned int spatial = static_cast<unsigned int>(
					1.0 + 4.0 * std::exp(-index / 5.0) + 0.5);
				unsigned int motion = static_cast<unsigned int>(
					1.0 + 4.0 * std::exp(-index / 6.0) + 0.5);

				params->sdns.spatial_strength[index] =
					static_cast<uint8_t>(spatial * sdns + 0.5);
				params->sdns.motion_strength[index] =
					static_cast<uint8_t>(motion * sdns + 0.5);
				params->sdns.weight_threshold[index] = index < 14 ? static_cast<uint8_t>(32.0 * sdns + 0.5) : 0;
			}
			if (sdnsGaussianBasis_) {
				params->sdns.gaussian_basis_enabled = 1;
				for (unsigned int index = 0;
				     index < T31_SDNS_GAUSSIAN_Y_POINTS; ++index) {
					double y = 2.6 - index;
					params->sdns.gaussian_y_q16[index] =
						static_cast<uint32_t>(y * 65536.0 + 0.5);
				}
				for (unsigned int row = 0;
				     row < T31_SDNS_GAUSSIAN_ROWS; ++row) {
					unsigned int radiusSquared = (row + 1) * (row + 1);

					for (unsigned int segment = 0;
					     segment < T31_SDNS_GAUSSIAN_SEGMENTS;
					     ++segment) {
						unsigned int index = row *
									     T31_SDNS_GAUSSIAN_SEGMENTS +
								     segment;
						params->sdns.gaussian_x[index] =
							gaussianBaseX[segment] * radiusSquared;
						params->sdns.gaussian_k[index] =
							static_cast<uint16_t>(std::max(1.0,
										       65536.0 /
												       gaussianSlopeDenominator[segment] /
												       radiusSquared +
											       0.5));
					}
				}
				for (unsigned int index = 0;
				     index < T31_SDNS_HLINE_POINTS; ++index)
					params->sdns.hline_ramp[index] = index + 1;
			}

			/* A/B captures 037..041 isolated the low-light YDNS response. The
			 * three thresholds follow a noise-sigma envelope, while spatial and
			 * edge weights decrease as that envelope widens. These continuous
			 * curves reproduce the measured full-strength endpoint without a
			 * gain-index table or retained tuning payload. Capture 195 rejected
			 * transplanting the vendor's capture-193 packed YDNS endpoint: without
			 * the rest of its coupled pipeline it increased temporal noise.
			 */
			double profile = denoiseStrength_;
			params->ydns.enabled = 1;
			params->ydns.threshold[0] = static_cast<uint8_t>(
				16.0 + 64.0 * profile + 0.5);
			params->ydns.threshold[1] = static_cast<uint8_t>(
				30.0 + 120.0 * profile + 0.5);
			params->ydns.threshold[2] = static_cast<uint8_t>(
				40.0 + 160.0 * profile + 0.5);
			params->ydns.fusion_level = 0;
			params->ydns.fusion_min = static_cast<uint8_t>(
				100.0 * profile + 0.5);
			params->ydns.fusion_max = static_cast<uint8_t>(
				20.0 * profile + 0.5);
			uint8_t spatial = static_cast<uint8_t>(std::min(15.0,
									8.0 - 4.0 * profile + 0.5));
			for (unsigned int index = 0;
			     index < sizeof(params->ydns.spatial_weight); ++index)
				params->ydns.spatial_weight[index] = spatial;
			params->ydns.edge_weight = spatial;
			params->ydns.edge_mode = 1;
			params->ydns.edge_threshold = static_cast<uint8_t>(
				100.0 * profile + 0.5);
		}

		if (sharpness_ > 0.0) {
			static const uint8_t v1v2Nibbles[6] = { 0, 0, 2, 3, 3, 1 };
			static const uint8_t v1v2Coefficients[4] = { 0x10, 6, 1, 0 };
			static const uint8_t lumaLimits[6] = { 0xff, 0, 0xff, 0, 0xff, 3 };
			static const uint8_t slopes[4] = { 3, 1, 1, 0 };
			unsigned int threshold = static_cast<unsigned int>(
				std::max(4.0, 24.0 - 14.0 * sharpness_) + 0.5);

			params->sharpen.enabled = 1;
			params->sharpen.uu_mode = 1;
			params->sharpen.uu_config = 1;
			params->sharpen.uu_scope = 3;
			params->sharpen.slight_exposure_threshold = threshold;
			params->sharpen.slight_exposure_count = 3;
			params->sharpen.standard_scope_threshold = threshold;
			params->sharpen.standard_scope_mode = 3;
			params->sharpen.uu_min_strength = 0x108;
			params->sharpen.uu_threshold = threshold;
			params->sharpen.moving_uu_threshold = 5;
			params->sharpen.uu_reserved = 255;
			params->sharpen.moving_uu_strength = static_cast<uint8_t>(
				50.0 * sharpness_ + 0.5);
			params->sharpen.uu_strength = static_cast<uint8_t>(
				30.0 * sharpness_ + 0.5);
			params->sharpen.flat_standard_threshold = 2;
			params->sharpen.moving_flat_standard_threshold = 10;
			params->sharpen.flat_config = 0x3f;
			params->sharpen.flat_threshold = 8;
			params->sharpen.flat_min_threshold = 10;
			params->sharpen.moving_flat_threshold = 20;
			params->sharpen.moving_flat_min_threshold = 10;
			params->sharpen.v2_window5_threshold = 0x3fff;
			params->sharpen.v1_v2_config = 8;
			memcpy(params->sharpen.v1_v2_nibble, v1v2Nibbles,
			       sizeof(v1v2Nibbles));
			memcpy(params->sharpen.v1_v2_coefficient, v1v2Coefficients,
			       sizeof(v1v2Coefficients));
			memcpy(params->sharpen.luma_limit, lumaLimits,
			       sizeof(lumaLimits));
			params->sharpen.luma_limit_slope[0] = 0x3f;
			params->sharpen.luma_limit_slope[1] = 0x3f;
			for (unsigned int index = 0; index < T31_SP_NOISE_WEIGHTS;
			     ++index) {
				unsigned int fullWeight = index < 11 ? 32 : std::max(6U, 64U - 4U * index);
				params->sharpen.white_noise_weight[index] =
					static_cast<uint8_t>(fullWeight * sharpness_ + 0.5);
				params->sharpen.black_noise_weight[index] =
					static_cast<uint8_t>(32.0 * sharpness_ + 0.5);
			}
			for (unsigned int index = 0; index < T31_SP_STRENGTH_POINTS;
			     ++index) {
				uint16_t strength = static_cast<uint16_t>(
					(25.0 + 5.0 * index) * sharpness_ + 0.5);
				params->sharpen.white_strength[index] =
					strength;
				params->sharpen.black_strength[index] = strength;
			}
			memcpy(params->sharpen.uu_slope, slopes, sizeof(slopes));
			memcpy(params->sharpen.flat_slope, slopes, sizeof(slopes));
		}
		if (mdnsReferenceProfile_) {
			const uint32_t *word = gc2053MdnsReference;

			static_assert(sizeof(gc2053MdnsReference) / sizeof(uint32_t) ==
					      T31_MDNS_Y_3D_WORDS + T31_MDNS_Y_2D_WORDS +
						      T31_MDNS_C_3D_WORDS + T31_MDNS_C_2D_WORDS,
				      "MDNS reference family sizes changed");
			params->mdns.enabled = 1;
			params->mdns.top_function = 0x11111111;
			params->mdns.aux_function = 0x00f13101;
			params->mdns.debug = 0;
			memcpy(params->mdns.y_3d, word, sizeof(params->mdns.y_3d));
			word += T31_MDNS_Y_3D_WORDS;
			memcpy(params->mdns.y_2d, word, sizeof(params->mdns.y_2d));
			word += T31_MDNS_Y_2D_WORDS;
			memcpy(params->mdns.c_3d, word, sizeof(params->mdns.c_3d));
			word += T31_MDNS_C_3D_WORDS;
			memcpy(params->mdns.c_2d, word, sizeof(params->mdns.c_2d));
		}
		static_assert(sizeof(gc2053LocalContrastReference) / sizeof(uint32_t) ==
				      T31_LOCAL_CONTRAST_WORDS,
			      "local-contrast reference layout changed");
		if (localContrastReferenceProfile_) {
			params->local_contrast.enabled = 1;
			params->local_contrast.word_count =
				T31_LOCAL_CONTRAST_WORDS;
			memcpy(params->local_contrast.words,
			       gc2053LocalContrastReference,
			       sizeof(gc2053LocalContrastReference));
		}
		params->update_mask |= T31_PARAMS_UPDATE_SDNS |
				       T31_PARAMS_UPDATE_DENOISE |
				       T31_PARAMS_UPDATE_SHARPEN |
				       T31_PARAMS_UPDATE_MDNS |
				       T31_PARAMS_UPDATE_LOCAL_CONTRAST;
		filtersConfigured_ = true;
	}

	if (initial)
		LOG(IPAT31, Info) << "Filled pre-stream ISP parameters in buffer "
				  << paramsId << " with update mask "
				  << params->update_mask;

	if (params->update_mask & T31_PARAMS_UPDATE_GAMMA)
		LOG(IPAT31, Debug) << "Queued generated gamma curve for frame "
				   << params->target_sequence;
	if (params->update_mask & T31_PARAMS_UPDATE_CCM)
		LOG(IPAT31, Debug) << "Queued generated CCM for frame "
				   << params->target_sequence;
	if (params->update_mask & T31_PARAMS_UPDATE_BCSH)
		LOG(IPAT31, Debug) << "Queued generated BCSH curve for frame "
				   << params->target_sequence;
	if (params->update_mask & (T31_PARAMS_UPDATE_SDNS |
				   T31_PARAMS_UPDATE_DENOISE |
				   T31_PARAMS_UPDATE_SHARPEN))
		LOG(IPAT31, Debug) << "Queued denoise/sharpen controls for frame "
				   << params->target_sequence;
	if (updateWhiteBalance)
		LOG(IPAT31, Debug) << "AWB frame " << stats->sequence
				   << " red gain Q16 " << redGainQ16_
				   << " blue gain Q16 " << blueGainQ16_;
	return 0;
}

extern "C" {
const struct IPAModuleInfo ipaModuleInfo = {
	IPA_MODULE_API_VERSION,
	0,
	"t31",
	"t31",
};

IPAInterface *ipaCreate()
{
	return new IPAT31();
}
}

} /* namespace libcamera */
