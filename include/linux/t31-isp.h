/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
/* Copyright (C) 2026 Bob Lobllm */
#ifndef _UAPI_LINUX_T31_ISP_H
#define _UAPI_LINUX_T31_ISP_H

/* clang-format off */

#include <linux/types.h>
#include <linux/videodev2.h>

#define V4L2_META_FMT_T31_STATS  v4l2_fourcc('T', '3', 'S', 'T')
#define V4L2_META_FMT_T31_PARAMS v4l2_fourcc('T', '3', 'P', 'R')

#define T31_ISP_ABI_VERSION     12
#define T31_AE_HIST_BINS        256
#define T31_AE_GRID_WIDTH       15
#define T31_AE_GRID_HEIGHT      15
#define T31_AWB_GRID_WIDTH      15
#define T31_AWB_GRID_HEIGHT     15
#define T31_AF_GRID_WIDTH       8
#define T31_AF_GRID_HEIGHT      8
#define T31_GAMMA_ENTRIES       129
#define T31_LSC_ROWS            31
#define T31_LSC_COLUMNS         41
#define T31_LSC_CHANNELS        3
#define T31_BCSH_CURVE_POINTS   2
#define T31_BCSH_CURVE_SLOPES   3
#define T31_BCSH_SATURATION_POINTS 4
#define T31_SP_NOISE_WEIGHTS    16
#define T31_SP_STRENGTH_POINTS  4
#define T31_SP_SLOPE_POINTS     4
#define T31_BLACK_LEVEL_CHANNELS 5
#define T31_SDNS_RADIUS_POINTS   15
#define T31_SDNS_STRENGTH_POINTS 16
#define T31_SDNS_WEIGHT_POINTS   16
#define T31_SDNS_GAUSSIAN_Y_POINTS 3
#define T31_SDNS_GAUSSIAN_ROWS    16
#define T31_SDNS_GAUSSIAN_SEGMENTS 4
#define T31_SDNS_GAUSSIAN_POINTS  \
	(T31_SDNS_GAUSSIAN_ROWS * T31_SDNS_GAUSSIAN_SEGMENTS)
#define T31_SDNS_HLINE_POINTS     16
#define T31_MDNS_Y_3D_WORDS       77
#define T31_MDNS_Y_2D_WORDS       24
#define T31_MDNS_C_3D_WORDS       28
#define T31_MDNS_C_2D_WORDS       31
#define T31_LOCAL_CONTRAST_WORDS   572
#define T31_STATS_GRID_MAX_CELLS    15
#define T31_AF_FIR_WORDS             3
#define T31_AF_IIR_WORDS             4
#define T31_AF_EDGE_WORDS            2
#define T31_CSC_COEFFICIENTS          9

#define T31_STATS_VALID_AE      (1U << 0)
#define T31_STATS_VALID_AWB     (1U << 1)
#define T31_STATS_VALID_AF      (1U << 2)
#define T31_STATS_ERROR_CSI     (1U << 16)
#define T31_STATS_ERROR_VIC     (1U << 17)
#define T31_STATS_ERROR_DMA     (1U << 18)

struct t31_ae_cell {
	__u32 sum;
	__u32 samples;
};

struct t31_awb_cell {
	__u32 red_sum;
	__u32 green_sum;
	__u32 blue_sum;
	__u32 samples;
};

struct t31_af_cell {
	__u32 fir0;
	__u32 fir1;
	__u32 iir0;
	__u32 iir1;
	__u32 luma;
	__u32 highlights;
};

/* One decoded, frame-associated statistics buffer. */
struct t31_isp_stats {
	__u32 abi_version;
	__u32 size;
	__u32 sequence;
	__u32 valid;
	__u64 timestamp_ns;
	__u32 sensor_exposure_lines;
	/* log2(linear sensor analogue gain), Q16; unity is zero. */
	__u32 sensor_analogue_gain_log2_q16;
	__u32 ae_histogram[T31_AE_HIST_BINS];
	struct t31_ae_cell ae[T31_AE_GRID_HEIGHT][T31_AE_GRID_WIDTH];
	struct t31_awb_cell awb[T31_AWB_GRID_HEIGHT][T31_AWB_GRID_WIDTH];
	struct t31_af_cell af[T31_AF_GRID_HEIGHT][T31_AF_GRID_WIDTH];
};

#define T31_PARAMS_UPDATE_SENSOR        (1U << 0)
#define T31_PARAMS_UPDATE_DIGITAL_GAIN  (1U << 1)
#define T31_PARAMS_UPDATE_WHITE_BALANCE (1U << 2)
#define T31_PARAMS_UPDATE_CCM           (1U << 3)
#define T31_PARAMS_UPDATE_GAMMA         (1U << 4)
#define T31_PARAMS_UPDATE_LSC           (1U << 5)
#define T31_PARAMS_UPDATE_BCSH          (1U << 6)
#define T31_PARAMS_UPDATE_DENOISE       (1U << 7)
#define T31_PARAMS_UPDATE_SHARPEN       (1U << 8)
#define T31_PARAMS_UPDATE_BLACK_LEVEL   (1U << 9)
#define T31_PARAMS_UPDATE_SDNS          (1U << 10)
#define T31_PARAMS_UPDATE_MDNS          (1U << 11)
#define T31_PARAMS_UPDATE_LOCAL_CONTRAST (1U << 12)
#define T31_PARAMS_UPDATE_STATISTICS     (1U << 13)
#define T31_PARAMS_UPDATE_CSC            (1U << 14)
#define T31_PARAMS_UPDATE_DMSC           (1U << 15)

/* Measurement policy is userspace-owned. The driver turns these bounded
 * fields into the three statistic engines' register formats while retaining
 * ownership of all DMA addresses and completed-bank selection.
 */
struct t31_stats_grid_params {
	__u16 x_offset;
	__u8 columns;
	__u8 rows;
	__u16 y_offset;
	__u16 reserved;
	__u8 x_cell_width[T31_STATS_GRID_MAX_CELLS];
	__u8 y_cell_height[T31_STATS_GRID_MAX_CELLS];
	__u8 padding[2];
};

struct t31_ae_stats_params {
	__u8 enabled;
	__u8 reserved[3];
	struct t31_stats_grid_params grid;
	/* Packed threshold fields are bounded to the AE measurement block. */
	__u32 threshold_control;
};

struct t31_awb_stats_params {
	__u8 enabled;
	__u8 reserved[3];
	struct t31_stats_grid_params grid;
	__u32 ratio_threshold[4];
	__u32 luma_frequency_control;
};

struct t31_af_stats_params {
	__u8 enabled;
	__u8 reserved[3];
	struct t31_stats_grid_params grid;
	__u32 metric_control;
	__u32 threshold_control;
	__u32 fir0[T31_AF_FIR_WORDS];
	__u32 fir1[T31_AF_FIR_WORDS];
	__u32 iir0[T31_AF_IIR_WORDS];
	__u32 iir1[T31_AF_IIR_WORDS];
	__u32 fir0_leading[T31_AF_EDGE_WORDS];
	__u32 fir1_leading[T31_AF_EDGE_WORDS];
	__u32 fir0_coring[T31_AF_EDGE_WORDS];
	__u32 fir1_coring[T31_AF_EDGE_WORDS];
};

struct t31_statistics_params {
	struct t31_ae_stats_params ae;
	struct t31_awb_stats_params awb;
	struct t31_af_stats_params af;
};

/* Full-range/limited-range choice and the RGB-to-YUV matrix are image policy.
 * Coefficients are conventional signed Q10. The driver validates the sign
 * topology supported by this hardware encoder and packs coefficient magnitudes.
 */
struct t31_csc_params {
	__u8 enabled;
	__u8 luma_min;
	__u8 luma_max;
	__u8 chroma_min;
	__u8 chroma_max;
	__u8 chroma_offset;
	__u8 reserved[2];
	__s16 matrix_q10[T31_CSC_COEFFICIENTS];
	__u16 matrix_reserved;
};

/* The currently required directional special-pixel demosaic group, expressed
 * as the named quantities recovered from tisp_dmsc_sp_d_par_cfg. Userspace may
 * replace this initial mathematical baseline without changing kernel code.
 */
struct t31_dmsc_params {
	__u8 enabled;
	__u8 mode;
	__u16 neighborhood_threshold;
	__u16 white_strength;
	__u16 black_strength;
	__u16 secondary_white_strength;
	__u16 secondary_black_strength;
	__u16 bright_threshold;
	__u16 dark_threshold;
	__u16 white_slope_numerator;
	__u16 white_slope_denominator;
	__u16 black_slope_numerator;
	__u16 black_slope_denominator;
	__u16 edge_limit;
	__u16 v2_window5_threshold;
	__u16 flat_threshold;
	__u16 flat_transition;
	__u16 flat_strength;
	__u16 overexposure_strength;
};

/* ADR/defog policy is owned by userspace. The register layout is fixed in the
 * driver, while these words are generated or selected by the IPA and cannot
 * redirect DMA or address unrelated ISP blocks.
 */
struct t31_local_contrast_params {
	__u8 enabled;
	__u8 reserved[3];
	__u32 word_count;
	__u32 words[T31_LOCAL_CONTRAST_WORDS];
};

/* Temporal/spatial motion denoise. The four parameter-family boundaries and
 * the top-level controls are understood, but most packed fields inside the
 * families are not typed yet. Carrying bounded tuning words is deliberate ABI
 * v7 technical debt: userspace owns all policy while the kernel owns history
 * memory, DMA addresses and the atomic enable transaction. Replace each array
 * with named fields as its writer semantics are recovered from tisp_mdns_*.
 */
struct t31_mdns_params {
	__u8 enabled;
	__u8 reserved[3];
	__u32 top_function;
	__u32 aux_function;
	__u32 debug;
	__u32 y_3d[T31_MDNS_Y_3D_WORDS];
	__u32 y_2d[T31_MDNS_Y_2D_WORDS];
	__u32 c_3d[T31_MDNS_C_3D_WORDS];
	__u32 c_2d[T31_MDNS_C_2D_WORDS];
};

struct t31_ydns_params {
	__u8 enabled;
	__u8 threshold[3];
	__u8 fusion_level;
	__u8 fusion_min;
	__u8 fusion_max;
	__u8 spatial_weight[5];
	__u8 edge_weight;
	__u8 edge_mode;
	__u8 edge_threshold;
	__u8 reserved[2];
};

/* Spatial-denoise fields recovered from the named tisp_sdns_* writers. ABI v6
 * includes the invariant Gaussian breakpoint/slope basis and horizontal-line
 * ramp. The gain-dependent internal special-pixel bank remains intentionally
 * absent until its policy is generated from an open sensor-noise model.
 */
struct t31_sdns_params {
	__u8 enabled;
	__u8 aa_motion_detection_option;
	__u8 gradient_option;
	__u8 standard_option;
	__u16 gradient_zx_threshold;
	__u16 gradient_zy_threshold;
	__u16 standard_threshold_low;
	__u16 standard_threshold_high;
	__u8 horizontal_motion_weight[4];
	__u8 motion_segment_number;
	__u8 motion_segment_option;
	__u8 motion_count_threshold[4];
	__u32 gradient_detection_divisor;
	__u8 gradient_detection_option;
	__u8 dark_threshold;
	__u8 light_threshold;
	__u8 horizontal_value_max;
	__u8 sharpen_temporal_option;
	__u8 average_filter_enable;
	__u8 average_filter_option;
	__u16 average_threshold_low;
	__u16 average_threshold_high;
	__u16 spatial_motion_threshold[T31_SDNS_RADIUS_POINTS];
	__u16 motion_threshold[T31_SDNS_RADIUS_POINTS];
	__u8 spatial_strength[T31_SDNS_STRENGTH_POINTS];
	__u8 motion_strength[T31_SDNS_STRENGTH_POINTS];
	__u16 detail_threshold[T31_SDNS_RADIUS_POINTS];
	__u8 weight_threshold[T31_SDNS_WEIGHT_POINTS];
	/* Q16 Y coordinates; X breakpoints and K slopes use unsigned 16-bit
	 * hardware units. Arrays are row-major [sigma row][piecewise segment].
	 */
	__u8 gaussian_basis_enabled;
	__u8 gaussian_reserved[3];
	__u32 gaussian_y_q16[T31_SDNS_GAUSSIAN_Y_POINTS];
	__u16 gaussian_x[T31_SDNS_GAUSSIAN_POINTS];
	__u16 gaussian_k[T31_SDNS_GAUSSIAN_POINTS];
	__u8 hline_ramp[T31_SDNS_HLINE_POINTS];
};

/* Complete, unpacked Y-sharpen/SP bank. These names follow the
 * tisp_y_sp_* writers in the Ghidra-loaded driver; the IPA generates every
 * field and the kernel only validates and packs it into 0x7000..0x707c.
 */
struct t31_sp_params {
	__u8 enabled;
	__u8 output_option;
	__u8 uu_mode;
	__u8 uu_config;
	__u8 uu_scope;
	__u8 reserved0[3];
	__u16 slight_exposure_threshold;
	__u16 slight_exposure_count;
	__u16 standard_scope_threshold;
	__u16 standard_scope_mode;
	__u16 uu_min_strength;
	__u8 uu_min_threshold;
	__u8 uu_threshold;
	__u8 moving_uu_threshold;
	__u8 moving_uu_strength;
	__u8 uu_strength;
	__u8 uu_reserved;
	__u8 flat_standard_threshold;
	__u8 moving_flat_standard_threshold;
	__u8 flat_config;
	__u8 flat_threshold;
	__u8 flat_min_threshold;
	__u8 moving_flat_config;
	__u8 moving_flat_threshold;
	__u8 moving_flat_min_threshold;
	__u16 v2_window5_threshold;
	__u8 v1_v2_config;
	__u8 v1_v2_mode;
	__u8 v1_v2_nibble[6];
	__u8 v1_v2_coefficient[4];
	__u8 luma_limit_config;
	__u8 luma_limit[6];
	__u16 luma_limit_slope[2];
	__u8 uu_noise_weight[T31_SP_NOISE_WEIGHTS];
	__u8 white_noise_weight[T31_SP_NOISE_WEIGHTS];
	__u8 black_noise_weight[T31_SP_NOISE_WEIGHTS];
	__u16 white_strength[T31_SP_STRENGTH_POINTS];
	__u16 black_strength[T31_SP_STRENGTH_POINTS];
	__u8 uu_slope[T31_SP_SLOPE_POINTS];
	__u8 flat_slope[T31_SP_SLOPE_POINTS];
};

/* The CCM is a conventional row-major RGB matrix in signed Q10. The kernel
 * converts it to the active T31 BCSH block's YUV-domain matrix; the similarly
 * named standalone CCM block is bypassed. Digital and white-balance gains are
 * linear Q16; sensor analogue gain is logarithmic as documented below. The
 * BCSH luma curve has two 10-bit (x, y) knots and three unsigned Q10 slopes.
 * The IPA synthesizes
 * it from tuning and standard controls; the kernel only validates and applies
 * it. The four BCSH saturation values are Q16 in the range 0..4 and use the
 * hardware's fixed, physically demonstrated threshold topology. The current
 * ABI reserves hue but the driver accepts only zero until the BCSH rotation
 * is specified.
 */
struct t31_isp_params {
	__u32 abi_version;
	__u32 size;
	__u32 target_sequence;
	__u32 update_mask;
	__u32 sensor_exposure_lines;
	/* log2(linear sensor analogue gain), Q16; unity is zero. */
	__u32 sensor_analogue_gain_log2_q16;
	__u32 digital_gain_q16;
	__u32 white_balance_q16[3];
	/* RAW10-code black levels in R, Gr, Gb, B, IR order. */
	__u16 black_level[T31_BLACK_LEVEL_CHANNELS];
	__u16 black_level_reserved;
	__s16 ccm_q10[9];
	__u16 gamma[T31_GAMMA_ENTRIES];
	__u16 lsc[T31_LSC_CHANNELS][T31_LSC_ROWS][T31_LSC_COLUMNS];
	__u16 bcsh_curve_x[T31_BCSH_CURVE_POINTS];
	__u16 bcsh_curve_y[T31_BCSH_CURVE_POINTS];
	__u16 bcsh_curve_slope_q10[T31_BCSH_CURVE_SLOPES];
	__u16 bcsh_reserved;
	__u16 bcsh_offset_pair[3][2];
	__u16 bcsh_saturation_threshold[2];
	__u32 saturation_q16[T31_BCSH_SATURATION_POINTS];
	__s32 hue_q16;
	struct t31_statistics_params statistics;
	struct t31_csc_params csc;
	struct t31_dmsc_params dmsc;
	struct t31_local_contrast_params local_contrast;
	struct t31_ydns_params ydns;
	struct t31_sdns_params sdns;
	struct t31_sp_params sharpen;
	struct t31_mdns_params mdns;
};

/* clang-format on */

#endif /* _UAPI_LINUX_T31_ISP_H */
