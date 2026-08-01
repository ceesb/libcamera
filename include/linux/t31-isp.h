/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
/* Copyright (C) 2026 Bob Lobllm */
#ifndef _UAPI_LINUX_T31_ISP_H
#define _UAPI_LINUX_T31_ISP_H

/* clang-format off */

#include <linux/types.h>
#include <linux/videodev2.h>

#define V4L2_META_FMT_T31_STATS  v4l2_fourcc('T', '3', 'S', 'T')
#define V4L2_META_FMT_T31_PARAMS v4l2_fourcc('T', '3', 'P', 'R')

#define T31_ISP_ABI_VERSION     14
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
#define T31_DPC_NOISE_PROFILE_POINTS 16
#define T31_DPC_M2_DIRECTIONS    2
#define T31_DPC_M2_PATTERNS      4
#define T31_RDNS_GRAY_PROFILE_POINTS 8
#define T31_RDNS_PROFILE_POINTS 16
#define T31_DMSC_UU_PROFILE_POINTS 16
#define T31_DMSC_SIGMA_PROFILE_POINTS 16
#define T31_DMSC_WEIGHT_PROFILE_POINTS 22
#define T31_DMSC_DEIR_PROFILE_POINTS 8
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
#define T31_SDNS_SP_UU_PROFILE_POINTS 16
#define T31_SDNS_SP_WEIGHT_PROFILE_POINTS 22
#define T31_MDNS_FULL_QUADRANTS     3
#define T31_MDNS_QUADRANT_WORDS     6
#define T31_MDNS_LAST_QUADRANT_WORDS 4
#define T31_MDNS_REFERENCE_BANKS    4
#define T31_MDNS_REFERENCE_WORDS    4
#define T31_MDNS_FUSION_WORDS       4
#define T31_DEFOG_GRID_Y_WORDS      6
#define T31_DEFOG_GRID_X_WORDS     10
#define T31_DEFOG_CENTER3_POINTS    24
#define T31_DEFOG_CENTER5_POINTS    31
#define T31_DEFOG_WEIGHT_POINTS     32
#define T31_DEFOG_BLOCK_COLUMNS    18
#define T31_DEFOG_BLOCK_ROWS       10
#define T31_DEFOG_BLOCKS \
	(T31_DEFOG_BLOCK_COLUMNS * T31_DEFOG_BLOCK_ROWS)
#define T31_ADR_GRID_WORDS          7
#define T31_ADR_BLOCK_COLUMNS       6
#define T31_ADR_BLOCK_ROWS          4
#define T31_ADR_BLOCKS \
	(T31_ADR_BLOCK_COLUMNS * T31_ADR_BLOCK_ROWS)
#define T31_ADR_MAP_POINTS         11
#define T31_ADR_CENTER_WORDS       16
#define T31_ADR_WEIGHT_WORDS       24
#define T31_ADR_COC_CURVES          5
#define T31_ADR_COC_POINTS         12
#define T31_ADR_COC_ADJUST_POINTS   5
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
#define T31_PARAMS_UPDATE_DPC            (1U << 16)
#define T31_PARAMS_UPDATE_RDNS           (1U << 17)

/* The T31 LSC RAM is a fixed 31x41 mesh. Gains are unsigned Q1.11 and each
 * register lane packs two adjacent columns; the kernel owns that packing and
 * the sparse table commit. Mesh geometry and gains remain userspace policy.
 */
struct t31_lsc_params {
	__u8 enabled;
	__u8 reserved0;
	__u16 x_step;
	__u16 y_step;
	__u16 reserved1;
	__u16 gain[T31_LSC_CHANNELS][T31_LSC_ROWS][T31_LSC_COLUMNS];
};

/* Defect-pixel correction. Threshold names follow tisp_dpc_d_m[123] and the
 * CTR profile writers. Userspace supplies raw thresholds plus the black/noise
 * adjustment; the driver derives the non-negative adjusted register bank.
 */
struct t31_dpc_params {
	__u8 enabled;
	__u8 static_mode;
	__u8 static_threshold_shift;
	__u8 static_window;
	__u8 static_cluster_limit;
	__u8 dynamic_mode[4];
	__u8 m2_pattern_level;
	__u8 correction_mode;
	__u8 correction_order;
	__u8 correction_blend;
	__u8 correction_limit;
	__u8 shared_mode;
	__u8 shared_threshold_shift;
	__u8 shared_order;
	__u8 shared_limit;
	__u8 m3_mode;
	__u8 m3_neighbor_limit;
	__u8 m3_cluster_limit;
	__u8 reserved0;
	__u16 m1_flat_threshold;
	__u16 m1_defect_threshold;
	__u16 m1_adjustment;
	__u16 m2_low_threshold;
	__u16 m2_high_threshold;
	__u16 m2_threshold[T31_DPC_M2_DIRECTIONS][T31_DPC_M2_PATTERNS];
	__u16 m2_adjustment;
	__u16 m2_limit_low;
	__u16 m2_limit_high;
	__u16 m3_flat_threshold;
	__u16 m3_defect_threshold;
	__u16 m3_adjustment;
	__u16 correction_aux_low;
	__u16 correction_aux_high;
	__u8 correction_aux_mode;
	__u8 reserved1;
	__u16 ctr_control;
	__u16 ctr_strength;
	__u8 ctr_motion_mode;
	__u8 ctr_motion_window;
	__u16 ctr_motion_threshold;
	__u8 ctr_aux_mode;
	__u8 ctr_aux_window;
	__u16 ctr_aux_threshold;
	__u16 ctr_edge_low_threshold;
	__u16 ctr_edge_high_threshold;
	__u8 ctr_motion_profile[T31_DPC_NOISE_PROFILE_POINTS];
	__u8 ctr_static_profile[T31_DPC_NOISE_PROFILE_POINTS];
};

/* RAW denoise operates before demosaic. The four fixed-size arrays are noise
 * curves, not register images; the kernel packs adjacent 16-bit points.
 */
struct t31_rdns_params {
	__u8 enabled;
	__u8 gray_mode;
	__u8 green_mode;
	__u8 red_blue_mode;
	__u8 saturation_mode;
	__u8 overexposure_mode;
	__u8 output_option;
	__u8 reserved0;
	__u16 awb_gain_q6[2];
	__u16 awb_inverse_gain_q6[2];
	__u16 overexposure_count;
	__u16 gray_strength;
	__u16 slope_low;
	__u16 slope_high;
	__u16 gray_standard_threshold;
	__u16 texture_base_threshold;
	__u16 saturation_threshold;
	__u16 overexposure_threshold;
	__u16 flat_green_threshold;
	__u16 texture_green_threshold;
	__u16 flat_red_blue_threshold;
	__u16 texture_red_blue_threshold;
	__u16 gray_profile[T31_RDNS_GRAY_PROFILE_POINTS];
	__u16 texture_profile[T31_RDNS_PROFILE_POINTS];
	__u16 luma_profile[T31_RDNS_PROFILE_POINTS];
	__u16 standard_profile[T31_RDNS_PROFILE_POINTS];
	__u16 strength_limit_control;
	__u16 moving_texture_threshold;
};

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

/* Complete DMSC tuning state. The fixed-size arrays are named noise/weight or
 * de-iridescence curves recovered from the corresponding tisp_dmsc_* writers;
 * they cannot address MMIO outside DMSC. Several option fields remain
 * provisional hardware terminology, but no opaque register words cross ABI.
 */
struct t31_dmsc_params {
	__u8 enabled;
	__u8 output_option;
	__u8 upsample_enabled;
	__u8 upsample_mode;
	__u8 upsample_direction;
	__u8 upsample_shift;
	__u8 alias_mode;
	__u8 alias_metric;
	__u8 alias_gradient;
	__u8 directional_hv_mode;
	__u8 directional_aa_mode;
	__u8 directional_combined_mode;
	__u8 normal_mode;
	__u8 normal_blend;
	__u8 normal_direction;
	__u8 reserved0;
	__u16 upsample_strength;
	__u16 upsample_threshold;
	__u16 alias_direction_threshold;
	__u16 alias_adjustment;
	__u16 alias_strength;
	__u16 alias_threshold[2];
	__u16 upsample_noise_profile[T31_DMSC_UU_PROFILE_POINTS];
	__u8 directional_sigma_profile[T31_DMSC_SIGMA_PROFILE_POINTS];
	__u8 directional_white_weight[T31_DMSC_WEIGHT_PROFILE_POINTS];
	__u8 directional_black_weight[T31_DMSC_WEIGHT_PROFILE_POINTS];
	__u8 nondirectional_white_weight[T31_DMSC_WEIGHT_PROFILE_POINTS];
	__u8 nondirectional_black_weight[T31_DMSC_WEIGHT_PROFILE_POINTS];
	__u16 direction_threshold;
	__u16 horizontal_vertical_threshold;
	__u16 horizontal_vertical_strength;
	__u16 anti_alias_threshold;
	__u16 anti_alias_strength;
	__u16 combined_threshold;
	__u16 combined_strength;
	__u8 horizontal_vertical_limit;
	__u8 horizontal_vertical_slope;
	__u8 anti_alias_limit;
	__u8 anti_alias_slope;
	__u8 combined_limit;
	__u8 combined_slope;
	__u16 normal_alias_threshold;
	__u16 normal_strength;
	__u8 mode;
	__u8 nondirectional_mode;
	__u8 nondirectional_segment_option;
	__u8 nondirectional_edge_option;
	__u8 nondirectional_weight_option;
	__u8 nondirectional_pattern;
	__u8 reserved2[3];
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
	__u16 nondirectional_white_strength;
	__u16 nondirectional_black_strength;
	__u16 nondirectional_secondary_white_strength;
	__u16 nondirectional_secondary_black_strength;
	__u16 nondirectional_bright_threshold;
	__u16 nondirectional_dark_threshold;
	__u16 nondirectional_white_slope;
	__u16 nondirectional_black_slope;
	__u8 nondirectional_v1_v2_mode;
	__u8 nondirectional_v1_v2_option;
	__u8 nondirectional_v1_v2_coefficient[8];
	__u16 nondirectional_standard_strength;
	__u16 nondirectional_standard_threshold;
	__u8 nondirectional_standard_control;
	__u8 nondirectional_overexposure_control;
	__u8 nondirectional_overexposure_mode;
	__u8 reserved3;
	__u16 nondirectional_flat_strength;
	__u16 nondirectional_flat_threshold;
	__u16 nondirectional_overexposure_strength;
	__u16 special_alias_threshold;
	__u16 special_alias_option;
	__u16 rgb_alias_direction_threshold;
	__u16 rgb_alias_strength;
	__u8 rgb_alias_mode;
	__u8 rgb_alias_limit;
	__u16 false_color_t1_threshold;
	__u16 false_color_t1_strength;
	__u16 false_color_t2_strength;
	__u16 false_color_t3_strength;
	__u16 false_color_alias_strength;
	__u16 false_color_curve_limit;
	__u16 false_color_threshold_base;
	__u16 false_color_threshold_step1;
	__u16 false_color_threshold_step2;
	__u16 false_color_threshold_step3;
	__u16 false_color_threshold_step4;
	__u16 false_color_transition_slope;
	__u16 false_color_transition_control;
	__u8 false_color_mode;
	__u8 false_color_control;
	__u16 false_color_luma_strength;
	__u16 false_color_luma_threshold;
	__u8 deir_enabled;
	__u8 deir_overexposure_enabled;
	__u16 deir_rgb_ir_threshold;
	__u16 deir_rgb_ir_slope;
	__u16 deir_ir_threshold;
	__u16 deir_ir_slope;
	__u16 deir_fusion_strength;
	__u16 deir_fusion_threshold;
	__u16 deir_fusion_control;
	__u16 awb_gain_q10[2];
	__u16 deir_profile[3][T31_DMSC_DEIR_PROFILE_POINTS];
	__u16 directional_noise_threshold;
	__u16 nondirectional_noise_threshold;
	__u8 directional_noise_option;
	__u8 nondirectional_noise_option;
	__u16 reserved1;
};

struct t31_defog_block_params {
	__u8 transmission;
	__u8 airlight_blue;
	__u8 airlight_green;
	__u8 airlight_red;
};

/* Named hardware-domain products of the userspace local-tone/atmospheric
 * model. Arrays below are real grids, kernels, curves or LUTs, never a flat
 * register replay. The driver owns geometry validation, packing, DMA and the
 * ADR/defog enable transaction.
 */
struct t31_local_contrast_params {
	__u8 adr_enabled;
	__u8 defog_enabled;
	__u8 temporal_smoothing;
	__u8 reserved0;
	__u32 defog_grid_y[T31_DEFOG_GRID_Y_WORDS];
	__u32 defog_grid_x[T31_DEFOG_GRID_X_WORDS];
	__u16 defog_center3_distance[T31_DEFOG_CENTER3_POINTS];
	__u16 defog_center5_distance[T31_DEFOG_CENTER5_POINTS];
	__u8 defog_weight02[T31_DEFOG_WEIGHT_POINTS];
	__u8 defog_weight20[T31_DEFOG_WEIGHT_POINTS];
	__u8 defog_weight21[T31_DEFOG_WEIGHT_POINTS];
	__u8 defog_weight12[T31_DEFOG_WEIGHT_POINTS];
	__u8 defog_weight22[T31_DEFOG_WEIGHT_POINTS];
	__u32 defog_main_control[3];
	__u32 defog_base_control[3];
	__u32 defog_local_contrast_s_control[4];
	__u32 defog_local_contrast_v_control[3];
	__u32 defog_chroma_s_control[3];
	__u32 defog_chroma_v_control[3];
	__u32 defog_dark_level1_control[3];
	__u32 defog_dark_level2_control[3];
	__u32 defog_fpga_parameters;
	struct t31_defog_block_params defog_block[T31_DEFOG_BLOCKS];
	__u32 adr_grid_size;
	__u32 adr_grid_geometry[T31_ADR_GRID_WORDS];
	__u32 adr_stat_crop[2];
	__u32 adr_min_knee_y[6];
	__u32 adr_ctc_knee_y[5];
	/* One monotone 11-point tone curve for each 6x4 statistic block. */
	__u16 adr_map_knee_y[T31_ADR_BLOCKS][T31_ADR_MAP_POINTS];
	__u32 adr_control;
	__u32 adr_static_control[3];
	__u32 adr_center_distance[T31_ADR_CENTER_WORDS];
	__u32 adr_ctc_knee_x[5];
	__u32 adr_ctc_map_control[4];
	__u32 adr_map_knee_x[6];
	__u32 adr_map_control[3];
	__u32 adr_weight_lut[T31_ADR_WEIGHT_WORDS];
	__u32 adr_weight22_lut[8];
	__u32 adr_weight21_lut[8];
	__u32 adr_min_knee_x[6];
	__u32 adr_min_control[3];
	/* Five power-law contrast curves followed by two scalar adjustment
	 * families and the four byte-wide mode selectors at 0x4444.
	 */
	__u16 adr_coc_knee_y[T31_ADR_COC_CURVES][T31_ADR_COC_POINTS];
	__u16 adr_coc_adjust_primary[T31_ADR_COC_ADJUST_POINTS];
	__u16 adr_coc_adjust_secondary[T31_ADR_COC_ADJUST_POINTS];
	__u8 adr_coc_adjust_mode[4];
	__u32 adr_hist_diff[2];
};

struct t31_mdns_y_3d_params {
	__u32 quadrant[T31_MDNS_FULL_QUADRANTS][T31_MDNS_QUADRANT_WORDS];
	__u32 last_quadrant[T31_MDNS_LAST_QUADRANT_WORDS];
	__u32 history_enable;
	__u32 history_compare[2];
	__u32 history_threshold[2];
	__u32 history_reserved;
	__u32 corner_geometry;
	__u32 corner_adjust;
	__u32 edge_control;
	__u32 edge_weight[2];
	__u32 edge_threshold[2];
	__u32 luma_control;
	__u32 luma_weight[2];
	__u32 luma_threshold[2];
	__u32 distance_control;
	__u32 distance_weight[2];
	__u32 distance_threshold[2];
	__u32 activity_control;
	__u32 activity_weight[2];
	__u32 activity_threshold[2];
	__u32 sad_control;
	__u32 sad_weight[2];
	__u32 sad_threshold;
	__u32 stationary_reference[T31_MDNS_REFERENCE_BANKS]
				 [T31_MDNS_REFERENCE_WORDS];
	__u32 pseudo_noise_reference[T31_MDNS_REFERENCE_WORDS];
	__u32 reference_control;
	__u32 reference_bounds;
	__u32 reference_increase;
};

struct t31_mdns_y_2d_params {
	__u32 current_bilateral_control;
	__u32 current_bilateral_weight;
	__u32 reference_bilateral_control;
	__u32 reference_bilateral_weight;
	__u32 spatial_fusion_control;
	__u32 current_spatial_fusion[T31_MDNS_FUSION_WORDS];
	__u32 reference_spatial_fusion[T31_MDNS_FUSION_WORDS];
	__u32 current_edge_threshold;
	__u32 current_edge_weight;
	__u32 current_reference_weight;
	__u32 reference_edge_threshold;
	__u32 reference_edge_weight;
	__u32 final_fusion_control;
	__u32 final_fusion_weight[T31_MDNS_FUSION_WORDS];
	__u32 contrast_strength;
};

struct t31_mdns_c_3d_params {
	__u32 corner_adjust;
	__u32 edge_control;
	__u32 edge_weight[2];
	__u32 edge_threshold[2];
	__u32 luma_control;
	__u32 luma_weight[2];
	__u32 luma_threshold[2];
	__u32 distance_control;
	__u32 distance_weight[2];
	__u32 distance_threshold[2];
	__u32 activity_control;
	__u32 activity_weight[2];
	__u32 activity_threshold[2];
	__u32 sad_control;
	__u32 sad_weight[2];
	__u32 sad_threshold;
	__u32 reference_control;
	__u32 reference_bounds;
	__u32 reference_increase;
};

struct t31_mdns_c_2d_params {
	__u32 median_control;
	__u32 current_median_weight;
	__u32 reference_median_weight;
	__u32 background_motion_control;
	__u32 crop_origin;
	__u32 crop_extent;
	__u32 spatial_fusion_control;
	__u32 current_spatial_fusion[T31_MDNS_FUSION_WORDS];
	__u32 reference_spatial_fusion[T31_MDNS_FUSION_WORDS];
	__u32 current_edge_threshold;
	__u32 current_edge_weight;
	__u32 current_reference_weight;
	__u32 reference_edge_threshold;
	__u32 reference_edge_weight;
	__u32 final_fusion_control;
	__u32 final_fusion_weight[T31_MDNS_FUSION_WORDS];
	__u32 false_edge_control;
	__u32 false_small_motion[2];
	__u32 false_medium_motion[2];
	__u32 saturation_control;
};

/* The topology bits are individually named; the four payloads mirror the
 * named tisp_mdns_* writer families rather than anonymous word banks.
 */
struct t31_mdns_params {
	__u8 enabled;
	__u8 luma_current_spatial;
	__u8 luma_reference_spatial;
	__u8 luma_temporal;
	__u8 chroma_current_spatial;
	__u8 chroma_reference_spatial;
	__u8 chroma_temporal;
	__u8 background_motion;
	__u8 reference_weight_bypass;
	__u8 stationary_groups;
	__u8 pseudo_noise;
	__u8 pseudo_noise_limit;
	__u8 luma_debug;
	__u8 chroma_debug;
	__u8 reserved[2];
	struct t31_mdns_y_3d_params y_3d;
	struct t31_mdns_y_2d_params y_2d;
	struct t31_mdns_c_3d_params c_3d;
	struct t31_mdns_c_2d_params c_2d;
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

/* Spatial-denoise fields recovered from the named tisp_sdns_* writers. The
 * local special-pixel bank is represented as scalar decisions and five named
 * noise curves; the kernel no longer supplies a forced-zero policy.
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
	__u8 special_pixel_enabled;
	__u8 special_standard_enable;
	__u8 special_segment_option;
	__u8 special_uu_parameter;
	__u16 special_uu_threshold;
	__u16 special_uu_strength;
	__u8 special_uu_aux_limit;
	__u8 special_uu_aux_option;
	__u16 special_moving_uu_threshold;
	__u16 special_moving_uu_strength;
	__u8 special_moving_weight[4];
	__u8 special_directional_sigma_slope;
	__u8 special_directional_window5_threshold;
	__u8 special_directional_limit;
	__u8 special_directional_flat_option;
	__u16 special_directional_white_strength[4];
	__u16 special_directional_black_strength[4];
	__u16 special_directional_white_limit[2];
	__u16 special_directional_black_limit[2];
	__u16 special_directional_luma_limit[2];
	__u16 special_directional_flat_threshold;
	__u16 special_directional_flat_strength;
	__u16 special_directional_flat_limit;
	__u16 special_directional_flat_transition;
	__u8 special_nondirectional_v1_v2_coefficient[5];
	__u8 special_nondirectional_weight_option[3];
	__u16 special_nondirectional_white_strength[4];
	__u16 special_nondirectional_black_strength[4];
	__u16 special_nondirectional_white_limit[2];
	__u16 special_nondirectional_black_limit[2];
	__u16 special_nondirectional_standard_threshold;
	__u8 special_nondirectional_standard_strength;
	__u8 special_nondirectional_low_limit;
	__u8 special_nondirectional_high_limit;
	__u8 special_nondirectional_flat_option;
	__u8 special_nondirectional_flat_low_limit;
	__u8 special_nondirectional_flat_high_limit;
	__u16 special_nondirectional_flat_threshold;
	__u16 special_nondirectional_flat_limit;
	__u16 special_nondirectional_flat_strength;
	__u8 special_nondirectional_strength_shift;
	__u8 special_reserved[3];
	__u8 special_uu_noise_profile[T31_SDNS_SP_UU_PROFILE_POINTS];
	__u8 special_directional_white_weight[T31_SDNS_SP_WEIGHT_PROFILE_POINTS];
	__u8 special_directional_black_weight[T31_SDNS_SP_WEIGHT_PROFILE_POINTS];
	__u8 special_nondirectional_white_weight[T31_SDNS_SP_WEIGHT_PROFILE_POINTS];
	__u8 special_nondirectional_black_weight[T31_SDNS_SP_WEIGHT_PROFILE_POINTS];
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
 * converts it through the capture format's full-range BT.601 basis to the
 * active T31 BCSH block's YUV-domain matrix; the similarly named standalone
 * CCM block is bypassed. The only currently supported pipeline requires DMSC
 * and full-range BT.601 CSC to remain enabled. Digital and white-balance
 * gains are linear Q16; sensor analogue gain is logarithmic as documented
 * below. The BCSH luma curve has two 10-bit (x, y) knots and three unsigned
 * Q10 slopes. The IPA synthesizes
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
	struct t31_lsc_params lsc;
	__u16 bcsh_curve_x[T31_BCSH_CURVE_POINTS];
	__u16 bcsh_curve_y[T31_BCSH_CURVE_POINTS];
	__u16 bcsh_curve_slope_q10[T31_BCSH_CURVE_SLOPES];
	__u16 bcsh_reserved;
	__u16 bcsh_offset_pair[3][2];
	__u16 bcsh_saturation_threshold[2];
	__u32 saturation_q16[T31_BCSH_SATURATION_POINTS];
	__s32 hue_q16;
	struct t31_statistics_params statistics;
	struct t31_dpc_params dpc;
	struct t31_rdns_params rdns;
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
