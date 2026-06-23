/*
  Copyright (c), 2001-2022, Shenshu Tech. Co., Ltd.
 */

#ifndef IMX385_CMOS_H
#define IMX385_CMOS_H

#include "ot_common.h"
#include "ot_common_isp.h"
#include "ot_common_video.h"
#include "ot_sns_ctrl.h"
#include "ot_type.h"

#ifdef __cplusplus
#if __cplusplus
extern "C" {
#endif
#endif

#define IMX385_I2C_ADDR    0x34
#define IMX385_ADDR_BYTE   2
#define IMX385_DATA_BYTE   1
#define imx385_sensor_get_ctx(pipe, ctx)   ((ctx) = imx385_get_ctx(pipe))

#define IMX385_FULL_LINES_MAX 0xFFFFF

#define IMX385_INCREASE_LINES  1  /* make real fps less than stand fps because NVR require */
/* VMAX=1125 for 1080p30, 来源：索尼IMX385参考驱动 */
#define IMX385_VMAX_1080P30_LINEAR    (1125 + IMX385_INCREASE_LINES)

typedef enum {
    IMX385_SENSOR_2M_30FPS_LINEAR_MODE = 0,
    IMX385_MODE_BUTT
} imx385_res_mode;

typedef struct {
    td_u32      ver_lines;
    td_u32      max_ver_lines;
    td_float    max_fps;
    td_float    min_fps;
    td_u32      width;
    td_u32      height;
    td_u8       sns_mode;
    ot_wdr_mode wdr_mode;
    const char *mode_name;
} imx385_video_mode_tbl;

ot_isp_sns_state *imx385_get_ctx(ot_vi_pipe vi_pipe);
ot_isp_sns_commbus *imx385_get_bus_info(ot_vi_pipe vi_pipe);

td_void imx385_init(ot_vi_pipe vi_pipe);
td_void imx385_exit(ot_vi_pipe vi_pipe);
td_void imx385_standby(ot_vi_pipe vi_pipe);
td_void imx385_restart(ot_vi_pipe vi_pipe);
td_s32  imx385_write_register(ot_vi_pipe vi_pipe, td_u32 addr, td_u32 data);
td_s32  imx385_read_register(ot_vi_pipe vi_pipe, td_u32 addr);
td_void imx385_blc_clamp(ot_vi_pipe vi_pipe, ot_isp_sns_blc_clamp blc_clamp);
td_void imx385_set_blc_clamp_value(ot_vi_pipe vi_pipe, td_bool clamp_en);
td_void imx385_mirror_flip(ot_vi_pipe vi_pipe, ot_isp_sns_mirrorflip_type sns_mirror_flip);

#ifdef __cplusplus
#if __cplusplus
}
#endif
#endif /* End of #ifdef __cplusplus */
#endif /* IMX385_CMOS_H */