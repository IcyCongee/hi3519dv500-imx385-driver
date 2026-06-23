/*
  Copyright (c), 2001-2022, Shenshu Tech. Co., Ltd.
 */

#include <stdio.h>
#include <sys/ioctl.h>
#include <fcntl.h>
#include <unistd.h>

#ifdef OT_GPIO_I2C
#include "gpioi2c_ex.h"
#else
#include "ot_i2c.h"
#endif
#include "securec.h"

#include "imx385_cmos.h"

#define I2C_DEV_FILE_NUM     16
#define I2C_BUF_NUM          8

static int g_fd[OT_ISP_MAX_PIPE_NUM] = {[0 ...(OT_ISP_MAX_PIPE_NUM - 1)] = -1};

int imx385_i2c_init(ot_vi_pipe vi_pipe)
{
    if (g_fd[vi_pipe] >= 0) {
        return TD_SUCCESS;
    }
#ifdef OT_GPIO_I2C
    g_fd[vi_pipe] = open("/dev/gpioi2c_ex", O_RDONLY, S_IRUSR);
    if (g_fd[vi_pipe] < 0) {
        isp_err_trace("Open gpioi2c_ex error!\n");
        return TD_FAILURE;
    }
#else
    int ret;
    char dev_file[I2C_DEV_FILE_NUM] = {0};
    td_u8 dev_num;
    ot_isp_sns_commbus *imx385businfo = TD_NULL;
    imx385businfo = imx385_get_bus_info(vi_pipe);
    dev_num = imx385businfo->i2c_dev;
    (td_void)snprintf_s(dev_file, sizeof(dev_file), sizeof(dev_file) - 1, "/dev/i2c-%u", dev_num);

    g_fd[vi_pipe] = open(dev_file, O_RDWR, S_IRUSR | S_IWUSR);
    if (g_fd[vi_pipe] < 0) {
        isp_err_trace("Open /dev/ot_i2c_drv-%u error!\n", dev_num);
        return TD_FAILURE;
    }

    ret = ioctl(g_fd[vi_pipe], OT_I2C_SLAVE_FORCE, (IMX385_I2C_ADDR >> 1));
    if (ret < 0) {
        isp_err_trace("I2C_SLAVE_FORCE error!\n");
        close(g_fd[vi_pipe]);
        g_fd[vi_pipe] = -1;
        return ret;
    }
#endif

    return TD_SUCCESS;
}

int imx385_i2c_exit(ot_vi_pipe vi_pipe)
{
    if (g_fd[vi_pipe] >= 0) {
        close(g_fd[vi_pipe]);
        g_fd[vi_pipe] = -1;
        return TD_SUCCESS;
    }
    return TD_FAILURE;
}

td_s32 imx385_read_register(ot_vi_pipe vi_pipe, td_u32 addr)
{
    ot_unused(vi_pipe);
    ot_unused(addr);
    return TD_SUCCESS;
}

td_s32 imx385_write_register(ot_vi_pipe vi_pipe, td_u32 addr, td_u32 data)
{
    td_s32 ret;
    if (g_fd[vi_pipe] < 0) {
        return TD_SUCCESS;
    }

#ifdef OT_GPIO_I2C
    i2c_data.dev_addr = IMX385_I2C_ADDR;
    i2c_data.reg_addr = addr;
    i2c_data.addr_byte_num = IMX385_ADDR_BYTE;
    i2c_data.data = data;
    i2c_data.data_byte_num = IMX385_DATA_BYTE;

    ret = ioctl(g_fd[vi_pipe], GPIO_I2C_WRITE, &i2c_data);
    if (ret) {
        isp_err_trace("GPIO-I2C write failed!\n");
        return ret;
    }
#else
    td_u32 idx = 0;
    td_u8 buf[I2C_BUF_NUM];

    if (IMX385_ADDR_BYTE == 2) {  /* 2 byte */
        buf[idx] = (addr >> 8) & 0xff;  /* shift 8 */
        idx++;
        buf[idx] = addr & 0xff;
        idx++;
    } else {
    }

    if (IMX385_DATA_BYTE == 2) {  /* 2 byte */
    } else {
        buf[idx] = data & 0xff;
        idx++;
    }

    ret = write(g_fd[vi_pipe], buf, IMX385_ADDR_BYTE + IMX385_DATA_BYTE);
    if (ret < 0) {
        isp_err_trace("I2C_WRITE error!\n");
        return TD_FAILURE;
    }

#endif
    return TD_SUCCESS;
}

static void delay_ms(int ms)
{
    usleep(ms * 1000); /* 1ms: 1000us */
    return;
}

void imx385_prog(ot_vi_pipe vi_pipe, const td_u32 *rom)
{
    ot_unused(vi_pipe);
    ot_unused(rom);
}

void imx385_standby(ot_vi_pipe vi_pipe)
{
    td_s32 ret = TD_SUCCESS;
    /* IMX385 Standby: I2C addr 0x3000 STANDBY, 0x3002 XMSTA */
    ret += imx385_write_register(vi_pipe, 0x3000, 0x01);  /* STANDBY */
    ret += imx385_write_register(vi_pipe, 0x3002, 0x01);  /* XMSTA */
    if (ret != TD_SUCCESS) {
        isp_err_trace("write register failed!\n");
    }
    return;
}

void imx385_restart(ot_vi_pipe vi_pipe)
{
    td_s32 ret = TD_SUCCESS;
    /* IMX385 Restart: I2C addr 0x3000 standby cancel, 0x3002 master mode start */
    ret += imx385_write_register(vi_pipe, 0x3000, 0x00);  /* standby cancel */
    delay_ms(21); /* 21ms, IMX385 datasheet */
    ret += imx385_write_register(vi_pipe, 0x3002, 0x00);  /* master mode start */
    ret += imx385_write_register(vi_pipe, 0x3049, 0x0A);  /* XVSOUTSEL=2, XHSOUTSEL=2 */
    if (ret != TD_SUCCESS) {
        isp_err_trace("write register failed!\n");
    }
    return;
}

void imx385_mirror_flip(ot_vi_pipe vi_pipe, ot_isp_sns_mirrorflip_type sns_mirror_flip)
{
    /* IMX385 mirror/flip: I2C addr 0x3007
     * bit[0]=VREVERSE (垂直翻转), bit[1]=HREVERSE (水平镜像)
     * 来源: Sony IMX385 Datasheet */
    td_u8 val = 0;
    switch (sns_mirror_flip) {
        case ISP_SNS_NORMAL:
            val = 0x00;  /* Normal */
            break;
        case ISP_SNS_MIRROR:
            val = 0x02;  /* HREVERSE=1: 水平镜像 */
            break;
        case ISP_SNS_FLIP:
            val = 0x01;  /* VREVERSE=1: 垂直翻转 */
            break;
        case ISP_SNS_MIRROR_FLIP:
            val = 0x03;  /* VREVERSE=1 + HREVERSE=1 */
            break;
        default:
            break;
    }
    imx385_write_register(vi_pipe, 0x3007, val);
    return;
}

td_void imx385_blc_clamp(ot_vi_pipe vi_pipe, ot_isp_sns_blc_clamp blc_clamp)
{
    /* IMX385 无独立 BLC Clamp 寄存器，黑电平通过 BLKLEVEL[8:0] (0x300A-0x300B) 直接控制
     * 此函数保留为占位，记录 clamp_en 状态用于 cmos_get_isp_blc_clamp_info() */
    imx385_set_blc_clamp_value(vi_pipe, blc_clamp.blc_clamp_en);
    return;
}

void imx385_comm_init(ot_vi_pipe vi_pipe);
void imx385_linear_2m_init(ot_vi_pipe vi_pipe);

void imx385_default_reg_init(ot_vi_pipe vi_pipe)
{
    td_u32 i;
    td_s32 ret = TD_SUCCESS;
    ot_isp_sns_state *pastimx385 = TD_NULL;
    pastimx385 = imx385_get_ctx(vi_pipe);
    for (i = 0; i < pastimx385->regs_info[0].reg_num; i++) {
        ret += imx385_write_register(vi_pipe,
                                     pastimx385->regs_info[0].i2c_data[i].reg_addr,
                                     pastimx385->regs_info[0].i2c_data[i].data);
    }
    if (ret != TD_SUCCESS) {
        isp_err_trace("write register failed!\n");
    }
    return;
}

void imx385_init(ot_vi_pipe vi_pipe)
{
    ot_wdr_mode wdr_mode;
    td_bool          init;
    td_s32 ret;
    ot_isp_sns_state *pastimx385 = TD_NULL;
    pastimx385 = imx385_get_ctx(vi_pipe);
    init       = pastimx385->init;
    wdr_mode   = pastimx385->wdr_mode;

    ret = imx385_i2c_init(vi_pipe);
    if (ret != TD_SUCCESS) {
        isp_err_trace("i2c init failed!\n");
        return;
    }
    /* When sensor first init, config all registers */
    if (init == TD_FALSE) {
        if (OT_WDR_MODE_2To1_LINE == wdr_mode) {
        } else {
            imx385_linear_2m_init(vi_pipe);
        }
    } else {
        if (OT_WDR_MODE_2To1_LINE == wdr_mode) {
        } else {
            imx385_linear_2m_init(vi_pipe);
        }
    }

    pastimx385->init = TD_TRUE;
    return;
}

void imx385_exit(ot_vi_pipe vi_pipe)
{
    td_s32 ret;
    ret = imx385_i2c_exit(vi_pipe);
    if (ret != TD_SUCCESS) {
        isp_err_trace("IMX385 exit failed!\n");
    }
    return;
}

/*
 * ============================================================================
 * IMX385 1080p 30fps Linear 模式初始化序列
 * 来源: 索尼IMX385参考驱动 + Sony IMX385 Datasheet
 * 地址: I2C 地址 (0x3000-0x33FF)
 * 输出格式: 1920x1080 @ 30fps, 12-bit RAW, CSI-2 4-lane
 * ============================================================================
 */

void imx385_linear_2m_init(ot_vi_pipe vi_pipe)
{
    td_s32 ret = TD_SUCCESS;

    /* Step 1: Enter Standby (Chip 02h registers: 0x3000-0x30FF) */
    ret += imx385_write_register(vi_pipe, 0x3000, 0x01);  /* STANDBY */

    /* Step 2: System Settings */
    ret += imx385_write_register(vi_pipe, 0x3005, 0x01);  /* ADBIT=1(12-bit) */
    ret += imx385_write_register(vi_pipe, 0x3007, 0x00);  /* VREVERSE/HREVERSE: Normal */
    /* WINMODE=0h: All-pixel scan (default) */
    ret += imx385_write_register(vi_pipe, 0x3009, 0x02);  /* FRSEL[1:0]=2h:25/30fps, FDG_SEL[4]=0h:LCG mode */

    /* Step 3: Timing Settings */
    ret += imx385_write_register(vi_pipe, 0x3018, 0x65);  /* VMAX[7:0] */
    ret += imx385_write_register(vi_pipe, 0x3019, 0x04);  /* VMAX[15:8] = 1125 */
    ret += imx385_write_register(vi_pipe, 0x301B, 0x30);  /* HMAX[7:0] */
    ret += imx385_write_register(vi_pipe, 0x301C, 0x11);  /* HMAX[13:8] = 4400 */

    /* Step 4: Output Settings */
    ret += imx385_write_register(vi_pipe, 0x3044, 0x01);  /* ODBIT=1(12-bit), OPORTSEL=0h(CSI-2) */
    ret += imx385_write_register(vi_pipe, 0x3054, 0x66);  /* SCDEN=0: Sync code disable for CSI-2 */

    /* Step 5: Clock Settings */
    ret += imx385_write_register(vi_pipe, 0x305C, 0x18);  /* INCKSEL1 */
    ret += imx385_write_register(vi_pipe, 0x305D, 0x00);  /* INCKSEL2 */
    ret += imx385_write_register(vi_pipe, 0x305E, 0x20);  /* INCKSEL3 */
    ret += imx385_write_register(vi_pipe, 0x305F, 0x00);  /* INCKSEL4 */

    /* Step 6: Analog Settings (Chip 03h registers: 0x3100-0x31FF) */
    ret += imx385_write_register(vi_pipe, 0x310B, 0x07);
    ret += imx385_write_register(vi_pipe, 0x3110, 0x12);
    ret += imx385_write_register(vi_pipe, 0x31ED, 0x38);

    /* Step 7: CSI-2 MIPI Configuration (Chip 05h registers: 0x3300-0x33FF) */
    /* CSI-2 Tuning */
    ret += imx385_write_register(vi_pipe, 0x3338, 0xD4);
    ret += imx385_write_register(vi_pipe, 0x3339, 0x40);
    ret += imx385_write_register(vi_pipe, 0x333A, 0x10);
    ret += imx385_write_register(vi_pipe, 0x333B, 0x00);
    ret += imx385_write_register(vi_pipe, 0x333C, 0xD4);
    ret += imx385_write_register(vi_pipe, 0x333D, 0x40);
    ret += imx385_write_register(vi_pipe, 0x333E, 0x10);
    ret += imx385_write_register(vi_pipe, 0x333F, 0x00);

    /* CSI-2 Lane Configuration */
    ret += imx385_write_register(vi_pipe, 0x3344, 0x10);  /* REPETITION=1 */
    ret += imx385_write_register(vi_pipe, 0x3346, 0x03);  /* PHYSICAL_LANE_NUM: 3h=4 lanes */
    ret += imx385_write_register(vi_pipe, 0x3353, 0x0E);  /* OB_SIZE_V[5:0] */
    ret += imx385_write_register(vi_pipe, 0x3357, 0x49);  /* PIC_SIZE_V[7:0] */
    ret += imx385_write_register(vi_pipe, 0x3358, 0x04);  /* PIC_SIZE_V[12:8] = 1097 */

    /* CSI-2 Global Timing */
    ret += imx385_write_register(vi_pipe, 0x336B, 0x2F);  /* THSEXIT */
    ret += imx385_write_register(vi_pipe, 0x336C, 0x1F);  /* TCLKPRE */
    ret += imx385_write_register(vi_pipe, 0x337D, 0x0C);  /* CSI_DT_FMT[7:0] 12bit */
    ret += imx385_write_register(vi_pipe, 0x337E, 0x0C);  /* CSI_DT_FMT[15:8] 12bit */
    ret += imx385_write_register(vi_pipe, 0x337F, 0x03);  /* CSI_LANE_MODE: 3h=4 lanes */
    ret += imx385_write_register(vi_pipe, 0x3380, 0x20);  /* INCK_FREQ1[7:0] */
    ret += imx385_write_register(vi_pipe, 0x3381, 0x25);  /* INCK_FREQ1[15:8] = 37.125MHz */
    ret += imx385_write_register(vi_pipe, 0x3382, 0x5F);  /* TCLKPOST */
    ret += imx385_write_register(vi_pipe, 0x3383, 0x17);  /* THSPREPARE */
    ret += imx385_write_register(vi_pipe, 0x3384, 0x2F);  /* THSZERO */
    ret += imx385_write_register(vi_pipe, 0x3385, 0x17);  /* THSTRAIL */
    ret += imx385_write_register(vi_pipe, 0x3386, 0x17);  /* TCLKTRAIL */
    ret += imx385_write_register(vi_pipe, 0x3387, 0x0F);  /* TCLKPREPARE */
    ret += imx385_write_register(vi_pipe, 0x3388, 0x4F);  /* TCLKZERO */
    ret += imx385_write_register(vi_pipe, 0x3389, 0x27);  /* TLPX */
    ret += imx385_write_register(vi_pipe, 0x338D, 0xB4);  /* INCK_FREQ2[7:0] */
    ret += imx385_write_register(vi_pipe, 0x338E, 0x01);  /* INCK_FREQ2[10:8] */

    /* Step 8: Image Quality Settings (Chip 02h registers) */
    /* Black Level */
    ret += imx385_write_register(vi_pipe, 0x300A, 0xF0);  /* BLKLEVEL[7:0] = 240 (12-bit) */
    ret += imx385_write_register(vi_pipe, 0x300B, 0x00);  /* BLKLEVEL[8] */
    /* Shutter SHS1 */
    ret += imx385_write_register(vi_pipe, 0x3020, 0x14);  /* SHS1[7:0] */
    ret += imx385_write_register(vi_pipe, 0x3021, 0x00);  /* SHS1[15:8] */
    ret += imx385_write_register(vi_pipe, 0x3022, 0x00);  /* SHS1[16] */
    /* Gain */
    ret += imx385_write_register(vi_pipe, 0x3014, 0x28);  /* GAIN[7:0] */
    ret += imx385_write_register(vi_pipe, 0x3015, 0x00);  /* GAIN[9:8] */

    /* Step 9: Restore AE/AWB default register values */
    imx385_default_reg_init(vi_pipe);

    /* Step 10: Exit Standby */
    ret += imx385_write_register(vi_pipe, 0x3000, 0x00);  /* standby cancel */
    delay_ms(21); /* 21ms */
    ret += imx385_write_register(vi_pipe, 0x3002, 0x00);  /* master mode start */
    ret += imx385_write_register(vi_pipe, 0x3049, 0x0A);  /* XVSOUTSEL=2(VSYNC), XHSOUTSEL=2(HSYNC) */

    if (ret != TD_SUCCESS) {
        isp_err_trace("imx385 write register failed!\n");
        return;
    }
    printf("===IMX385 1080p 30fps 12bit LINE Init OK!===\n");
    return;
}