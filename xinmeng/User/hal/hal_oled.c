/**
 * @file    hal_oled.c
 * @brief   0.96 寸 SSD1306 OLED 软件模拟 I2C 驱动与三页调试菜单实现
 * @note    屏幕分辨率 128×64，按页寻址分为 8 行 (page 0~7)，每字符宽 6px（最多 21 字/行）。
 */
#include "hal_oled.h"
#include "app_config.h"
#include <stdio.h>
#include <string.h>

/* 标准 6x8 ASCII 字库 (0x20 ' ' ~ 0x7E '~', 95 chars) */
static const uint8_t s_font6x8[95][6] = {
    { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 }, /*   */
    { 0x00, 0x00, 0x00, 0x2F, 0x00, 0x00 }, /* ! */
    { 0x00, 0x00, 0x07, 0x00, 0x07, 0x00 }, /* " */
    { 0x00, 0x14, 0x7F, 0x14, 0x7F, 0x14 }, /* # */
    { 0x00, 0x24, 0x2A, 0x7F, 0x2A, 0x12 }, /* $ */
    { 0x00, 0x23, 0x13, 0x08, 0x64, 0x62 }, /* % */
    { 0x00, 0x36, 0x49, 0x55, 0x22, 0x50 }, /* & */
    { 0x00, 0x00, 0x05, 0x03, 0x00, 0x00 }, /* ' */
    { 0x00, 0x00, 0x1C, 0x22, 0x41, 0x00 }, /* ( */
    { 0x00, 0x00, 0x41, 0x22, 0x1C, 0x00 }, /* ) */
    { 0x00, 0x14, 0x08, 0x3E, 0x08, 0x14 }, /* * */
    { 0x00, 0x08, 0x08, 0x3E, 0x08, 0x08 }, /* + */
    { 0x00, 0x00, 0x00, 0xA0, 0x60, 0x00 }, /* , */
    { 0x00, 0x08, 0x08, 0x08, 0x08, 0x08 }, /* - */
    { 0x00, 0x00, 0x60, 0x60, 0x00, 0x00 }, /* . */
    { 0x00, 0x20, 0x10, 0x08, 0x04, 0x02 }, /* / */
    { 0x00, 0x3E, 0x51, 0x49, 0x45, 0x3E }, /* 0 */
    { 0x00, 0x00, 0x42, 0x7F, 0x40, 0x00 }, /* 1 */
    { 0x00, 0x42, 0x61, 0x51, 0x49, 0x46 }, /* 2 */
    { 0x00, 0x21, 0x41, 0x45, 0x4B, 0x31 }, /* 3 */
    { 0x00, 0x18, 0x14, 0x12, 0x7F, 0x10 }, /* 4 */
    { 0x00, 0x27, 0x45, 0x45, 0x45, 0x39 }, /* 5 */
    { 0x00, 0x3C, 0x4A, 0x49, 0x49, 0x30 }, /* 6 */
    { 0x00, 0x01, 0x71, 0x09, 0x05, 0x03 }, /* 7 */
    { 0x00, 0x36, 0x49, 0x49, 0x49, 0x36 }, /* 8 */
    { 0x00, 0x06, 0x49, 0x49, 0x29, 0x1E }, /* 9 */
    { 0x00, 0x00, 0x36, 0x36, 0x00, 0x00 }, /* : */
    { 0x00, 0x00, 0x56, 0x36, 0x00, 0x00 }, /* ; */
    { 0x00, 0x08, 0x14, 0x22, 0x41, 0x00 }, /* < */
    { 0x00, 0x14, 0x14, 0x14, 0x14, 0x14 }, /* = */
    { 0x00, 0x00, 0x41, 0x22, 0x14, 0x08 }, /* > */
    { 0x00, 0x02, 0x01, 0x51, 0x09, 0x06 }, /* ? */
    { 0x00, 0x32, 0x49, 0x59, 0x51, 0x3E }, /* @ */
    { 0x00, 0x7C, 0x12, 0x11, 0x12, 0x7C }, /* A */
    { 0x00, 0x7F, 0x49, 0x49, 0x49, 0x36 }, /* B */
    { 0x00, 0x3E, 0x41, 0x41, 0x41, 0x22 }, /* C */
    { 0x00, 0x7F, 0x41, 0x41, 0x22, 0x1C }, /* D */
    { 0x00, 0x7F, 0x49, 0x49, 0x49, 0x41 }, /* E */
    { 0x00, 0x7F, 0x09, 0x09, 0x09, 0x01 }, /* F */
    { 0x00, 0x3E, 0x41, 0x49, 0x49, 0x7A }, /* G */
    { 0x00, 0x7F, 0x08, 0x08, 0x08, 0x7F }, /* H */
    { 0x00, 0x00, 0x41, 0x7F, 0x41, 0x00 }, /* I */
    { 0x00, 0x20, 0x40, 0x41, 0x3F, 0x01 }, /* J */
    { 0x00, 0x7F, 0x08, 0x14, 0x22, 0x41 }, /* K */
    { 0x00, 0x7F, 0x40, 0x40, 0x40, 0x40 }, /* L */
    { 0x00, 0x7F, 0x02, 0x0C, 0x02, 0x7F }, /* M */
    { 0x00, 0x7F, 0x04, 0x08, 0x10, 0x7F }, /* N */
    { 0x00, 0x3E, 0x41, 0x41, 0x41, 0x3E }, /* O */
    { 0x00, 0x7F, 0x09, 0x09, 0x09, 0x06 }, /* P */
    { 0x00, 0x3E, 0x41, 0x51, 0x21, 0x5E }, /* Q */
    { 0x00, 0x7F, 0x09, 0x19, 0x29, 0x46 }, /* R */
    { 0x00, 0x46, 0x49, 0x49, 0x49, 0x31 }, /* S */
    { 0x00, 0x01, 0x01, 0x7F, 0x01, 0x01 }, /* T */
    { 0x00, 0x3F, 0x40, 0x40, 0x40, 0x3F }, /* U */
    { 0x00, 0x1F, 0x20, 0x40, 0x20, 0x1F }, /* V */
    { 0x00, 0x3F, 0x40, 0x38, 0x40, 0x3F }, /* W */
    { 0x00, 0x63, 0x14, 0x08, 0x14, 0x63 }, /* X */
    { 0x00, 0x07, 0x08, 0x70, 0x08, 0x07 }, /* Y */
    { 0x00, 0x61, 0x51, 0x49, 0x45, 0x43 }, /* Z */
    { 0x00, 0x00, 0x7F, 0x41, 0x41, 0x00 }, /* [ */
    { 0x00, 0x02, 0x04, 0x08, 0x10, 0x20 }, /* \ */
    { 0x00, 0x00, 0x41, 0x41, 0x7F, 0x00 }, /* ] */
    { 0x00, 0x04, 0x02, 0x01, 0x02, 0x04 }, /* ^ */
    { 0x00, 0x40, 0x40, 0x40, 0x40, 0x40 }, /* _ */
    { 0x00, 0x00, 0x01, 0x02, 0x04, 0x00 }, /* ` */
    { 0x00, 0x20, 0x54, 0x54, 0x54, 0x78 }, /* a */
    { 0x00, 0x7F, 0x48, 0x44, 0x44, 0x38 }, /* b */
    { 0x00, 0x38, 0x44, 0x44, 0x44, 0x20 }, /* c */
    { 0x00, 0x38, 0x44, 0x44, 0x48, 0x7F }, /* d */
    { 0x00, 0x38, 0x54, 0x54, 0x54, 0x18 }, /* e */
    { 0x00, 0x08, 0x7E, 0x09, 0x01, 0x02 }, /* f */
    { 0x00, 0x18, 0xA4, 0xA4, 0xA4, 0x7C }, /* g */
    { 0x00, 0x7F, 0x08, 0x04, 0x04, 0x78 }, /* h */
    { 0x00, 0x00, 0x44, 0x7D, 0x40, 0x00 }, /* i */
    { 0x00, 0x40, 0x80, 0x84, 0x7D, 0x00 }, /* j */
    { 0x00, 0x7F, 0x10, 0x28, 0x44, 0x00 }, /* k */
    { 0x00, 0x00, 0x41, 0x7F, 0x40, 0x00 }, /* l */
    { 0x00, 0x7C, 0x04, 0x18, 0x04, 0x78 }, /* m */
    { 0x00, 0x7C, 0x08, 0x04, 0x04, 0x78 }, /* n */
    { 0x00, 0x38, 0x44, 0x44, 0x44, 0x38 }, /* o */
    { 0x00, 0xFC, 0x24, 0x24, 0x24, 0x18 }, /* p */
    { 0x00, 0x18, 0x24, 0x24, 0x18, 0xFC }, /* q */
    { 0x00, 0x7C, 0x08, 0x04, 0x04, 0x08 }, /* r */
    { 0x00, 0x48, 0x54, 0x54, 0x54, 0x20 }, /* s */
    { 0x00, 0x04, 0x3F, 0x44, 0x40, 0x20 }, /* t */
    { 0x00, 0x3C, 0x40, 0x40, 0x20, 0x7C }, /* u */
    { 0x00, 0x1C, 0x20, 0x40, 0x20, 0x1C }, /* v */
    { 0x00, 0x3C, 0x40, 0x30, 0x40, 0x3C }, /* w */
    { 0x00, 0x44, 0x28, 0x10, 0x28, 0x44 }, /* x */
    { 0x00, 0x1C, 0xA0, 0xA0, 0xA0, 0x7C }, /* y */
    { 0x00, 0x44, 0x64, 0x54, 0x4C, 0x44 }, /* z */
    { 0x00, 0x00, 0x08, 0x36, 0x41, 0x00 }, /* { */
    { 0x00, 0x00, 0x00, 0x7F, 0x00, 0x00 }, /* | */
    { 0x00, 0x00, 0x41, 0x36, 0x08, 0x00 }, /* } */
    { 0x00, 0x08, 0x04, 0x08, 0x10, 0x08 }  /* ~ */
};

/* ----------------------------- SSD1306 软件模拟 I2C 底层 ----------------------------- */

static inline void oled_scl(uint8_t lvl)
{
    HAL_GPIO_WritePin(OLED_SCL_PORT, OLED_SCL_PIN, lvl ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static inline void oled_sda(uint8_t lvl)
{
    HAL_GPIO_WritePin(OLED_SDA_PORT, OLED_SDA_PIN, lvl ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static inline void oled_i2c_delay(void)
{
    volatile uint32_t d = 14U; /* ~1.5us @ 72MHz */
    while (d--)
    {
        __NOP();
    }
}

static void oled_i2c_start(void)
{
    oled_sda(1U);
    oled_scl(1U);
    oled_i2c_delay();
    oled_sda(0U);
    oled_i2c_delay();
    oled_scl(0U);
}

static void oled_i2c_stop(void)
{
    oled_sda(0U);
    oled_scl(1U);
    oled_i2c_delay();
    oled_sda(1U);
    oled_i2c_delay();
}

static void oled_i2c_write_byte(uint8_t byte)
{
    for (uint8_t i = 0; i < 8U; i++)
    {
        oled_sda((byte & 0x80U) ? 1U : 0U);
        oled_i2c_delay();
        oled_scl(1U);
        oled_i2c_delay();
        oled_scl(0U);
        byte <<= 1U;
    }
    /* 释放 SDA 产生第 9 个 ACK 时钟脉冲 */
    oled_sda(1U);
    oled_i2c_delay();
    oled_scl(1U);
    oled_i2c_delay();
    oled_scl(0U);
}

static void oled_write_cmd(uint8_t cmd)
{
    oled_i2c_start();
    oled_i2c_write_byte(OLED_I2C_ADDR);
    oled_i2c_write_byte(0x00U);
    oled_i2c_write_byte(cmd);
    oled_i2c_stop();
}

static void oled_set_pos(uint8_t x, uint8_t page)
{
    oled_write_cmd((uint8_t)(0xB0U | (page & 0x07U)));
    oled_write_cmd((uint8_t)(0x10U | ((x >> 4U) & 0x0FU)));
    oled_write_cmd((uint8_t)(x & 0x0FU));
}

/**
 * @brief 确保软件 I2C 总线空闲高电平并发送 SSD1306 128×64 初始化指令序列（PB11/PB13 引脚已由 MX_GPIO_Init 初始化）
 */
void hal_oled_init(void)
{
    oled_scl(1U);
    oled_sda(1U);
    HAL_Delay(50U);

    static const uint8_t init_cmds[] = { /* SSD1306 128x64 上电初始化命令序列 */
        0xAEU,       /* Display OFF */
        0xD5U, 0x80U,/* Display clock divide ratio */
        0xA8U, 0x3FU,/* Multiplex ratio = 64 */
        0xD3U, 0x00U,/* Display offset = 0 */
        0x40U,       /* Start line = 0 */
        0x8DU, 0x14U,/* Enable charge pump */
        0x20U, 0x02U,/* Page addressing mode */
        0xA1U,       /* Segment remap */
        0xC8U,       /* COM scan dir remapped */
        0xDAU, 0x12U,/* COM pins config */
        0x81U, 0xCFU,/* Contrast */
        0xD9U, 0xF1U,/* Pre-charge */
        0xDBU, 0x40U,/* VCOMH deselect */
        0xA4U,       /* Display RAM */
        0xA6U,       /* Normal display */
        0xAFU        /* Display ON */
    };

    for (uint8_t i = 0; i < sizeof(init_cmds); i++)
    {
        oled_write_cmd(init_cmds[i]);
    }

    hal_oled_clear();
}

void hal_oled_clear(void)
{
    for (uint8_t page = 0; page < 8U; page++)
    {
        oled_set_pos(0U, page);
        oled_i2c_start();
        oled_i2c_write_byte(OLED_I2C_ADDR);
        oled_i2c_write_byte(0x40U);
        for (uint8_t col = 0; col < 128U; col++)
        {
            oled_i2c_write_byte(0x00U);
        }
        oled_i2c_stop();
    }
}

void hal_oled_show_line(uint8_t page, const char *str)
{
    if (page >= 8U || str == NULL)
    {
        return;
    }

    char buf[22];             /* 固定补齐 21 字符的显示行缓存 */
    size_t len = strlen(str); /* 输入字符串实际长度 */
    for (uint8_t i = 0; i < 21U; i++)
    {
        buf[i] = (i < len) ? str[i] : ' ';
    }
    buf[21] = '\0';

    oled_set_pos(0U, page);
    oled_i2c_start();
    oled_i2c_write_byte(OLED_I2C_ADDR);
    oled_i2c_write_byte(0x40U);

    for (uint8_t c = 0; c < 21U; c++)
    {
        uint8_t ch = (uint8_t)buf[c]; /* 当前 ASCII 字符 */
        if (ch < 0x20U || ch > 0x7EU)
        {
            ch = '?';
        }
        const uint8_t *glyph = s_font6x8[ch - 0x20U]; /* 指向 6x8 字模首字节 */
        for (uint8_t col = 0; col < 6U; col++)
        {
            oled_i2c_write_byte(glyph[col]);
        }
    }
    /* 补齐第 127~128 列像素 */
    oled_i2c_write_byte(0x00U);
    oled_i2c_write_byte(0x00U);
    oled_i2c_stop();
}

/**
 * @brief 将系统运行枚举转换为简洁的 OLED 短标识
 */
static const char *state_to_str(sys_state_t st)
{
    switch (st)
    {
    case SYS_STATE_INIT:     return "INIT";
    case SYS_STATE_READY:    return "READY";
    case SYS_STATE_RUNNING:  return "RUN";
    case SYS_STATE_STOP:     return "STOP";
    case SYS_STATE_FALLEN:   return "FALL";
    case SYS_STATE_FINISHED: return "DONE";
    case SYS_STATE_ERROR:    return "ERR";
    default:                 return "?";
    }
}

/**
 * @brief 将 8 路循迹掩码格式化为 "10110000" 二进制字符串（左->右）
 */
static void format_track_bits(uint8_t bits, char *out9)
{
    for (uint8_t i = 0; i < 8U; i++)
    {
        out9[i] = ((bits >> (7U - i)) & 1U) ? '1' : '0';
    }
    out9[8] = '\0';
}

/**
 * @brief 主界面渲染 (第 1 页)：重点展示运行状态、实时倾角、WDD35D4 ADC/电压与里程
 */
void hal_display_home(const system_status_t *sys,
                      const attitude_state_t *att,
                      const pendulum_ctrl_state_t *ctrl,
                      const track_state_t *trk,
                      const ctrl_params_t *params)
{
    char line[24];      /* OLED 单行文本格式化缓冲 (6x8 每行至多 21 字符) */
    char trk_str[10];   /* 8 路循迹状态 "10110000" 字符串 */
    format_track_bits(trk->bits, trk_str);

    const char *mode_str = (sys->run_mode == RUN_MODE_BALANCE) ? "BAL" : "TRK";          /* 当前运行模式简写 */
    const char *fault_str = sys->sensor_fault ? "ADC!" : (att->in_deadzone ? "DZ!" : "OK"); /* 传感器健康标识 */
    snprintf(line, sizeof(line), "%s ST:%-5s %s",
             mode_str, state_to_str(sys->state), fault_str);
    hal_oled_show_line(0U, line);

    snprintf(line, sizeof(line), "Ang:%+6.2f deg", att->pendulum_angle_deg);
    hal_oled_show_line(1U, line);

    snprintf(line, sizeof(line), "ADC:%4u  V:%4.2fV", att->raw_adc, att->raw_voltage);
    hal_oled_show_line(2U, line);

    snprintf(line, sizeof(line), "Spd:%+4.0f Dis:%4.0f", ctrl->forward_speed, ctrl->odom_distance_mm);
    hal_oled_show_line(3U, line);

    snprintf(line, sizeof(line), "Cor:%u  T:%5.1fs", ctrl->corner_count, ctrl->run_time_ms / 1000.0f);
    hal_oled_show_line(4U, line);

    snprintf(line, sizeof(line), "T:%s e:%+4.1f", trk_str, trk->line_error);
    hal_oled_show_line(5U, line);

    snprintf(line, sizeof(line), "Z:%+5.2f  FL:%u%s",
             params->zero_angle_deg, sys->flash_loaded, sys->flash_saved_flag ? "*" : " ");
    hal_oled_show_line(6U, line);

    /* 第 7 行实时显示视觉识别到的完整三位数及模3结果 (例: NUM:048 M:2) */
    if (sys->digit_valid)
    {
        snprintf(line, sizeof(line), "NUM:%u%u%u M:%u",
                 (unsigned)sys->digit_d1, (unsigned)sys->digit_d2,
                 (unsigned)sys->digit_d3, (unsigned)sys->digit_mod3);
    }
    else
    {
        snprintf(line, sizeof(line), "NUM:--- M:-");
    }
    hal_oled_show_line(7U, line);
}

/**
 * @brief 调参界面渲染 (第 2 页)：带 '>' 光标显示当前 13 项可在线修改的参数
 */
void hal_display_params(const system_status_t *sys, const ctrl_params_t *params)
{
    char line[24];                                                               /* OLED 单行格式化缓冲 */
    uint8_t idx = sys->param_select_idx;                                         /* 当前光标选中的参数序号 (0~12) */
    const char *mode_str = (sys->run_mode == RUN_MODE_BALANCE) ? "BAL" : "TRK";  /* 当前运行模式简写 */

    snprintf(line, sizeof(line), "PAR[%2u/13] %s", (unsigned)(idx + 1U), state_to_str(sys->state));
    hal_oled_show_line(0U, line);

    snprintf(line, sizeof(line), "%cUKp:%5.1f %cUKi:%5.2f",
             (idx == 0U) ? '>' : ' ', params->upright_kp,
             (idx == 1U) ? '>' : ' ', params->upright_ki);
    hal_oled_show_line(1U, line);

    snprintf(line, sizeof(line), "%cUKd:%5.1f %cPos:%4.2f",
             (idx == 2U) ? '>' : ' ', params->upright_kd,
             (idx == 3U) ? '>' : ' ', params->arm_pos_kp);
    hal_oled_show_line(2U, line);

    snprintf(line, sizeof(line), "%cVKp:%5.2f %cVKi:%5.3f",
             (idx == 4U) ? '>' : ' ', params->velocity_kp,
             (idx == 5U) ? '>' : ' ', params->velocity_ki);
    hal_oled_show_line(3U, line);

    snprintf(line, sizeof(line), "%cTKp:%5.1f %cTKd:%5.1f",
             (idx == 6U) ? '>' : ' ', params->turn_kp,
             (idx == 7U) ? '>' : ' ', params->turn_kd);
    hal_oled_show_line(4U, line);

    snprintf(line, sizeof(line), "%cZ:%+6.2f  %cSpd:%4.0f",
             (idx == 8U) ? '>' : ' ', params->zero_angle_deg,
             (idx == 9U) ? '>' : ' ', params->base_speed_mm_s);
    hal_oled_show_line(5U, line);

    snprintf(line, sizeof(line), "%cLap:%4.0f  %cMode:%s",
             (idx == 10U) ? '>' : ' ', params->lap_distance_mm,
             (idx == 11U) ? '>' : ' ', mode_str);
    hal_oled_show_line(6U, line);

    snprintf(line, sizeof(line), "%cPK:%.4f K3:+ K4:-",
             (idx == 12U) ? '>' : ' ', params->arm_pos_zero_k);
    hal_oled_show_line(7U, line);
}

/**
 * @brief 传感器与电机调试界面渲染 (第 3 页)：核查 WDD35D4 电压/死区、编码器转速与 PWM 极性
 */
void hal_display_sensor(const attitude_state_t *att,
                        const pendulum_ctrl_state_t *ctrl,
                        const track_state_t *trk)
{
    char line[24];    /* OLED 单行文本缓冲 */
    char trk_str[10]; /* 8 路循迹二进制字符串 */
    format_track_bits(trk->bits, trk_str);

    hal_oled_show_line(0U, "SENSOR WDD35D4 (PA4)");

    snprintf(line, sizeof(line), "ADC:%4u V:%4.2f %s",
             att->raw_adc, att->raw_voltage, att->in_deadzone ? "DZ!" : "OK ");
    hal_oled_show_line(1U, line);

    snprintf(line, sizeof(line), "Ang:%+6.2f G:%+5.1f", att->pendulum_angle_deg, att->pendulum_gyro_dps);
    hal_oled_show_line(2U, line);

    snprintf(line, sizeof(line), "VL:%+4.0f VR:%+4.0f", ctrl->wheel_speed_l, ctrl->wheel_speed_r);
    hal_oled_show_line(3U, line);

    snprintf(line, sizeof(line), "T%+4.0f V%+4.0f P%+4ld",
             ctrl->pendulum_target_cps, ctrl->pendulum_speed_cps, (long)ctrl->pendulum_pos_cnt);
    hal_oled_show_line(4U, line);

    snprintf(line, sizeof(line), "L%+4ld R%+4ld P%+4ld",
             (long)(ctrl->motor_pwm_l / 100),
             (long)(ctrl->motor_pwm_r / 100),
             (long)(ctrl->motor_pwm_p / 100));
    hal_oled_show_line(5U, line);

    snprintf(line, sizeof(line), "Trk:%s c:%u", trk_str, trk->active_count);
    hal_oled_show_line(6U, line);

    snprintf(line, sizeof(line), "Err:%+5.2f Crn:%u", trk->line_error, trk->corner_dir);
    hal_oled_show_line(7U, line);
}
