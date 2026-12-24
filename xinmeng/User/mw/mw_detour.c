/**
 * @file    mw_detour.c
 * @brief   发挥部分：全白纸前停车 + 数字模 3 绕行状态机实现
 * @note    几何设定（白底 100×100cm、纸 10×10cm 覆盖黑线中段、车 20×18cm）：
 *          - 正常循迹阶段（DET_IDLE）持续监测：居中压线后突然 8 路全白（排除直角弯/横线/偏出边缘）
 *            立即直线刹停并经 DETOUR_WHITE_CONFIRM_MS 确认后进入 DET_WAIT_DIGIT；
 *          - DET_WAIT_DIGIT 保持底盘静止（倒立摆照常平衡）：
 *            * 正常模式：等待视觉串口收到有效数字帧（mw_detour_trigger）；
 *            * 测试模拟模式（mw_detour_set_mock）：停驻指定时长后按预设 mod3 动作；
 *          - 收到动作后建立局部坐标（x=前进方向, y=左为正，纸约在 x∈[0, PAPER_LEN], y∈[-50, +50]）：
 *            * mod=0：直行压过白纸，走过 DETOUR_MOD0_MIN_MM 且纸后重新压线即交还循迹；
 *            * mod=1/2：先沿 0° 直线倒退 DETOUR_BACKUP_MM 使轮轴退至纸前净空区（x ≈ -DETOUR_CLEAR），
 *              防止原地转向扫压白纸；随后原地转 ±90° -> 横移 DETOUR_LATERAL_MM -> 回正 0° ->
 *              沿纸侧直行 PAPER_LEN + 2*CLEAR -> 原地转 ∓90° 垂直找线 -> 补前伸距 DETOUR_SENSOR_OFFSET_MM ->
 *              原地回正至 0°（|航向|<=DETOUR_ALIGN_LOCK_DEG 且中区 4 路压线提前锁定）并交还循迹；
 *          - 航向由左右轮编码器差速积分推算 (Δθ = (dr-dl)/轮距)，无陀螺仪。
 */
#include "mw_detour.h"
#include "app_config.h"
#include "hal_track.h"
#include <math.h>

typedef enum
{
    DET_IDLE = 0,           /* 空闲，正常循迹并监测居中进入全白（10×10cm 白纸） */
    DET_WAIT_DIGIT,         /* 已在白纸前刹停，等待数字识别结果（或测试模拟停顿） */
    DET_MOD0_WAIT_SEEN,     /* mod=0 直行：直行通过白纸，等待纸后重新出现黑线 */
    DET_BACKUP,             /* mod=1/2 倒退：沿 0° 直线后退 DETOUR_BACKUP_MM 留出转向净空 */
    DET_TURN1,              /* 原地转向 s_dir*90°（朝绕行侧） */
    DET_STRAIGHT1,          /* 横向直行 DETOUR_LATERAL_MM */
    DET_TURN2,              /* 原地回转 90°，车头重新平行黑线 */
    DET_STRAIGHT2,          /* 沿纸侧直行通过：PAPER_LEN + 2*CLEAR */
    DET_TURN3,              /* 原地转向 -s_dir*90°（垂直面向黑线） */
    DET_REJOIN,             /* 垂直朝黑线直行找线（保持航向 -s_dir*90°） */
    DET_REJOIN_OVERSHOOT,   /* 压线后继续直行 DETOUR_SENSOR_OFFSET_MM 使轮轴中心靠近黑线 */
    DET_ALIGN               /* 原地回正至 heading=0°（中区 4 路压线提前锁定交还循迹） */
} detour_state_t;

static volatile detour_state_t s_state = DET_IDLE;
static uint8_t s_mod3 = 0U;                 /* 当前动作模式 0/1/2 */
static int8_t s_dir = 1;                    /* +1=左侧绕行(mod1), -1=右侧绕行(mod2) */
static uint8_t s_last_centered = 0U;        /* 1=丢线前处于直线居中压线态（允许触发全白停车） */
static uint32_t s_white_ms = 0U;            /* 连续全白累计时长 (ms) */
static uint32_t s_corner_block_ms = 0U;     /* 直角/横线后的全白屏蔽剩余时长 (ms) */
static float s_cooldown_left_mm = 0.0f;     /* 本次动作完成后屏蔽再次全白触发的剩余里程 (mm) */
static volatile uint8_t s_rx_ready = 0U;    /* 1=已收到有效视觉数字帧（纸前等待或接近纸张前保鲜期内） */
static volatile uint8_t s_rx_mod3 = 0U;     /* 待消费的视觉模 3 结果 */
static volatile uint32_t s_rx_age_ms = 0U;  /* DET_IDLE 提前缓存数字帧的已过时间 (ms) */
static uint8_t s_mock_enable = 0U;          /* 1=测试模拟识别模式（全白停车后定时执行） */
static uint8_t s_mock_mod3 = 1U;            /* 测试模拟模 3 动作 */
static uint32_t s_mock_wait_ms = DETOUR_MOCK_WAIT_MS;
static float s_heading_rad = 0.0f;          /* 相对起动绕行时的累计航向 (rad, 左转为正) */
static float s_target_heading = 0.0f;       /* 当前转向/保持目标航向 (rad) */
static float s_phase_dist = 0.0f;           /* 当前直行/倒退阶段已走里程 (mm) */
static uint32_t s_phase_ms = 0U;            /* 当前阶段持续毫秒 */
static float s_seg_odom = 0.0f;             /* 本次绕行累计前向里程 (mm，倒车为负) */
static float s_seg_progress = 0.0f;         /* 本次绕行沿黑线方向的投影里程 (mm) */
static float s_lap_extra_total = 0.0f;      /* 历次绕行累计多余里程 (mm) */

#define DETOUR_TURN_TOL_RAD ((DETOUR_TURN_TOL_DEG) * 0.0174532925f)
#define DETOUR_TURN_SLOW_RAD ((DETOUR_TURN_SLOW_DEG) * 0.0174532925f)
#define DETOUR_ALIGN_LOCK_RAD ((DETOUR_ALIGN_LOCK_DEG) * 0.0174532925f)

/**
 * @brief 重置绕行状态机、全白监测状态、累计附加里程与模拟配置
 */
void mw_detour_reset(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    s_state = DET_IDLE;
    s_mod3 = 0U;
    s_dir = 1;
    s_last_centered = 0U;
    s_white_ms = 0U;
    s_corner_block_ms = 0U;
    s_cooldown_left_mm = 0.0f;
    s_rx_ready = 0U;
    s_rx_mod3 = 0U;
    s_rx_age_ms = 0U;
    s_mock_enable = 0U;
    s_mock_mod3 = 1U;
    s_mock_wait_ms = DETOUR_MOCK_WAIT_MS;
    s_heading_rad = 0.0f;
    s_target_heading = 0.0f;
    s_phase_dist = 0.0f;
    s_phase_ms = 0U;
    s_seg_odom = 0.0f;
    s_seg_progress = 0.0f;
    s_lap_extra_total = 0.0f;
    if (primask == 0U)
    {
        __enable_irq();
    }
}

/**
 * @brief 配置全白停车后的模拟识别动作（用于 TEST_DETOUR）
 */
void mw_detour_set_mock(uint8_t enable, uint8_t mod3, uint32_t wait_ms)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    s_mock_enable = enable ? 1U : 0U;
    s_mock_mod3 = (mod3 <= 2U) ? mod3 : 0U;
    s_mock_wait_ms = wait_ms;
    if (primask == 0U)
    {
        __enable_irq();
    }
}

/**
 * @brief 收到视觉数字帧后调用：在纸前等待态 (DET_WAIT_DIGIT) 或非冷却循迹态 (DET_IDLE) 锁存触发
 * @note  兼容树莓派单次发送：接近白纸时提前识别到的数字会保鲜 DETOUR_PRE_DIGIT_TTL_MS，
 *        遇全白刹停稳住后自动消费；若到纸前才识别到则立即触发。
 */
void mw_detour_trigger(uint8_t mod3)
{
    uint32_t primask;

    if (mod3 > 2U || s_mock_enable)
    {
        return;
    }

    primask = __get_PRIMASK();
    __disable_irq();
    if (s_state == DET_WAIT_DIGIT || (s_state == DET_IDLE && s_cooldown_left_mm <= 0.0f))
    {
        s_rx_mod3 = mod3;
        s_rx_ready = 1U;
        s_rx_age_ms = 0U;
    }
    if (primask == 0U)
    {
        __enable_irq();
    }
}

uint8_t mw_detour_busy(void)
{
    return (s_state != DET_IDLE) ? 1U : 0U;
}

uint8_t mw_detour_get_state(void)
{
    return (uint8_t)s_state;
}

float mw_detour_lap_extra_mm(void)
{
    return s_lap_extra_total;
}

/**
 * @brief 结束本次绕行/过纸（累计多余里程、启动防重触发冷却，回到空闲由正常循迹接管）
 */
static void detour_finish(void)
{
    float extra = s_seg_odom - s_seg_progress; /* 估算相对沿黑线直行的多余里程 */
    if (extra > 0.0f)
    {
        s_lap_extra_total += extra;
    }
    s_cooldown_left_mm = DETOUR_COOLDOWN_DIST_MM;
    s_white_ms = 0U;
    s_last_centered = 0U;
    s_rx_ready = 0U;
    s_rx_age_ms = 0U;
    s_state = DET_IDLE;
}

/**
 * @brief 纸前确认模 3 结果后启动动作：清零局部姿态并进入对应首阶段
 */
static void detour_begin_action(uint8_t mod3)
{
    s_mod3 = mod3;
    s_heading_rad = 0.0f;
    s_target_heading = 0.0f;
    s_phase_dist = 0.0f;
    s_phase_ms = 0U;
    s_seg_odom = 0.0f;
    s_seg_progress = 0.0f;

    if (s_mod3 == 0U)
    {
        s_state = DET_MOD0_WAIT_SEEN; /* 结果 0: 直行压过白纸，直到纸后重新看见黑线 */
    }
    else
    {
        s_dir = (s_mod3 == 1U) ? 1 : -1; /* 1=左绕, 2=右绕 */
        if (DETOUR_BACKUP_MM > 0.0f)
        {
            s_target_heading = 0.0f;
            s_state = DET_BACKUP; /* 先直线倒退留出转向净空，确保原地转向不压纸 */
        }
        else
        {
            s_target_heading = (float)s_dir * 1.57079633f;
            s_state = DET_TURN1;
        }
    }
}

/**
 * @brief 直行/倒退阶段航向保持：按目标航向差生成左右轮目标速度（speed<0 时同样收敛）
 */
static void detour_straight_outputs(float speed, float target_heading, float *target_vl, float *target_vr)
{
    float corr = DETOUR_HEADING_KP * (target_heading - s_heading_rad); /* 航向修正轮速差 */
    if (corr > DETOUR_TURN_SPEED_MM_S)
    {
        corr = DETOUR_TURN_SPEED_MM_S;
    }
    else if (corr < -DETOUR_TURN_SPEED_MM_S)
    {
        corr = -DETOUR_TURN_SPEED_MM_S;
    }
    /* 需要向左转(heading 增大, corr>0): 右轮速度相对左轮更大 (vr - vl = +2*corr) */
    *target_vl = speed - corr;
    *target_vr = speed + corr;
}

/**
 * @brief 原地差速转向输出控制器
 * @return 1=已转到目标航向（或超时）, 0=仍在转向
 */
static uint8_t detour_turn_outputs(float target_heading, uint32_t timeout_ms, float *target_vl, float *target_vr)
{
    float rem = target_heading - s_heading_rad; /* 剩余需转动角度 (rad, 正=左转) */
    *target_vl = 0.0f;
    *target_vr = 0.0f;

    if (fabsf(rem) <= DETOUR_TURN_TOL_RAD || s_phase_ms >= timeout_ms)
    {
        *target_vl = 0.0f;
        *target_vr = 0.0f;
        return 1U;
    }

    float abs_rem = fabsf(rem);
    float spd = DETOUR_TURN_SPEED_MM_S;
    if (abs_rem < DETOUR_TURN_SLOW_RAD && DETOUR_TURN_SLOW_RAD > 0.001f)
    {
        spd = DETOUR_TURN_MIN_SPEED_MM_S +
              (DETOUR_TURN_SPEED_MM_S - DETOUR_TURN_MIN_SPEED_MM_S) * (abs_rem / DETOUR_TURN_SLOW_RAD);
    }

    if (rem > 0.0f)
    {
        /* 左转: 左轮后退, 右轮前进 */
        *target_vl = -spd;
        *target_vr = spd;
    }
    else
    {
        /* 右转: 左轮前进, 右轮后退 */
        *target_vl = spd;
        *target_vr = -spd;
    }
    return 0U;
}

/**
 * @brief 5ms 绕行控制步进
 */
uint8_t mw_detour_step(float dl_mm,
                       float dr_mm,
                       float dt_s,
                       const track_state_t *trk,
                       float *target_vl,
                       float *target_vr)
{
    float ds = 0.5f * (dl_mm + dr_mm);                      /* 本拍车身前进位移 (mm) */
    float dyaw = (dr_mm - dl_mm) / (DETOUR_WHEEL_BASE_MM);  /* 本拍航向变化 (rad) */
    uint32_t dt_ms;

    if (target_vl == NULL || target_vr == NULL || trk == NULL)
    {
        return 0U;
    }
    if (dt_s < 0.001f)
    {
        dt_s = 0.001f;
    }
    dt_ms = (uint32_t)(dt_s * 1000.0f + 0.5f);
    if (dt_ms == 0U)
    {
        dt_ms = 1U;
    }

    /* 空闲态：正常循迹，同时监测“直线居中压线 -> 8 路全白(10×10cm 白纸)” */
    if (s_state == DET_IDLE)
    {
        if (trk->corner_dir != 0U || trk->cross_line != 0U)
        {
            s_corner_block_ms = DETOUR_CORNER_BLOCK_MS;
        }
        else if (s_corner_block_ms > dt_ms)
        {
            s_corner_block_ms -= dt_ms;
        }
        else
        {
            s_corner_block_ms = 0U;
        }

        if (s_cooldown_left_mm > 0.0f && ds > 0.0f)
        {
            s_cooldown_left_mm -= ds;
            if (s_cooldown_left_mm < 0.0f)
            {
                s_cooldown_left_mm = 0.0f;
            }
        }

        if (s_rx_ready)
        {
            s_rx_age_ms += dt_ms;
            if (s_rx_age_ms > DETOUR_PRE_DIGIT_TTL_MS)
            {
                s_rx_ready = 0U;
                s_rx_age_ms = 0U;
            }
        }

        if (!trk->line_lost && trk->active_count > 0U)
        {
            s_white_ms = 0U;
            s_last_centered = (trk->active_count <= 4U &&
                               trk->corner_dir == 0U &&
                               trk->cross_line == 0U &&
                               (trk->bits & 0x81U) == 0U &&
                               fabsf(trk->line_error) <= DETOUR_WHITE_MAX_ERR) ? 1U : 0U;
            return 0U;
        }

        /* 8 路全白：仅当此前居中压线、非直角冷却且不在刚过纸冷却内时，立即直线刹停并消抖确认 */
        if (s_last_centered && s_corner_block_ms == 0U && s_cooldown_left_mm <= 0.0f)
        {
            s_white_ms += dt_ms;
            *target_vl = 0.0f;
            *target_vr = 0.0f;
            if (s_white_ms >= DETOUR_WHITE_CONFIRM_MS)
            {
                s_state = DET_WAIT_DIGIT;
                s_phase_ms = 0U;
                s_phase_dist = 0.0f;
                s_white_ms = 0U;
                s_last_centered = 0U;
            }
            return 1U;
        }

        s_white_ms = 0U;
        return 0U;
    }

    s_phase_ms += dt_ms;

    /* 纸前停车等待识别态：底盘锁零，不累计局部航向（避免停驻抖动漂移） */
    if (s_state == DET_WAIT_DIGIT)
    {
        *target_vl = 0.0f;
        *target_vr = 0.0f;
        if (s_mock_enable)
        {
            if (s_phase_ms >= s_mock_wait_ms)
            {
                detour_begin_action(s_mock_mod3);
            }
        }
        else
        {
            uint8_t has_digit = 0U;
            uint8_t mod3 = 0U;
            if (s_phase_ms >= DETOUR_STOP_SETTLE_MS && s_rx_ready)
            {
                mod3 = s_rx_mod3;
                s_rx_ready = 0U;
                s_rx_age_ms = 0U;
                has_digit = 1U;
            }
            if (has_digit)
            {
                detour_begin_action(mod3);
            }
            else if (DETOUR_WAIT_DIGIT_TIMEOUT_MS > 0U && s_phase_ms >= DETOUR_WAIT_DIGIT_TIMEOUT_MS)
            {
                detour_finish();
                return 0U;
            }
        }
        return 1U;
    }

    /* 动作执行阶段：累计局部姿态与里程 */
    s_heading_rad += dyaw;
    s_seg_odom += ds;
    s_seg_progress += ds * cosf(s_heading_rad);

    switch (s_state)
    {
    case DET_MOD0_WAIT_SEEN:
        /* 结果 0：直行压过白纸，至少走过 DETOUR_MOD0_MIN_MM 后见黑线即交还循迹 */
        detour_straight_outputs(DETOUR_SPEED_MM_S, 0.0f, target_vl, target_vr);
        s_phase_dist += ds;
        if (s_phase_dist >= DETOUR_MOD0_MIN_MM && trk->active_count > 0U && !trk->line_lost)
        {
            detour_finish();
            return 0U;
        }
        if (s_phase_ms >= 2500U)
        {
            detour_finish();
            return 0U;
        }
        break;

    case DET_BACKUP:
        /* 结果 1/2：先沿 0° 直线倒退 DETOUR_BACKUP_MM，使车轮完全退出纸前转向扫掠区 */
        detour_straight_outputs(-DETOUR_BACKUP_SPEED_MM_S, 0.0f, target_vl, target_vr);
        s_phase_dist -= ds; /* 倒退时 ds < 0，取反累计已退里程 */
        if (s_phase_dist >= DETOUR_BACKUP_MM || s_phase_ms >= 3000U)
        {
            s_target_heading = (float)s_dir * 1.57079633f; /* ±90° */
            s_state = DET_TURN1;
            s_phase_dist = 0.0f;
            s_phase_ms = 0U;
        }
        break;

    case DET_TURN1:
        if (detour_turn_outputs(s_target_heading, DETOUR_TURN_TIMEOUT_MS, target_vl, target_vr))
        {
            s_state = DET_STRAIGHT1;
            s_phase_dist = 0.0f;
            s_phase_ms = 0U;
            s_target_heading = (float)s_dir * 1.57079633f;
        }
        break;

    case DET_STRAIGHT1:
        detour_straight_outputs(DETOUR_SPEED_MM_S, s_target_heading, target_vl, target_vr);
        s_phase_dist += ds;
        if (s_phase_dist >= DETOUR_LATERAL_MM || s_phase_ms >= 3000U)
        {
            /* 横向偏移完成，准备回正车头平行黑线 */
            s_target_heading = 0.0f;
            s_state = DET_TURN2;
            s_phase_dist = 0.0f;
            s_phase_ms = 0U;
        }
        break;

    case DET_TURN2:
        if (detour_turn_outputs(0.0f, DETOUR_TURN_TIMEOUT_MS, target_vl, target_vr))
        {
            s_state = DET_STRAIGHT2;
            s_phase_dist = 0.0f;
            s_phase_ms = 0U;
            s_target_heading = 0.0f;
        }
        break;

    case DET_STRAIGHT2:
        detour_straight_outputs(DETOUR_SPEED_MM_S, 0.0f, target_vl, target_vr);
        s_phase_dist += ds;
        if (s_phase_dist >= (DETOUR_PAPER_LEN_MM + 2.0f * DETOUR_CLEAR_MM) || s_phase_ms >= 6000U)
        {
            /* 已完全越过白纸，原地转 90° 垂直面向黑线 */
            s_target_heading = -(float)s_dir * 1.57079633f;
            s_state = DET_TURN3;
            s_phase_dist = 0.0f;
            s_phase_ms = 0U;
        }
        break;

    case DET_TURN3:
        if (detour_turn_outputs(s_target_heading, DETOUR_TURN_TIMEOUT_MS, target_vl, target_vr))
        {
            s_state = DET_REJOIN;
            s_phase_dist = 0.0f;
            s_phase_ms = 0U;
        }
        break;

    case DET_REJOIN:
        /* 垂直朝黑线直行找线，至少走过 DETOUR_REJOIN_MIN_MM 后允许压线触发 */
        detour_straight_outputs(DETOUR_SPEED_MM_S, s_target_heading, target_vl, target_vr);
        s_phase_dist += ds;
        if (s_phase_dist >= DETOUR_REJOIN_MIN_MM && trk->active_count > 0U && !trk->line_lost)
        {
            s_phase_dist = 0.0f;
            s_phase_ms = 0U;
            if (DETOUR_SENSOR_OFFSET_MM > 0.0f)
            {
                s_state = DET_REJOIN_OVERSHOOT;
            }
            else
            {
                s_target_heading = 0.0f;
                s_state = DET_ALIGN;
            }
        }
        else if (s_phase_dist >= DETOUR_REJOIN_MAX_MM || s_phase_ms >= 3000U)
        {
            /* 达到最大横移里程仍未见线：原地回正平行黑线，防止冲出白底 */
            s_target_heading = 0.0f;
            s_state = DET_ALIGN;
            s_phase_dist = 0.0f;
            s_phase_ms = 0U;
        }
        break;

    case DET_REJOIN_OVERSHOOT:
        /* 压线后继续补走传感器前伸距，使轮轴中心靠近黑线 */
        detour_straight_outputs(DETOUR_SPEED_MM_S, s_target_heading, target_vl, target_vr);
        s_phase_dist += ds;
        if (s_phase_dist >= DETOUR_SENSOR_OFFSET_MM || s_phase_ms >= 1000U)
        {
            s_target_heading = 0.0f;
            s_state = DET_ALIGN;
            s_phase_dist = 0.0f;
            s_phase_ms = 0U;
        }
        break;

    case DET_ALIGN:
        /* 接近正方向时若中区 4 路 (bit5~bit2) 压线则提前锁定，无缝交还正常循迹 PD */
        if (fabsf(s_heading_rad) <= DETOUR_ALIGN_LOCK_RAD && (trk->bits & 0x3CU) != 0U)
        {
            detour_finish();
            return 0U;
        }
        if (detour_turn_outputs(0.0f, DETOUR_TURN_TIMEOUT_MS, target_vl, target_vr))
        {
            detour_finish();
            return 0U;
        }
        break;

    default:
        s_state = DET_IDLE;
        return 0U;
    }

    return 1U;
}
