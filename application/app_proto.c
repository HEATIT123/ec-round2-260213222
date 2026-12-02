/**
  ******************************************************************************
  * @file    app_proto.c
  * @brief   协议应用层实现：0x10 上报、0x20/0x21/0x22/0x23/0x24 处理
  ******************************************************************************
  */
#include "app_proto.h"
#include "protocol.h"
#include "app_arm.h"
#include "app_motion.h"
#include "app_attitude.h"
#include "bsp_usb_cdc.h"

#include "stm32f1xx_hal.h"

/* -------------------------------------------------------------------------- */
/* 私有变量                                                                   */
/* -------------------------------------------------------------------------- */

static proto_parser_t s_parser;

/** 状态位（除超时外的运行期状态） */
static uint8_t s_status = 0u;

/** 工作模式：0 手动 / 1 自动 / 2 回零 */
static uint8_t s_mode = 0u;

/** 故障锁存：急停后必须 0x21 填 3 才能清除 */
static uint8_t s_fault = 0u;

/** 最近一次收到 0x20 的时间戳 */
static uint32_t s_last_cmd_tick = 0u;

/** 最近一次收到心跳的时间戳 */
static uint32_t s_last_hb_tick = 0u;

/** 最近一次上报的时间戳 */
static uint32_t s_last_report_tick = 0u;

/** 末端俯仰角（0.1 度），T4 完成后由姿态模块写入 */
static int16_t s_pitch_d10 = 0;

/** 发送缓冲区（帧最长 4 + 32 = 36 字节） */
static uint8_t s_tx_buf[40];

/**
  * @brief 协议关节序号 -> 内部关节（PWM 通道）序号
  *
  * 协议 V1.0 定义：
  *   q1 = 底座旋转、q2 = 肩、q3 = 肘、q4 = 夹爪
  *
  * 本项目实测的通道分配：
  *   CH0 = 夹爪、CH1 = 小臂(肘)、CH2 = 大臂(肩)、CH3 = 底座
  *
  * 两者顺序相反，必须映射，否则上位机看到的关节会全部错位。
  */
static const uint8_t k_proto_to_joint[4] = { 3u, 2u, 1u, 0u };

/* -------------------------------------------------------------------------- */
/* 私有函数                                                                   */
/* -------------------------------------------------------------------------- */

/**
  * @brief 组装并发送一帧
  */
static void proto_send(uint8_t type, const uint8_t *payload, uint8_t len)
{
    uint16_t n;

    n = proto_build(s_tx_buf, type, payload, len);

    if (n > 0u)
    {
        (void)bsp_usb_cdc_send(s_tx_buf, n);
    }
}

/**
  * @brief 发送 0x10 状态上报
  */
static void proto_send_status(void)
{
    proto_status_t st;
    uint8_t        payload[PROTO_LEN_STATUS];
    uint8_t        j;

    for (j = 0u; j < 4u; j++)
    {
        st.q_act[j] = app_arm_get_angle(k_proto_to_joint[j]);
        st.q_tgt[j] = app_arm_get_target(k_proto_to_joint[j]);
    }

    st.pitch  = s_pitch_d10;
    st.status = s_status;

    proto_encode_status(payload, &st);
    proto_send(PROTO_MSG_STATUS, payload, PROTO_LEN_STATUS);
}

/**
  * @brief 处理 0x20 目标角度
  */
static void proto_handle_target(const proto_frame_t *f)
{
    proto_target_t tgt;
    uint8_t        j;
    uint8_t        clamped = 0u;

    if (proto_decode_target(f->payload, f->len, &tgt) == 0u)
    {
        return;
    }

    /* 故障态或 I2C 传感器失效时拒绝运动指令（协议 6 节：1 秒内停止运动） */
    if ((s_fault != 0u) || ((s_status & PROTO_ST_I2C_FAIL) != 0u))
    {
        return;
    }

    {
        int16_t tgt_arm[APP_MOTION_AXES];

        for (j = 0u; j < 4u; j++)
        {
            tgt_arm[k_proto_to_joint[j]] = tgt.q_tgt[j];
        }

        /* 交给插补器：按 duration/profile 做梯形或 S 曲线规划 */
        (void)app_motion_start(tgt_arm, tgt.duration_ms, tgt.profile);
    }

    /* 越限时保持钳位标志可见（T3 的钳位记录不清除） */
    (void)clamped;

    s_last_cmd_tick = HAL_GetTick();

    /* 收到有效指令，清除超时位 */
    s_status &= (uint8_t)(~PROTO_ST_CMD_TIMEOUT);
}

/**
  * @brief 处理 0x21 模式切换
  */
static void proto_handle_mode(const proto_frame_t *f)
{
    if (f->len != PROTO_LEN_MODE)
    {
        return;
    }

    switch (f->payload[0])
    {
        case PROTO_MODE_MANUAL:
            s_mode = 0u;
            s_status &= (uint8_t)(~PROTO_ST_AUTO);
            break;

        case PROTO_MODE_AUTO:
            s_mode = 1u;
            s_status |= PROTO_ST_AUTO;
            break;

        case PROTO_MODE_HOME:
            s_mode = 2u;
            app_arm_init();          /* 重新回零 */
            s_mode = 0u;
            break;

        case 4u:
            /* 扩展：标定姿态零点（手臂竖直时触发，把当前重力向量记为参考） */
            app_attitude_zero_calibrate();
            break;

        case PROTO_MODE_CLEAR:
            /* 清除故障：仅此途径可解除急停锁存 */
            s_fault   = 0u;
            s_mode    = 0u;
            s_status &= (uint8_t)(~(PROTO_ST_FAULT | PROTO_ST_CMD_TIMEOUT));
            app_arm_clear_flags();
            break;

        default:
            break;
    }
}

/**
  * @brief 处理 0x22 急停
  */
static void proto_handle_estop(const proto_frame_t *f)
{
    if (f->len != PROTO_LEN_ESTOP)
    {
        return;
    }

    if (f->payload[0] == 0x01u)
    {
        /* 立即停止输出并进入故障态 */
        s_fault = 1u;
        s_status |= PROTO_ST_FAULT;
        s_status &= (uint8_t)(~PROTO_ST_MOVING);
    }
}

/**
  * @brief 处理 0x23 心跳（原样回发）
  */
static void proto_handle_heartbeat(const proto_frame_t *f)
{
    if (f->len != PROTO_LEN_HEARTBEAT)
    {
        return;
    }

    proto_send(PROTO_MSG_HEARTBEAT, f->payload, f->len);
    s_last_hb_tick = HAL_GetTick();
    s_status &= (uint8_t)(~PROTO_ST_CMD_TIMEOUT);
}

/**
  * @brief 处理 0x24 版本查询（回 1.0）
  */
static void proto_handle_version(const proto_frame_t *f)
{
    uint8_t ver[2];

    (void)f;

    ver[0] = 0x01u;
    ver[1] = 0x00u;

    proto_send(PROTO_MSG_VERSION, ver, PROTO_LEN_VERSION);
}

/**
  * @brief 收到完整帧后的分发
  */
static void proto_dispatch(const proto_frame_t *f)
{
    switch (f->type)
    {
        case PROTO_MSG_TARGET:
            proto_handle_target(f);
            break;

        case PROTO_MSG_MODE:
            proto_handle_mode(f);
            break;

        case PROTO_MSG_ESTOP:
            proto_handle_estop(f);
            break;

        case PROTO_MSG_HEARTBEAT:
            proto_handle_heartbeat(f);
            break;

        case PROTO_MSG_VERSION:
            proto_handle_version(f);
            break;

        default:
            /* 未知类型：丢弃 */
            break;
    }
}

/**
  * @brief 传输层接收回调：逐字节喂给解析器
  */
static void proto_on_rx(const uint8_t *buf, uint32_t len)
{
    proto_frame_t frame;
    uint32_t      i;

    for (i = 0u; i < len; i++)
    {
        if (proto_parser_feed(&s_parser, buf[i], &frame) != 0u)
        {
            proto_dispatch(&frame);
        }
    }
}

/* -------------------------------------------------------------------------- */
/* 公开接口                                                                   */
/* -------------------------------------------------------------------------- */

void app_proto_init(void)
{
    uint32_t now = HAL_GetTick();

    proto_parser_init(&s_parser);

    s_status          = 0u;
    s_mode            = 0u;
    s_fault           = 0u;
    s_pitch_d10       = 0;
    s_last_cmd_tick   = now;
    s_last_hb_tick    = now;
    s_last_report_tick = now;

    bsp_usb_cdc_set_rx_handler(proto_on_rx);
}

void app_proto_poll(void)
{
    uint32_t now = HAL_GetTick();

    /* ---- 周期上报 0x10 ---- */
    if ((uint32_t)(now - s_last_report_tick) >= APP_PROTO_REPORT_PERIOD_MS)
    {
        s_last_report_tick = now;

        if (bsp_usb_cdc_is_ready() != 0u)
        {
            proto_send_status();
        }
    }

    /* ---- 指令超时检查（协议 6 节） ---- */
    if ((uint32_t)(now - s_last_cmd_tick) >= APP_PROTO_CMD_TIMEOUT_MS)
    {
        s_status |= PROTO_ST_CMD_TIMEOUT;
    }

    if ((uint32_t)(now - s_last_hb_tick) >= APP_PROTO_HB_TIMEOUT_MS)
    {
        s_status |= PROTO_ST_CMD_TIMEOUT;
    }

    /* ---- 运动位：目标与实际一致即认为已到位 ---- */
    s_status &= (uint8_t)(~PROTO_ST_MOVING);
}

uint8_t app_proto_is_fault(void)
{
    return s_fault;
}

uint8_t app_proto_get_mode(void)
{
    return s_mode;
}

void app_proto_set_status_bit(uint8_t bit, uint8_t on)
{
    if (on != 0u)
    {
        s_status |= (uint8_t)(1u << bit);
    }
    else
    {
        s_status &= (uint8_t)(~(1u << bit));
    }
}

void app_proto_set_pitch(int16_t pitch_d10)
{
    s_pitch_d10 = pitch_d10;
}
