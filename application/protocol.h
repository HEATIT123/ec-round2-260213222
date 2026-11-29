/**
  ******************************************************************************
  * @file    protocol.h
  * @brief   通讯协议 V1.0 —— 帧格式、CRC8、解析器（与传输层无关）
  *
  * 依据：《电控组二轮考核任务书》附件一《通讯协议 V1.0》
  *
  * 帧结构：
  *   +------+------+------+------------------+-------+
  *   | 0xA5 | type |  N   |   payload[N]     | CRC8  |
  *   +------+------+------+------------------+-------+
  *   偏移 0    1      2        3 ~ 3+N-1        3+N
  *
  * 规则：
  *   - 多字节字段小端序
  *   - 角度单位 0.1 度，有符号 16 位
  *   - CRC8：poly 0x07、init 0x00、不反射、输出不异或
  *   - CRC 覆盖范围：第 0 字节 ~ 第 (3+N-1) 字节
  *
  * 设计要点：
  *   本文件不包含任何 USB / 串口代码。
  *   CDC 与未来的 Custom HID 共用同一套解析与构造逻辑（任务书 4.2 要求）。
  ******************************************************************************
  */
#ifndef PROTOCOL_H
#define PROTOCOL_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* -------------------------------------------------------------------------- */
/* 常量                                                                       */
/* -------------------------------------------------------------------------- */

#define PROTO_HEADER        0xA5u   /**< 帧头固定值 */
#define PROTO_MAX_PAYLOAD   32u     /**< 载荷上限，超过视为长度错误 */

/* 消息类型 */
#define PROTO_MSG_STATUS    0x10u   /**< 状态上报   设备 -> 上位机  19B */
#define PROTO_MSG_TARGET    0x20u   /**< 目标角度   上位机 -> 设备  11B */
#define PROTO_MSG_MODE      0x21u   /**< 模式切换   上位机 -> 设备   1B */
#define PROTO_MSG_ESTOP     0x22u   /**< 急停       上位机 -> 设备   1B */
#define PROTO_MSG_HEARTBEAT 0x23u   /**< 心跳       双向             1B */
#define PROTO_MSG_VERSION   0x24u   /**< 版本查询   双向             2B */

/* 载荷长度 */
#define PROTO_LEN_STATUS    19u
#define PROTO_LEN_TARGET    11u
#define PROTO_LEN_MODE      1u
#define PROTO_LEN_ESTOP     1u
#define PROTO_LEN_HEARTBEAT 1u
#define PROTO_LEN_VERSION   2u

/* 状态位定义（0x10 的 status 字段） */
#define PROTO_ST_AUTO         (1u << 0)  /**< 0=手动 1=自动 */
#define PROTO_ST_HOMING       (1u << 1)  /**< 正在回零 */
#define PROTO_ST_FAULT        (1u << 2)  /**< 故障态 */
#define PROTO_ST_MOVING       (1u << 3)  /**< 正在运动 */
#define PROTO_ST_I2C_FAIL     (1u << 4)  /**< I2C 传感器失效 */
#define PROTO_ST_CMD_TIMEOUT  (1u << 5)  /**< 指令超时 */

/* 运动曲线类型（0x20 的 profile 字段） */
#define PROTO_PROFILE_STEP   0u   /**< 阶跃 */
#define PROTO_PROFILE_TRAP   1u   /**< 梯形 */
#define PROTO_PROFILE_SCURVE 2u   /**< S 曲线 */

/* 模式（0x21 载荷） */
#define PROTO_MODE_MANUAL    0u
#define PROTO_MODE_AUTO      1u
#define PROTO_MODE_HOME      2u
#define PROTO_MODE_CLEAR     3u   /**< 清除故障 */

/* 解析器状态 */
#define PROTO_PARSE_HEAD     0u
#define PROTO_PARSE_TYPE     1u
#define PROTO_PARSE_LEN      2u
#define PROTO_PARSE_PAYLOAD  3u
#define PROTO_PARSE_CRC      4u

/* -------------------------------------------------------------------------- */
/* 数据结构                                                                   */
/* -------------------------------------------------------------------------- */

/**
  * @brief 一帧完整数据（解析结果 / 待发送内容）
  */
typedef struct
{
    uint8_t type;
    uint8_t len;
    uint8_t payload[PROTO_MAX_PAYLOAD];
} proto_frame_t;

/**
  * @brief 字节流解析器（状态机）
  *
  * 逐字节喂入，自动按帧头同步、按长度切包、校验 CRC。
  */
typedef struct
{
    uint8_t  state;                    /**< 当前状态 */
    uint8_t  type;                     /**< 已收到的消息类型 */
    uint8_t  len;                      /**< 已收到的载荷长度 */
    uint8_t  index;                    /**< 载荷接收进度 */
    uint8_t  crc;                      /**< 逐字节累积的 CRC */
    uint8_t  payload[PROTO_MAX_PAYLOAD];
} proto_parser_t;

/**
  * @brief 0x10 状态上报载荷
  */
typedef struct
{
    int16_t q_act[4];   /**< 四关节实际角度（0.1 度） */
    int16_t q_tgt[4];   /**< 四关节目标角度（0.1 度） */
    int16_t pitch;      /**< 末端俯仰角（0.1 度），无传感器填 0 */
    uint8_t status;     /**< 状态位 */
} proto_status_t;

/**
  * @brief 0x20 目标角度载荷
  */
typedef struct
{
    int16_t  q_tgt[4];    /**< 四关节目标角度（0.1 度） */
    uint16_t duration_ms; /**< 预计运动时间，0 = 按最大速度 */
    uint8_t  profile;     /**< 0 阶跃 / 1 梯形 / 2 S 曲线 */
} proto_target_t;

/* -------------------------------------------------------------------------- */
/* 公开接口                                                                   */
/* -------------------------------------------------------------------------- */

/**
  * @brief CRC8 计算（poly 0x07，init 0x00，不反射，不异或）
  */
uint8_t proto_crc8(const uint8_t *buf, uint16_t len);

/**
  * @brief 构造一帧
  * @param out      输出缓冲区，至少 (5 + len) 字节
  * @param type     消息类型
  * @param payload  载荷指针，可为 0（当 len 为 0）
  * @param len      载荷长度，超过 PROTO_MAX_PAYLOAD 返回 0
  * @return 帧总字节数；参数非法返回 0
  */
uint16_t proto_build(uint8_t *out, uint8_t type, const uint8_t *payload, uint8_t len);

/**
  * @brief 复位解析器
  */
void proto_parser_init(proto_parser_t *p);

/**
  * @brief 喂入一个字节
  * @param p    解析器
  * @param byte 收到的字节
  * @param out  收到完整帧时写入解析结果
  * @return 1 表示本次输入凑成了一条 CRC 正确的完整帧；0 表示还不完整或已丢弃
  */
uint8_t proto_parser_feed(proto_parser_t *p, uint8_t byte, proto_frame_t *out);

/**
  * @brief 编码 0x10 状态载荷（19 字节，小端）
  */
void proto_encode_status(uint8_t *payload, const proto_status_t *st);

/**
  * @brief 解码 0x20 目标载荷（11 字节，小端）
  * @return 1 成功，0 长度不符
  */
uint8_t proto_decode_target(const uint8_t *payload, uint8_t len, proto_target_t *tgt);

#ifdef __cplusplus
}
#endif

#endif /* PROTOCOL_H */
