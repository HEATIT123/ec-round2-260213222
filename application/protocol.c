/**
  ******************************************************************************
  * @file    protocol.c
  * @brief   通讯协议 V1.0 实现：CRC8、帧构造、字节流解析
  ******************************************************************************
  */
#include "protocol.h"

/* -------------------------------------------------------------------------- */
/* 小端读写                                                                   */
/* -------------------------------------------------------------------------- */

static void put_u16_le(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
}

static uint16_t get_u16_le(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static void put_i16_le(uint8_t *p, int16_t v)
{
    put_u16_le(p, (uint16_t)v);
}

static int16_t get_i16_le(const uint8_t *p)
{
    return (int16_t)get_u16_le(p);
}

/* -------------------------------------------------------------------------- */
/* CRC8                                                                       */
/* -------------------------------------------------------------------------- */

/**
  * @brief CRC8 单字节推进（poly 0x07，不反射，不异或）
  */
static uint8_t crc8_step(uint8_t crc, uint8_t byte)
{
    uint8_t bit;

    crc ^= byte;

    for (bit = 0u; bit < 8u; bit++)
    {
        if ((crc & 0x80u) != 0u)
        {
            crc = (uint8_t)((crc << 1) ^ 0x07u);
        }
        else
        {
            crc = (uint8_t)(crc << 1);
        }
    }

    return crc;
}

uint8_t proto_crc8(const uint8_t *buf, uint16_t len)
{
    uint8_t  crc = 0x00u;
    uint16_t i;

    if (buf == 0)
    {
        return 0u;
    }

    for (i = 0u; i < len; i++)
    {
        crc = crc8_step(crc, buf[i]);
    }

    return crc;
}

/* -------------------------------------------------------------------------- */
/* 帧构造                                                                     */
/* -------------------------------------------------------------------------- */

uint16_t proto_build(uint8_t *out, uint8_t type, const uint8_t *payload, uint8_t len)
{
    uint16_t i;

    if (out == 0)
    {
        return 0u;
    }

    if (len > PROTO_MAX_PAYLOAD)
    {
        return 0u;
    }

    if ((len > 0u) && (payload == 0))
    {
        return 0u;
    }

    out[0] = PROTO_HEADER;
    out[1] = type;
    out[2] = len;

    for (i = 0u; i < (uint16_t)len; i++)
    {
        out[3u + i] = payload[i];
    }

    out[3u + len] = proto_crc8(out, (uint16_t)(3u + len));

    return (uint16_t)(4u + len);
}

/* -------------------------------------------------------------------------- */
/* 解析器                                                                     */
/* -------------------------------------------------------------------------- */

void proto_parser_init(proto_parser_t *p)
{
    if (p == 0)
    {
        return;
    }

    p->state = PROTO_PARSE_HEAD;
    p->type  = 0u;
    p->len   = 0u;
    p->index = 0u;
    p->crc   = 0u;
}

/**
  * @brief CRC 校验失败后的重启逻辑
  *
  * 当前字节有可能是下一帧的帧头，不能直接丢弃。
  */
static void parser_restart(proto_parser_t *p, uint8_t byte)
{
    proto_parser_init(p);

    if (byte == PROTO_HEADER)
    {
        p->crc   = crc8_step(0x00u, byte);
        p->state = PROTO_PARSE_TYPE;
    }
}

uint8_t proto_parser_feed(proto_parser_t *p, uint8_t byte, proto_frame_t *out)
{
    uint8_t i;

    if ((p == 0) || (out == 0))
    {
        return 0u;
    }

    switch (p->state)
    {
        case PROTO_PARSE_HEAD:
            if (byte == PROTO_HEADER)
            {
                p->crc   = crc8_step(0x00u, byte);
                p->state = PROTO_PARSE_TYPE;
            }
            break;

        case PROTO_PARSE_TYPE:
            p->type  = byte;
            p->crc   = crc8_step(p->crc, byte);
            p->state = PROTO_PARSE_LEN;
            break;

        case PROTO_PARSE_LEN:
            if (byte > PROTO_MAX_PAYLOAD)
            {
                /* 长度非法，丢弃本帧；该字节可能是新帧头 */
                parser_restart(p, byte);
                break;
            }

            p->len   = byte;
            p->index = 0u;
            p->crc   = crc8_step(p->crc, byte);

            if (p->len == 0u)
            {
                p->state = PROTO_PARSE_CRC;
            }
            else
            {
                p->state = PROTO_PARSE_PAYLOAD;
            }
            break;

        case PROTO_PARSE_PAYLOAD:
            p->payload[p->index] = byte;
            p->index++;
            p->crc = crc8_step(p->crc, byte);

            if (p->index >= p->len)
            {
                p->state = PROTO_PARSE_CRC;
            }
            break;

        case PROTO_PARSE_CRC:
            if (byte == p->crc)
            {
                out->type = p->type;
                out->len  = p->len;

                for (i = 0u; i < p->len; i++)
                {
                    out->payload[i] = p->payload[i];
                }

                proto_parser_init(p);
                return 1u;
            }

            /* CRC 错误：整帧丢弃，该字节可能是新帧头 */
            parser_restart(p, byte);
            break;

        default:
            proto_parser_init(p);
            break;
    }

    return 0u;
}

/* -------------------------------------------------------------------------- */
/* 载荷编解码                                                                 */
/* -------------------------------------------------------------------------- */

void proto_encode_status(uint8_t *payload, const proto_status_t *st)
{
    uint8_t i;

    if ((payload == 0) || (st == 0))
    {
        return;
    }

    for (i = 0u; i < 4u; i++)
    {
        put_i16_le(&payload[i * 2u], st->q_act[i]);
    }

    for (i = 0u; i < 4u; i++)
    {
        put_i16_le(&payload[8u + i * 2u], st->q_tgt[i]);
    }

    put_i16_le(&payload[16], st->pitch);

    payload[18] = st->status;
}

uint8_t proto_decode_target(const uint8_t *payload, uint8_t len, proto_target_t *tgt)
{
    uint8_t i;

    if ((payload == 0) || (tgt == 0))
    {
        return 0u;
    }

    if (len != PROTO_LEN_TARGET)
    {
        return 0u;
    }

    for (i = 0u; i < 4u; i++)
    {
        tgt->q_tgt[i] = get_i16_le(&payload[i * 2u]);
    }

    tgt->duration_ms = get_u16_le(&payload[8]);
    tgt->profile     = payload[10];

    return 1u;
}
