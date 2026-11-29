/**
  * @file    test_protocol.c
  * @brief   协议层离线单元测试（在 PC 上编译运行，不依赖硬件）
  *
  * 校验内容：
  *   1. CRC8 与《任务书》附件一的 5 条官方示例帧一致
  *   2. proto_build() 能逐字节复现官方示例帧
  *   3. 逐字节喂入的解析器能正确还原各消息
  *   4. CRC 错误的帧被丢弃
  *   5. 帧前插入垃圾字节后仍能同步
  *   6. 长度字段非法（>32）时丢弃
  */
#include <stdio.h>
#include <string.h>

#include "../application/protocol.h"

static int g_pass = 0;
static int g_fail = 0;

static void check(int cond, const char *what)
{
    if (cond)
    {
        g_pass++;
    }
    else
    {
        g_fail++;
        printf("    [FAIL] %s\n", what);
    }
}

static int hex_eq(const uint8_t *buf, int len, const char *hex)
{
    unsigned int v;
    int n = 0;
    const char *p = hex;

    while (*p != '\0')
    {
        if (*p == ' ')
        {
            p++;
            continue;
        }
        if (sscanf(p, "%2x", &v) != 1)
        {
            return 0;
        }
        if (n >= len || buf[n] != (uint8_t)v)
        {
            return 0;
        }
        n++;
        p += 2;
    }

    return (n == len);
}

static void dump(const char *tag, const uint8_t *buf, int len)
{
    int i;
    printf("    %s:", tag);
    for (i = 0; i < len; i++)
    {
        printf(" %02X", buf[i]);
    }
    printf("\n");
}

int main(void)
{
    printf("=== 协议层单元测试 ===\n\n");

    /* ------------------------------------------------------------------ */
    printf("[1] CRC8 对照官方示例帧\n");
    /* ------------------------------------------------------------------ */
    {
        struct
        {
            const char *name;
            const char *hex;   /* 含 CRC 的完整帧 */
        } cases[] =
        {
            { "0x10 状态上报", "A5 10 13 84 03 78 05 B0 04 2C 01 84 03 78 05 B0 04 2C 01 7B 00 01 A8" },
            { "0x20 目标角度", "A5 20 0B 84 03 78 05 B0 04 2C 01 F4 01 02 AB" },
            { "0x21 模式切换", "A5 21 01 02 82" },
            { "0x22 急停",     "A5 22 01 01 36" },
            { "0x24 版本查询", "A5 24 02 01 00 4B" }
        };
        int n = (int)(sizeof(cases) / sizeof(cases[0]));
        int i;

        for (i = 0; i < n; i++)
        {
            uint8_t raw[64];
            int len = 0;
            unsigned int v;
            const char *p = cases[i].hex;

            while (*p != '\0')
            {
                if (*p == ' ')
                {
                    p++;
                    continue;
                }
                if (sscanf(p, "%2x", &v) != 1)
                {
                    break;
                }
                raw[len++] = (uint8_t)v;
                p += 2;
            }

            {
                uint8_t expect = raw[len - 1];
                uint8_t got    = proto_crc8(raw, (uint16_t)(len - 1));
                char    msg[128];

                snprintf(msg, sizeof(msg), "%s CRC 期望 %02X 实得 %02X",
                         cases[i].name, expect, got);
                check(expect == got, msg);
            }
        }
    }

    /* ------------------------------------------------------------------ */
    printf("\n[2] proto_build 复现官方帧\n");
    /* ------------------------------------------------------------------ */
    {
        uint8_t  frame[64];
        uint16_t n;
        uint8_t  payload[19];

        /* 0x10：底座 90.0 / 肩 140.0 / 肘 120.0 / 夹爪 30.0，目标同值，pitch 12.3，status 0x01 */
        proto_status_t st;
        st.q_act[0] = 900;  st.q_act[1] = 1400; st.q_act[2] = 1200; st.q_act[3] = 300;
        st.q_tgt[0] = 900;  st.q_tgt[1] = 1400; st.q_tgt[2] = 1200; st.q_tgt[3] = 300;
        st.pitch    = 123;
        st.status   = 0x01u;

        proto_encode_status(payload, &st);
        n = proto_build(frame, PROTO_MSG_STATUS, payload, PROTO_LEN_STATUS);

        check(n == 23, "0x10 帧长应为 23");
        check(hex_eq(frame, n, "A5 10 13 84 03 78 05 B0 04 2C 01 84 03 78 05 B0 04 2C 01 7B 00 01 A8"),
              "0x10 帧内容与官方示例一致");
        if (!hex_eq(frame, n, "A5 10 13 84 03 78 05 B0 04 2C 01 84 03 78 05 B0 04 2C 01 7B 00 01 A8"))
        {
            dump("实得", frame, n);
        }

        /* 0x20 */
        {
            uint8_t pl[11];
            uint16_t m;

            pl[0] = 0x84; pl[1] = 0x03;   /* 900  */
            pl[2] = 0x78; pl[3] = 0x05;   /* 1400 */
            pl[4] = 0xB0; pl[5] = 0x04;   /* 1200 */
            pl[6] = 0x2C; pl[7] = 0x01;   /* 300  */
            pl[8] = 0xF4; pl[9] = 0x01;   /* 500ms */
            pl[10] = 0x02;                /* S 曲线 */

            m = proto_build(frame, PROTO_MSG_TARGET, pl, PROTO_LEN_TARGET);
            check(m == 15, "0x20 帧长应为 15");
            check(hex_eq(frame, m, "A5 20 0B 84 03 78 05 B0 04 2C 01 F4 01 02 AB"),
                  "0x20 帧内容与官方示例一致");
            if (!hex_eq(frame, m, "A5 20 0B 84 03 78 05 B0 04 2C 01 F4 01 02 AB"))
            {
                dump("实得", frame, m);
            }
        }

        /* 0x21 / 0x22 / 0x24 */
        {
            uint8_t v;

            v = 0x02u;
            n = proto_build(frame, PROTO_MSG_MODE, &v, 1);
            check(hex_eq(frame, n, "A5 21 01 02 82"), "0x21 帧与官方示例一致");

            v = 0x01u;
            n = proto_build(frame, PROTO_MSG_ESTOP, &v, 1);
            check(hex_eq(frame, n, "A5 22 01 01 36"), "0x22 帧与官方示例一致");

            {
                uint8_t ver[2] = { 0x01u, 0x00u };
                n = proto_build(frame, PROTO_MSG_VERSION, ver, 2);
                check(hex_eq(frame, n, "A5 24 02 01 00 4B"), "0x24 帧与官方示例一致");
            }
        }
    }

    /* ------------------------------------------------------------------ */
    printf("\n[3] 逐字节解析\n");
    /* ------------------------------------------------------------------ */
    {
        const uint8_t frame[] =
        {
            0xA5, 0x20, 0x0B,
            0x84, 0x03, 0x78, 0x05, 0xB0, 0x04, 0x2C, 0x01,
            0xF4, 0x01, 0x02,
            0xAB
        };
        proto_parser_t p;
        proto_frame_t  f;
        int got = 0;
        int i;

        proto_parser_init(&p);

        for (i = 0; i < (int)sizeof(frame); i++)
        {
            if (proto_parser_feed(&p, frame[i], &f) != 0u)
            {
                got = 1;
            }
        }

        check(got == 1, "完整帧应被解析出");
        check(f.type == PROTO_MSG_TARGET, "类型应为 0x20");
        check(f.len == PROTO_LEN_TARGET, "长度应为 11");

        {
            proto_target_t t;
            check(proto_decode_target(f.payload, f.len, &t) == 1u, "0x20 载荷解码成功");
            check(t.q_tgt[0] == 900 && t.q_tgt[1] == 1400 &&
                  t.q_tgt[2] == 1200 && t.q_tgt[3] == 300, "四关节角度正确");
            check(t.duration_ms == 500, "时长为 500ms");
            check(t.profile == 2, "曲线为 S 曲线");
        }
    }

    /* ------------------------------------------------------------------ */
    printf("\n[4] CRC 错误应丢弃\n");
    /* ------------------------------------------------------------------ */
    {
        uint8_t bad[] =
        {
            0xA5, 0x20, 0x0B,
            0x84, 0x03, 0x78, 0x05, 0xB0, 0x04, 0x2C, 0x01,
            0xF4, 0x01, 0x02,
            0x00   /* 错误 CRC */
        };
        proto_parser_t p;
        proto_frame_t  f;
        int got = 0;
        int i;

        proto_parser_init(&p);
        for (i = 0; i < (int)sizeof(bad); i++)
        {
            if (proto_parser_feed(&p, bad[i], &f) != 0u)
            {
                got = 1;
            }
        }

        check(got == 0, "CRC 错误的帧不应被接受");
    }

    /* ------------------------------------------------------------------ */
    printf("\n[5] 帧前垃圾字节后仍能同步\n");
    /* ------------------------------------------------------------------ */
    {
        const uint8_t stream[] =
        {
            0x00, 0xFF, 0x12,          /* 垃圾 */
            0xA5, 0x21, 0x01, 0x02, 0x82
        };
        proto_parser_t p;
        proto_frame_t  f;
        int got = 0;
        int i;

        proto_parser_init(&p);
        for (i = 0; i < (int)sizeof(stream); i++)
        {
            if (proto_parser_feed(&p, stream[i], &f) != 0u)
            {
                got = 1;
            }
        }

        check(got == 1, "跳过垃圾字节后应解析出 0x21 帧");
        check(f.type == PROTO_MSG_MODE && f.payload[0] == 0x02, "0x21 内容正确");
    }

    /* ------------------------------------------------------------------ */
    printf("\n[6] 长度字段非法时丢弃\n");
    /* ------------------------------------------------------------------ */
    {
        const uint8_t stream[] =
        {
            0xA5, 0x10, 0x40,          /* N = 64 > 32，非法 */
            0x01, 0x02, 0x03,
            0xA5, 0x21, 0x01, 0x02, 0x82
        };
        proto_parser_t p;
        proto_frame_t  f;
        int got = 0;
        int i;

        proto_parser_init(&p);
        for (i = 0; i < (int)sizeof(stream); i++)
        {
            if (proto_parser_feed(&p, stream[i], &f) != 0u)
            {
                got = 1;
            }
        }

        check(got == 1, "非法长度帧被丢弃，随后合法帧被接受");
        check(f.type == PROTO_MSG_MODE, "恢复后的消息类型为 0x21");
    }

    /* ------------------------------------------------------------------ */
    printf("\n=== 结果：通过 %d 项，失败 %d 项 ===\n", g_pass, g_fail);
    /* ------------------------------------------------------------------ */

    return (g_fail == 0) ? 0 : 1;
}
