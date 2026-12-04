/*
 * Vision.c
 *
 * 视觉接收模块：USART3 轮询接收视觉端发来的识别结果。
 * 新协议：TAG=<0|1>;COLOR=<R|Y|B>;ALIGN=<0|1>
 *   TAG 表示左右（0=左，1=右）；颜色 R=红=远、Y=黄=中、B=蓝=近。
 * 兼容旧 AA55 二进制帧和 'V' 帧（左右由 circle 反推）。
 *  Created on: Nov 26, 2026
 *  Modified  : Dec 02, 2026  TAG表示左右，颜色改红远黄中蓝近
 *      Author: lenovo
 */
#include "Vision.h"
#include "stm32f1xx_hal.h"
#include <string.h>

/* main.c 中由 CubeMX 定义的串口句柄与圈位变量 */
extern UART_HandleTypeDef huart3;
extern int Vplace;

/* ---------------- 接收状态机 ---------------- */
typedef enum {
    VIS_ST_IDLE = 0,    /* 等报文起始：文本首字符 / 0xAA / 'V' */
    VIS_ST_ASCII,       /* 收文本报文一行 */
    VIS_ST_HEAD2,       /* 二进制帧：等 0x55 */
    VIS_ST_CMD,         /* 等 CMD */
    VIS_ST_LEN,         /* 等 LEN */
    VIS_ST_PAYLOAD,     /* 收 LEN 个数据字节 */
    VIS_ST_SUM,         /* 等校验和 */
    VIS_ST_OLD_TAG,     /* 兼容旧帧：'V' 后的 tag */
    VIS_ST_OLD_COLOR,   /* 兼容旧帧：color */
    VIS_ST_OLD_CIRCLE   /* 兼容旧帧：circle */
} VisionState_t;

static VisionState_t s_state = VIS_ST_IDLE;
static uint8_t  s_cmd = 0;
static uint8_t  s_len = 0;
static uint8_t  s_index = 0;
static uint8_t  s_payload[VIS_BUF_SIZE];
static uint8_t  s_sum = 0;
static uint8_t  s_old_tag = 0;
static uint8_t  s_old_color = 0;

/* 文本报文行缓冲 */
static char     s_line[VIS_REPORT_MAX_LEN + 1U];
static uint8_t  s_lineLen = 0U;

static Vision_Result_t s_result;
static volatile uint8_t s_new = 0U;

/* ---------------- 小工具 ---------------- */
static char Vision_Upper(char c)
{
    if (c >= 'a' && c <= 'z') return (char)(c - ('a' - 'A'));
    return c;
}

static uint8_t Vision_IsDigit(char c)
{
    return (uint8_t)((c >= '0' && c <= '9') ? 1U : 0U);
}

static void Vision_SkipSpace(const char **pp)
{
    while (**pp == ' ' || **pp == '\t') (*pp)++;
}

/* 颜色字符 -> 内部编号；只接受 R/Y/B，'?' 表示非法 */
static uint8_t Vision_ParseColorChar(char c)
{
    switch (Vision_Upper(c)) {
    case 'R': return VIS_COLOR_RED;     /* 红 -> 远 */
    case 'Y': return VIS_COLOR_YELLOW;  /* 黄 -> 中 */
    case 'B': return VIS_COLOR_BLUE;    /* 蓝 -> 近 */
    default:  return 0xFFU;
    }
}

/* 圈位推导：TAG 定左右(0左/1右)，COLOR 定远近(红远/黄中/蓝近)。
 * 左：B=1(近) Y=2(中) R=3(远)；右：B=4(近) Y=5(中) R=6(远)。
 * 如实际赛道圈位定义不同，只需修改本函数。 */
static uint8_t Vision_CircleFromReport(int8_t tag, uint8_t color, uint8_t align)
{
    uint8_t base;
    uint8_t slot;

    if (tag != VIS_TAG_LEFT && tag != VIS_TAG_RIGHT) return 0U;  /* TAG 未确认 */
    if (align != VIS_ALIGN_OK) return 0U;                        /* 未确认不写 Vplace */
    if (color == VIS_COLOR_NONE) return 0U;

    /* 红远、黄中、蓝近 -> 偏移 2/1/0 */
    switch (color) {
    case VIS_COLOR_RED:            slot = 2U; break;  /* 红 -> 远 */
    case VIS_COLOR_YELLOW:         slot = 1U; break;  /* 黄 -> 中 */
    case VIS_COLOR_BLUE:           slot = 0U; break;  /* 蓝 -> 近 */
    default:                       return 0U;
    }

    base = (tag == VIS_TAG_LEFT) ? VIS_CIRCLE_LEFT_NEAR
                                 : VIS_CIRCLE_RIGHT_NEAR;
    return (uint8_t)(base + slot);
}

/* 一帧有效数据到达：更新结果并写入 Vplace 供 main.c/road.c 使用 */
static void Vision_Accept(int8_t tag, uint8_t color, uint8_t align, uint8_t circle)
{
    s_result.tag = tag;
    s_result.color = color;
    s_result.align = align;
    s_result.circle = circle;
    if (circle >= VIS_CIRCLE_LEFT_NEAR && circle <= VIS_CIRCLE_RIGHT_FAR) {
        Vplace = (int)circle;
    }
    s_result.found = 1U;
    s_result.lastTick = HAL_GetTick();
    s_new = 1U;
}

/* 解析一行文本报文。返回 1=有效，0=无效。字段顺序不敏感。
 * 格式：TAG=<0|1|-1>;COLOR=<R|Y|B>;ALIGN=<0|1>（ALIGN 可省略，省略按已确认） */
static uint8_t Vision_ParseReport(const char *line)
{
    const char *p = line;
    uint8_t tagSeen = 0U, colorSeen = 0U;
    uint8_t color = VIS_COLOR_NONE;
    uint8_t align = VIS_ALIGN_OK;              /* 缺省：未写 ALIGN 视为已确认 */
    int8_t tag = VIS_TAG_NONE;

    while (*p != '\0') {
        uint8_t matched = 0U;

        Vision_SkipSpace(&p);
        if (*p == ';' || *p == '\0') {
            if (*p == ';') p++;
            continue;
        }

        /* TAG=<0|1|-1>：0=左，1=右，-1=未确认 */
        if (strncmp(p, "TAG", 3) == 0) {
            int value = 0;
            uint8_t negative = 0U;

            p += 3;
            Vision_SkipSpace(&p);
            if (*p++ != '=') return 0U;
            Vision_SkipSpace(&p);
            if (*p == '-') {
                negative = 1U;
                p++;
            }
            if (!Vision_IsDigit(*p)) return 0U;
            while (Vision_IsDigit(*p)) {
                value = value * 10 + (*p - '0');
                if (value > 127) return 0U;
                p++;
            }
            if (negative) {
                if (value != 1) return 0U;            /* 只接受 "-1" */
                value = -1;
            }
            if (value < -1 || value > 1) return 0U;   /* 只接受 -1/0/1 */
            tag = (int8_t)value;
            tagSeen = 1U;
            matched = 1U;
        }
        /* COLOR=<R|Y|B> */
        else if (strncmp(p, "COLOR", 5) == 0) {
            uint8_t parsed;

            p += 5;
            Vision_SkipSpace(&p);
            if (*p++ != '=') return 0U;
            Vision_SkipSpace(&p);
            parsed = Vision_ParseColorChar(*p++);
            if (parsed == 0xFFU) return 0U;
            color = parsed;
            colorSeen = 1U;
            matched = 1U;
        }
        /* ALIGN=<0|1>，可选 */
        else if (strncmp(p, "ALIGN", 5) == 0) {
            p += 5;
            Vision_SkipSpace(&p);
            if (*p++ != '=') return 0U;
            Vision_SkipSpace(&p);
            if (*p == '0' || *p == '1') {
                align = (uint8_t)(*p - '0');
                p++;
            } else {
                return 0U;
            }
            matched = 1U;
        }

        if (matched == 0U) return 0U;

        Vision_SkipSpace(&p);
        if (*p == ';') {
            p++;
        } else if (*p != '\0') {
            return 0U;
        }
    }

    if (!(tagSeen && colorSeen)) return 0U;

    Vision_Accept(tag, color, align,
                  Vision_CircleFromReport(tag, color, align));
    return 1U;
}

/* 文本报文收满一行（或缓冲满）后调用 */
static void Vision_FinishLine(void)
{
    s_line[s_lineLen] = '\0';
    if (s_lineLen > 0U) {
        (void)Vision_ParseReport(s_line);
    }
    s_lineLen = 0U;
    s_line[0] = '\0';
}

/* 兼容旧帧：'V' tag color circle；左右由 circle 反推，旧 tag 忽略 */
static void Vision_AcceptLegacy(uint8_t tag, uint8_t color, uint8_t circle)
{
    uint8_t align = VIS_ALIGN_NONE;
    int8_t newTag = VIS_TAG_NONE;

    (void)tag;                       /* 旧帧的 tag 是 AprilTag 编号，新协议不用 */

    if (circle >= VIS_CIRCLE_LEFT_NEAR && circle <= VIS_CIRCLE_LEFT_FAR) {
        newTag = VIS_TAG_LEFT;
    } else if (circle >= VIS_CIRCLE_RIGHT_NEAR && circle <= VIS_CIRCLE_RIGHT_FAR) {
        newTag = VIS_TAG_RIGHT;
    }
    if (color <= VIS_COLOR_BLUE && circle >= VIS_CIRCLE_LEFT_NEAR &&
        circle <= VIS_CIRCLE_RIGHT_FAR) {
        align = VIS_ALIGN_OK;
    }
    Vision_Accept(newTag, color, align, circle);
}

void Vision_Init(void)
{
    s_state = VIS_ST_IDLE;
    s_cmd = 0U;
    s_len = 0U;
    s_index = 0U;
    s_sum = 0U;
    s_old_tag = 0U;
    s_old_color = 0U;
    s_lineLen = 0U;
    s_line[0] = '\0';

    s_result.tag = VIS_TAG_NONE;
    s_result.color = VIS_COLOR_NONE;
    s_result.align = VIS_ALIGN_NONE;
    s_result.circle = 0U;
    s_result.found = 0U;
    s_result.lastTick = 0U;
    s_new = 0U;
}

/* 单字节喂入：文本行 / AA55 校验帧 / 'V' 旧帧 */
void Vision_ReceiveByte(uint8_t byte)
{
    switch (s_state)
    {
    case VIS_ST_IDLE:
        if (byte == VIS_HEAD1) {
            s_state = VIS_ST_HEAD2;
        } else if (byte == 'V') {
            s_state = VIS_ST_OLD_TAG;                 /* 旧版 4 字节帧兜底 */
        } else if (byte >= 0x20U && byte <= 0x7EU) {   /* 可打印字符 -> 文本报文 */
            s_line[0] = (char)byte;
            s_lineLen = 1U;
            s_state = VIS_ST_ASCII;
        }
        break;

    case VIS_ST_ASCII:
        if (byte == '\n' || byte == '\r') {
            Vision_FinishLine();
            s_state = VIS_ST_IDLE;
        } else if (byte >= 0x20U && byte <= 0x7EU) {
            if (s_lineLen < VIS_REPORT_MAX_LEN) {
                s_line[s_lineLen++] = (char)byte;
            } else {
                Vision_FinishLine();                  /* 超长行丢弃，重新同步 */
                s_state = VIS_ST_IDLE;
            }
        } else {
            /* 出现非可打印字节，按无效报文丢弃 */
            s_lineLen = 0U;
            s_line[0] = '\0';
            s_state = VIS_ST_IDLE;
        }
        break;

    case VIS_ST_HEAD2:
        if (byte == VIS_HEAD2) {
            s_state = VIS_ST_CMD;
        } else {
            s_state = (byte == VIS_HEAD1) ? VIS_ST_HEAD2 : VIS_ST_IDLE;
        }
        break;

    case VIS_ST_CMD:
        s_cmd = byte;
        s_sum = byte;
        s_state = VIS_ST_LEN;
        break;

    case VIS_ST_LEN:
        s_len = byte;
        s_sum += byte;
        s_index = 0U;
        if (s_len == 0U || s_len > VIS_BUF_SIZE) {
            s_state = VIS_ST_IDLE;                    /* 长度非法，重新同步 */
        } else {
            s_state = VIS_ST_PAYLOAD;
        }
        break;

    case VIS_ST_PAYLOAD:
        s_payload[s_index++] = byte;
        s_sum += byte;
        if (s_index >= s_len) {
            s_state = VIS_ST_SUM;
        }
        break;

    case VIS_ST_SUM:
        if (byte == s_sum && s_cmd == VIS_CMD_RESULT && s_len >= 3U) {
            int8_t tag = VIS_TAG_NONE;                /* 左右由 circle 反推 */
            uint8_t align = VIS_ALIGN_NONE;
            uint8_t circle = s_payload[2];

            if (circle >= VIS_CIRCLE_LEFT_NEAR && circle <= VIS_CIRCLE_LEFT_FAR) {
                tag = VIS_TAG_LEFT;
            } else if (circle >= VIS_CIRCLE_RIGHT_NEAR &&
                       circle <= VIS_CIRCLE_RIGHT_FAR) {
                tag = VIS_TAG_RIGHT;
            }
            if (s_payload[1] <= VIS_COLOR_BLUE && circle >= VIS_CIRCLE_LEFT_NEAR &&
                circle <= VIS_CIRCLE_RIGHT_FAR) {
                align = VIS_ALIGN_OK;
            }
            Vision_Accept(tag, s_payload[1], align, circle);
        }
        s_state = VIS_ST_IDLE;                        /* 无论校验如何都重新同步 */
        break;

    /* -------- 兼容旧帧 'V' tag color circle -------- */
    case VIS_ST_OLD_TAG:
        s_old_tag = byte;
        s_state = VIS_ST_OLD_COLOR;
        break;

    case VIS_ST_OLD_COLOR:
        s_old_color = byte;
        s_state = VIS_ST_OLD_CIRCLE;
        break;

    case VIS_ST_OLD_CIRCLE:
        Vision_AcceptLegacy(s_old_tag, s_old_color, byte);
        s_state = VIS_ST_IDLE;
        break;

    default:
        s_state = VIS_ST_IDLE;
        break;
    }
}

/* 主循环调用：直接读 USART3 寄存器，非阻塞，不占用中断 */
void Vision_Poll(void)
{
    while (huart3.Instance->SR & USART_SR_RXNE) {
        uint8_t ch = (uint8_t)(huart3.Instance->DR & 0xFFU);
        Vision_ReceiveByte(ch);
    }
}

uint8_t Vision_IsNew(void)
{
    uint8_t ret = s_new;
    s_new = 0U;
    return ret;
}

const Vision_Result_t* Vision_GetResult(void)
{
    return &s_result;
}

uint8_t Vision_IsAligned(void)
{
    return (uint8_t)((s_result.found != 0U &&
                      s_result.align == VIS_ALIGN_OK) ? 1U : 0U);
}

uint8_t Vision_IsTimeout(uint32_t timeoutMs)
{
    if (s_result.found == 0U) return 1U;
    return (uint8_t)((HAL_GetTick() - s_result.lastTick) > timeoutMs);
}

/* 主动向手机请求一帧：AA 55 cmd sum */
void Vision_SendRequest(uint8_t cmd)
{
    uint8_t frame[4];
    frame[0] = VIS_HEAD1;
    frame[1] = VIS_HEAD2;
    frame[2] = cmd;
    frame[3] = (uint8_t)(VIS_HEAD1 + VIS_HEAD2 + cmd);
    HAL_UART_Transmit(&huart3, frame, 4U, 20U);
}
