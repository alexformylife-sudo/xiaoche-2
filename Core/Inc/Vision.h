/*
 * Vision.h
 *
 * 视觉接收模块：USART3(PB10=TX, PB11=RX, 115200) 接收视觉识别结果
 *
 * 新文本报文协议（视觉端 -> STM32）：
 *   TAG=<0|1>;COLOR=<R|Y|B>;ALIGN=<0|1>
 *
 *   TAG   : 0=左侧，1=右侧（用 TAG 表示左右，不再使用 SIDE 字段）
 *   COLOR : R=红=远，Y=黄=中，B=蓝=近（只有这三种颜色）
 *   ALIGN : 0=未确认，1=已确认；可选，缺省按已确认处理
 *
 * 圈位 Vplace（1~6）：
 *   左：B(近)=1  Y(中)=2  R(远)=3
 *   右：B(近)=4  Y(中)=5  R(远)=6
 *
 * 兼容保留旧帧：AA 55 01 03 tag color circle sum 或 'V' tag color circle
 *   （旧帧的左右由 circle 反推：1~3=左，4~6=右）
 *
 *  Created on: Nov 26, 2026
 *  Modified  : Dec 02, 2026  TAG表示左右，颜色改红远黄中蓝近
 *      Author: lenovo
 */

#ifndef INC_VISION_H_
#define INC_VISION_H_

#include "stm32f1xx_hal.h"
#include <stdint.h>

#define VIS_REPORT_MAX_LEN   64U

/* TAG 取值：0=左，1=右；-1=未确认 */
#define VIS_TAG_NONE         (-1)
#define VIS_TAG_LEFT         0
#define VIS_TAG_RIGHT        1

/* COLOR 取值：只有红/黄/蓝三种；NONE 为未确认 */
#define VIS_COLOR_NONE       0U
#define VIS_COLOR_RED        1U     /* R 红 -> 远 */
#define VIS_COLOR_YELLOW     2U     /* Y 黄 -> 中 */
#define VIS_COLOR_BLUE       3U     /* B 蓝 -> 近 */

/* ALIGN 取值 */
#define VIS_ALIGN_NONE       0U
#define VIS_ALIGN_OK         1U

/* 旧协议帧（兼容保留） */
#define VIS_HEAD1            0xAAU
#define VIS_HEAD2            0x55U
#define VIS_CMD_RESULT       0x01U
#define VIS_BUF_SIZE         8U

/* 圈位编号（与 XIAOCHE 完整版一致） */
#define VIS_CIRCLE_LEFT_NEAR  1U
#define VIS_CIRCLE_LEFT_MID   2U
#define VIS_CIRCLE_LEFT_FAR   3U
#define VIS_CIRCLE_RIGHT_NEAR 4U
#define VIS_CIRCLE_RIGHT_MID  5U
#define VIS_CIRCLE_RIGHT_FAR  6U

/**
 * 最新视觉结果。
 * tag=0 左 / 1 右 / -1 未确认；color=R/Y/B。
 * circle 是推导出的圈位（1~6，0=未确定），与旧工程 Vplace 对应。
 */
typedef struct {
    int8_t   tag;       /* VIS_TAG_LEFT(0)=左, VIS_TAG_RIGHT(1)=右, -1=未确认 */
    uint8_t  color;     /* VIS_COLOR_RED/YELLOW/BLUE */
    uint8_t  align;     /* VIS_ALIGN_NONE / VIS_ALIGN_OK */
    uint8_t  circle;    /* 圈位 1~6，0=未确定 */
    uint8_t  found;     /* 1=收到过有效报文 */
    uint32_t lastTick;  /* 最后一帧时间戳(HAL_GetTick) */
} Vision_Result_t;

void            Vision_Init(void);                    /* 初始化状态机和结果 */
void            Vision_Poll(void);                    /* 主循环轮询调用（非阻塞） */
void            Vision_ReceiveByte(uint8_t byte);     /* 喂入一字节（Poll内部/中断均可调用） */
uint8_t         Vision_IsNew(void);                   /* 返回并清除“新帧”标志 */
const Vision_Result_t* Vision_GetResult(void);        /* 读取最新识别结果 */
uint8_t         Vision_IsAligned(void);               /* 已确认返回 1 */
uint8_t         Vision_IsTimeout(uint32_t timeoutMs); /* 超过 timeoutMs 未收到帧返回 1 */
void            Vision_SendRequest(uint8_t cmd);      /* 通过 USART3 向视觉端请求一帧 */

#endif /* INC_VISION_H_ */
