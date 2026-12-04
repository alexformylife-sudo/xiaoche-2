#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Termux 手机端：模拟视觉识别结果，通过 USB-TTL 发给 STM32 的 USART3(PB11)

新文本报文协议（与 Core/Inc/Vision.h、Core/Src/Vision.c 一致）：
    TAG=<0|1|-1>;COLOR=<R|Y|B>;ALIGN=<0|1>\n

    TAG   : 0=左侧，1=右侧，-1=未确认（不再表示 AprilTag 编号）
    COLOR : R=红=远，Y=黄=中，B=蓝=近（不再表示目标颜色，G/N 已废弃）
    ALIGN : 0=未确认，1=已确认；可省略，省略按已确认处理

    注意：旧协议里的 SIDE 字段已删除，发了反而会导致整帧被判为非法。

圈位 Vplace（1~6）推导：
    左：B(近)=1  Y(中)=2  R(远)=3
    右：B(近)=4  Y(中)=5  R(远)=6
    TAG=-1、ALIGN=0 或 COLOR 非法时 circle=0，不会写 Vplace。

兼容性：Vision.c 仍能接收旧帧 AA 55 01 03 tag color circle sum 和 'V' tag color circle，
        但本脚本只发新文本协议。

用法：
    pkg install python
    pip install pyserial
    # OTG + USB-TTL：TX -> PB11, RX -> PB10, GND 共地
    python termux_vision_send.py /dev/ttyUSB0 115200
    # 只循环发某一种报文（编号见下方 REPORTS 顺序）：
    python termux_vision_send.py /dev/ttyUSB0 115200 7
"""

import sys
import time

import serial

# (报文, 预期写入的 Vplace, 说明)
REPORTS = [
    ("TAG=-1;COLOR=R;ALIGN=0", 0, "初始：左右与远近均未确认"),
    ("TAG=0;COLOR=R;ALIGN=0", 0, "仅确认左右，ALIGN=0 不写 Vplace"),
    ("TAG=-1;COLOR=B;ALIGN=0", 0, "仅确认远近，TAG=-1 不写 Vplace"),
    ("TAG=0;COLOR=B;ALIGN=1", 1, "左近 -> Vplace=1"),
    ("TAG=0;COLOR=Y;ALIGN=1", 2, "左中 -> Vplace=2"),
    ("TAG=0;COLOR=R;ALIGN=1", 3, "左远 -> Vplace=3"),
    ("TAG=1;COLOR=B;ALIGN=1", 4, "右近 -> Vplace=4"),
    ("TAG=1;COLOR=Y;ALIGN=1", 5, "右中 -> Vplace=5"),
    ("TAG=1;COLOR=R;ALIGN=1", 6, "右远 -> Vplace=6"),
]


def main() -> None:
    port = sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyUSB0"
    baud = int(sys.argv[2]) if len(sys.argv) > 2 else 115200
    only = int(sys.argv[3]) if len(sys.argv) > 3 else 0

    if only < 0 or only > len(REPORTS):
        raise SystemExit(f"报文编号只能是 0~{len(REPORTS)}（0=循环全部报文）")

    with serial.Serial(port, baudrate=baud, timeout=1) as ser:
        print(f"已打开 {port} @ {baud}, 按 Ctrl+C 退出")
        index = only - 1 if only else 0

        while True:
            text, circle, desc = REPORTS[index]
            frame = text.encode("ascii") + b"\n"
            ser.write(frame)
            print(f"发送: {text}  预期 Vplace={circle}  ({desc})")
            if not only:
                index = (index + 1) % len(REPORTS)
            time.sleep(1.0)


if __name__ == "__main__":
    main()
