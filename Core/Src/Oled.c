#include "stm32f1xx_hal.h"
#include "OLED_Font.h"

/* ============================================================
 * 引脚配置：OLED 七针 SPI（SSD1306）
 *   PB12 = CS   片选（低电平选中）
 *   PB13 = DC   数据/命令（0=命令，1=数据）
 *   PB14 = MOSI 数据线（主机→屏幕，SSD1306 无 MISO，不用读）
 *   PB15 = SCK  时钟线（SPI 模式0：空闲低，上升沿采样）
 *
 * 七针 OLED 的第 5 根信号线是 RES（复位，低电平有效）。
 * 当前配置假定 OLED 的 RES 接在 MCU 的系统复位 NRST 上，
 * 由板上的复位电路产生复位脉冲；实际连线需要核实，RES 不能悬空。
 * 如果接的是 NRST，软件不能翻转它，否则 MCU 会跟着一起复位。
 * 因此下面软件复位默认关闭。
 *
 * 若实际接线把 OLED 的 RES 改接到了某个空闲 GPIO（而不是 NRST），
 * 把 OLED_USE_SW_RESET 改为 1，并把 OLED_RES_PORT/PIN 改成实际引脚，
 * 即可启用软件复位（上电拉低 10ms 再拉高）。
 * ============================================================ */
#define OLED_USE_SW_RESET   0
#define OLED_RES_PORT       GPIOC
#define OLED_RES_PIN        GPIO_PIN_0
#define OLED_RES(x)         HAL_GPIO_WritePin(OLED_RES_PORT, OLED_RES_PIN, (GPIO_PinState)(x))

#define OLED_CS(x)     HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, (GPIO_PinState)(x))
#define OLED_DC(x)     HAL_GPIO_WritePin(GPIOB, GPIO_PIN_13, (GPIO_PinState)(x))
#define OLED_MOSI(x)   HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14, (GPIO_PinState)(x))
#define OLED_SCK(x)    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_15, (GPIO_PinState)(x))

/*引脚初始化*/
void OLED_SPI_Init(void)
{
	__HAL_RCC_GPIOB_CLK_ENABLE();

	GPIO_InitTypeDef GPIO_InitStructure = {0};
	GPIO_InitStructure.Mode = GPIO_MODE_OUTPUT_PP;      /* 推挽输出（软件SPI不用开漏） */
	GPIO_InitStructure.Speed = GPIO_SPEED_FREQ_HIGH;
	GPIO_InitStructure.Pin = GPIO_PIN_12 | GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15;
	HAL_GPIO_Init(GPIOB, &GPIO_InitStructure);

#if OLED_USE_SW_RESET
	/* 仅当 RES 改接普通 GPIO 时才初始化它；接 NRST 时绝不能在这里配成输出 */
	if (OLED_RES_PORT == GPIOC) __HAL_RCC_GPIOC_CLK_ENABLE();
	if (OLED_RES_PORT == GPIOB) __HAL_RCC_GPIOB_CLK_ENABLE();
	if (OLED_RES_PORT == GPIOA) __HAL_RCC_GPIOA_CLK_ENABLE();
	GPIO_InitStructure.Pin = OLED_RES_PIN;
	HAL_GPIO_Init(OLED_RES_PORT, &GPIO_InitStructure);
#endif

	OLED_CS(1);      /* 片选拉高：未选中 */
	OLED_SCK(0);     /* 时钟空闲为低（SPI 模式0） */
}

/**
  * @brief  SPI发送一个字节（模拟SPI，模式0：上升沿采样）
  * @param  Byte 要发送的一个字节
  * @retval 无
  */
void OLED_SPI_SendByte(uint8_t Byte)
{
	uint8_t i;
	for (i = 0; i < 8; i++)
	{
		OLED_MOSI(!!(Byte & (0x80 >> i)));	/* 先放数据（最高位先发） */
		OLED_SCK(0);						/* 时钟拉低 */
		OLED_SCK(1);						/* 上升沿：屏幕采样这一位 */
	}
	OLED_SCK(0);	/* 时钟回到空闲低电平 */
}

/**
  * @brief  OLED写命令
  * @param  Command 要写入的命令
  * @retval 无
  */
void OLED_WriteCommand(uint8_t Command)
{
	OLED_CS(0);			/* 片选：选中屏幕 */
	OLED_DC(0);			/* DC=0：这次发的是命令 */
	OLED_SPI_SendByte(Command);
	OLED_CS(1);			/* 片选：释放屏幕 */
}

/**
  * @brief  OLED写数据
  * @param  Data 要写入的数据
  * @retval 无
  */
void OLED_WriteData(uint8_t Data)
{
	OLED_CS(0);			/* 片选：选中屏幕 */
	OLED_DC(1);			/* DC=1：这次发的是数据 */
	OLED_SPI_SendByte(Data);
	OLED_CS(1);			/* 片选：释放屏幕 */
}

/**
  * @brief  OLED设置光标位置
  * @param  Y 以左上角为原点，向下方向的坐标，范围：0~7
  * @param  X 以左上角为原点，向右方向的坐标，范围：0~127
  * @retval 无
  */
void OLED_SetCursor(uint8_t Y, uint8_t X)
{
	OLED_WriteCommand(0xB0 | Y);					//设置Y位置
	OLED_WriteCommand(0x10 | ((X & 0xF0) >> 4));	//设置X位置高4位
	OLED_WriteCommand(0x00 | (X & 0x0F));			//设置X位置低4位
}

/**
  * @brief  OLED清屏
  * @param  无
  * @retval 无
  */
void OLED_Clear(void)
{
	uint8_t i, j;
	for (j = 0; j < 8; j++)
	{
		OLED_SetCursor(j, 0);
		for(i = 0; i < 128; i++)
		{
			OLED_WriteData(0x00);
		}
	}
}

/**
  * @brief  OLED显示一个字符
  * @param  Line 行位置，范围：1~4
  * @param  Column 列位置，范围：1~16
  * @param  Char 要显示的一个字符，范围：ASCII可见字符
  * @retval 无
  */
void OLED_ShowChar(uint8_t Line, uint8_t Column, char Char)
{
	uint8_t i;
	OLED_SetCursor((Line - 1) * 2, (Column - 1) * 8);		//设置光标位置在上半部分
	for (i = 0; i < 8; i++)
	{
		OLED_WriteData(OLED_F8x16[Char - ' '][i]);			//显示上半部分内容
	}
	OLED_SetCursor((Line - 1) * 2 + 1, (Column - 1) * 8);	//设置光标位置在下半部分
	for (i = 0; i < 8; i++)
	{
		OLED_WriteData(OLED_F8x16[Char - ' '][i + 8]);		//显示下半部分内容
	}
}

/**
  * @brief  OLED显示字符串
  * @param  Line 起始行位置，范围：1~4
  * @param  Column 起始列位置，范围：1~16
  * @param  String 要显示的字符串，范围：ASCII可见字符
  * @retval 无
  */
void OLED_ShowString(uint8_t Line, uint8_t Column, char *String)
{
	uint8_t i;
	for (i = 0; String[i] != '\0'; i++)
	{
		OLED_ShowChar(Line, Column + i, String[i]);
	}
}

/**
  * @brief  OLED次方函数
  * @retval 返回值等于X的Y次方
  */
uint32_t OLED_Pow(uint32_t X, uint32_t Y)
{
	uint32_t Result = 1;
	while (Y--)
	{
		Result *= X;
	}
	return Result;
}

/**
  * @brief  OLED显示数字（十进制，正数）
  * @param  Line 起始行位置，范围：1~4
  * @param  Column 起始列位置，范围：1~16
  * @param  Number 要显示的数字，范围：0~4294967295
  * @param  Length 要显示数字的长度，范围：1~10
  * @retval 无
  */
void OLED_ShowNum(uint8_t Line, uint8_t Column, uint32_t Number, uint8_t Length)
{
	uint8_t i;
	for (i = 0; i < Length; i++)
	{
		OLED_ShowChar(Line, Column + i, Number / OLED_Pow(10, Length - i - 1) % 10 + '0');
	}
}

/**
  * @brief  OLED显示数字（十进制，带符号数）
  * @param  Line 起始行位置，范围：1~4
  * @param  Column 起始列位置，范围：1~16
  * @param  Number 要显示的数字，范围：-2147483648~2147483647
  * @param  Length 要显示数字的长度，范围：1~10
  * @retval 无
  */
void OLED_ShowSignedNum(uint8_t Line, uint8_t Column, int32_t Number, uint8_t Length)
{
	uint8_t i;
	uint32_t Number1;
	if (Number >= 0)
	{
		OLED_ShowChar(Line, Column, '+');
		Number1 = Number;
	}
	else
	{
		OLED_ShowChar(Line, Column, '-');
		Number1 = -Number;
	}
	for (i = 0; i < Length; i++)
	{
		OLED_ShowChar(Line, Column + i + 1, Number1 / OLED_Pow(10, Length - i - 1) % 10 + '0');
	}
}

/**
  * @brief  OLED显示数字（十六进制，正数）
  * @param  Line 起始行位置，范围：1~4
  * @param  Column 起始列位置，范围：1~16
  * @param  Number 要显示的数字，范围：0~0xFFFFFFFF
  * @param  Length 要显示数字的长度，范围：1~8
  * @retval 无
  */
void OLED_ShowHexNum(uint8_t Line, uint8_t Column, uint32_t Number, uint8_t Length)
{
	uint8_t i, SingleNumber;
	for (i = 0; i < Length; i++)
	{
		SingleNumber = Number / OLED_Pow(16, Length - i - 1) % 16;
		if (SingleNumber < 10)
		{
			OLED_ShowChar(Line, Column + i, SingleNumber + '0');
		}
		else
		{
			OLED_ShowChar(Line, Column + i, SingleNumber - 10 + 'A');
		}
	}
}

/**
  * @brief  OLED显示数字（二进制，正数）
  * @param  Line 起始行位置，范围：1~4
  * @param  Column 起始列位置，范围：1~16
  * @param  Number 要显示的数字，范围：0~1111 1111 1111 1111
  * @param  Length 要显示数字的长度，范围：1~16
  * @retval 无
  */
void OLED_ShowBinNum(uint8_t Line, uint8_t Column, uint32_t Number, uint8_t Length)
{
	uint8_t i;
	for (i = 0; i < Length; i++)
	{
		OLED_ShowChar(Line, Column + i, Number / OLED_Pow(2, Length - i - 1) % 2 + '0');
	}
}

/**
  * @brief  OLED初始化
  * @param  无
  * @retval 无
  */
void OLED_Init(void)
{
	OLED_SPI_Init();			//端口初始化（软件SPI）
	HAL_Delay(100);			/* 等待供电稳定；须在 HAL_Init 和时钟配置后调用 */

#if OLED_USE_SW_RESET
	OLED_RES(0);				/* RES 拉低复位 */
	HAL_Delay(10);
	OLED_RES(1);				/* RES 拉高，退出复位 */
	HAL_Delay(100);
#endif
	/* RES 接 NRST 时由硬件复位电路自动复位，这里不操作 */

	OLED_WriteCommand(0xAE);	//关闭显示
	OLED_WriteCommand(0x2E);	//关闭可能残留的滚动状态
	OLED_WriteCommand(0x20);	//显式选择页寻址，与 OLED_SetCursor 一致
	OLED_WriteCommand(0x02);

	OLED_WriteCommand(0xD5);	//设置显示时钟分频比/振荡器频率
	OLED_WriteCommand(0x80);

	OLED_WriteCommand(0xA8);	//设置多路复用率
	OLED_WriteCommand(0x3F);

	OLED_WriteCommand(0xD3);	//设置显示偏移
	OLED_WriteCommand(0x00);

	OLED_WriteCommand(0x40);	//设置显示开始行

	OLED_WriteCommand(0xA1);	//设置左右方向，0xA1正常 0xA0左右反置

	OLED_WriteCommand(0xC8);	//设置上下方向，0xC8正常 0xC0上下反置

	OLED_WriteCommand(0xDA);	//设置COM引脚硬件配置
	OLED_WriteCommand(0x12);

	OLED_WriteCommand(0x81);	//设置对比度控制
	OLED_WriteCommand(0xCF);

	OLED_WriteCommand(0xD9);	//设置预充电周期
	OLED_WriteCommand(0xF1);

	OLED_WriteCommand(0xDB);	//设置VCOMH取消选择级别
	OLED_WriteCommand(0x30);

	OLED_WriteCommand(0xA4);	//设置整个显示打开/关闭

	OLED_WriteCommand(0xA6);	//设置正常/倒转显示

	OLED_WriteCommand(0x8D);	//设置充电泵
	OLED_WriteCommand(0x14);

	OLED_Clear();				//先清屏，避免开屏时显示随机显存
	OLED_WriteCommand(0xAF);	//开启显示
}
/*
 * Oled.c
 *
 *  Created on: Nov 23, 2026
 *      Author: lenovo
 */


