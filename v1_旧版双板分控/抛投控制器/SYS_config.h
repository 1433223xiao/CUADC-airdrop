/*---------------------------------------------------------------------*/
/* --- STC MCU Limited ------------------------------------------------*/
/* --- STC 1T Series MCU Demo Programme -------------------------------*/
/* --- 系统初始化头文件 ----------------------------------------*/
/* --- ---SYS_config.h---------------------*/
/*---------------------------------------------------------------------*/

#ifndef	__SYS_config_H
#define	__SYS_config_H

#include	"config.h"
#include	"SYS_config.h"
#include	"STC32G_GPIO.h"
#include	"STC32G_UART.h"
#include	"STC32G_NVIC.h"
#include	"STC32G_Delay.h"
#include	"STC32G_Switch.h"
#include	"STC32G_EEPROM.h"
#include	"STC32G_Timer.h"
#include	"STC32G_DMA.h"
#include	"STC32G_I2C.h"



sbit LED1=P2^4;
sbit LED2=P2^5;

sbit OUT_CH1=P3^4;
sbit OUT_CH2=P3^5;

sbit key=P3^2;


extern u8 xdata Dma_UART2_Buffer[64];	//收发共用缓存，同时使用多路串口时每个串口需分别定义缓存，以免相互干扰

extern void	GPIO_config(void);
extern void	UART_config(void);
extern void Timer_config(void);
extern void Exti_config(void);
extern void	DMA_config(void);
extern  void	I2C_config(void);
#endif
