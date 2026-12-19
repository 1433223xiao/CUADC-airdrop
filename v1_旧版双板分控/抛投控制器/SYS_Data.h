
/* SYS_Data            */
/*---------------------------------------------------------------------*/

#ifndef	__SYS_Data_H
#define	__SYS_Data_H

#include  "type_def.h"
#include	"STC32G_Delay.h"
#include	"STC32G_EEPROM.h"
#include "stc32_stc8_usb.h"


//USB
extern char *USER_DEVICEDESC;
extern char *USER_PRODUCTDESC;
extern char *USER_STCISPCMD;
//串口接收断帧相关
extern u8    xdata UART_TX[64];
extern u8    TX_count;
extern bit   UA2_RX_stop;
extern u8    UA2_RX_stopCount;//帧结束计数
extern bit   UART2_SEND;
extern u8    UART2_SEND_n;


extern bit   UA3_RX_stop;
extern u8    UA3_RX_stopCount;//帧结束计数
extern bit   UART3_SEND;
extern u8    UART3_SEND_n;

extern bit   UA4_RX_stop;
extern u8    UA4_RX_stopCount;//帧结束计数
extern bit   UART4_SEND;
extern u8    UART4_SEND_n;


//任务切换相关变量
extern int   task_TimerCount[10];
extern int   task_TNumber[10];
extern u8    task_Mark[10];


//输出脉冲相关
extern int8  OUT_CH[2];//横滚、俯仰、油门、方向主要输出量
extern int   PWM_OUT[2];
extern u8    PWM_OUT_count;
extern u8    OUT_NO;
//气压计相关
extern long  Altitude;//飞机高度*0.1m
extern long  Altitude_BAR;//气压高度*0.01m

extern int Air_Speed;//空速*0.1m/s
extern long  Altitude_BAR_t0;//前次气压高度_升降速率用
extern int   SPEED_Z;//升降速率m/s
extern float Air_Pressure;//气压*Pa;
extern float Air_Density;//空气密度kg/m3
//串口接收断帧相关
extern u8    UAT1_mode;//主串口模式0:SNOTC格式,1~:自定义格式
extern bit   UA1_RX_stop;
extern u8    UA1_RX_stopCount;//帧结束计数
extern bit   SYS_data_test;//数据测试模式
extern bit   GPS_Pr;


//落点计算相关
//
extern u32 Target_lat;//目标维度
extern u32 Target_lon;//目标经度
extern u32 DownPoint_lat;//落点维度
extern u32 DownPoint_lon;//落点经度
extern int  Target_Alt;//目标高度*0.1米
extern int  Target_D_Alt;//与目标的相对高度*0.1米
extern long  Target_max_Fire_Dis;//目标最大投掷启动范围0.1米
extern long  Target_min_Dis;//目标最小距离0.1米
extern long  Target_min_Dis_t0;//目标最小距离0.1米
extern bit  Target_Fire_EN;//目标开火使能
extern bit  Target_R_OPen;//
extern bit  Target_OPen;//
extern int  GPS_Delayms;//GPS定位延时*1ms
extern int  Open_Delayms;//舱门打开延时*1ms
extern long Fly_Rang;//*0.1m


extern int Key1,Key2;

void  SYSDataRead(void);//系统数据读取
void  SYSDataSave(void);//系统数据保存


#endif
