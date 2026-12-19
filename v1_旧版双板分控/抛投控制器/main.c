/*-----抛投控制器------------------------------------------------------------*/
/* --- 主控STC32G12K128 ------------------------------------------------*/
/* --- 主频：35MHZ-------------------------------*/
/* --- 时间：2025、9 ----------------------------------------*/

/*---------------------------------------------------------------------*/

#include	"config.h"
#include	"SYS_config.h"
#include	"STC32G_GPIO.h"
#include	"STC32G_UART.h"
#include	"STC32G_NVIC.h"
#include	"STC32G_Delay.h"
#include	"STC32G_Switch.h"
#include	"STC32G_EEPROM.h"
#include	"STC32G_Timer.h"
#include "STC32G_DMA.h"
#include	"Task_allocation.h"
#include  "math.h"
#include	"Communication.h"
#include	"Base.h"
#include	"SYS_Data.h"
#include  "GPS.h"
#include  "SBUS.h"
#include  "SPL06.h"
#include  "stc32_stc8_usb.h"
#include	"Data_processing.h"
/*************	功能说明	**************


说明:IIC接口连接气压计和空速计
串口1使用USB-CDC与上位机通讯
串口2：数传
串口3：SBUS
串口4：GPS

下载时, 选择时钟 35MHz (可以在配置文件"config.h"中修改).

******************************************/

/*************	本地常量声明	**************/

/*************	本地变量声明	**************/

/**********************自定义函数声明****************/

//设置任务周期时间，（m：任务号，t：任务周期时间1~1000ms,h:其实偏差时间：0~125）
void Set_task_cycle(u8 m,u16 t,u8 h);

void WaitCan1Send(u8 i);
//PWM脉冲翻转
void PWM_TT(u8 m);
/*************  外部函数和变量声明 *****************/

/**********************************************/

/*****数据初始化********/
/*****数据初始化********/
void Data_Init(void)
{
  SYSDataRead();//系统数据读取	
		/*****************************/
	 //设置初始化偏差错开任务运行周期
	//任务时间周期规划
	Set_task_cycle(0,10 ,  0);	  //任务0：主串口_上位机数据处理
	Set_task_cycle(1,5,   1);	  //任务1：串口2_数传数据处理 
	Set_task_cycle(2,5 ,  2);	  //任务2：串口3_GPS数据处理  
	Set_task_cycle(3,3 ,  0);	  //任务3：串口4_SUBS数据处理  
	Set_task_cycle(4,50,   4);    //任务4：气压高度读取 
	Set_task_cycle(5,50,  5);  	//任务5：主串口&串口2数据发送  
	Set_task_cycle(6,50,  6);	  //任务6： 抛投距离计算
	Set_task_cycle(7,50 , 7);	  //任务7： 抛投点坐标计算
	Set_task_cycle(8,200, 8);	  //任务8： 抛投点和目标点距离计算
	Set_task_cycle(9,100,  9);	  //任务9： 复位按钮

	IRC48MCR = 0x80;
  while (!(IRC48MCR & 0x01));
  USBCLK = 0x00;
  USBCON = 0x90;
  usb_init();                                     //USB CDC 接口配置
	//while (DeviceState != DEVSTATE_CONFIGURED);     //等待USB完成配置
  IE2 |= 0x80;    
	//使能USB中断
	
	
	
	GPS_Speed=0;
	GPS_HDG=0;
	Target_Alt=0;
	
	GPS_lon=1064522940;
	GPS_Lat=295823460;
}

/***********************************/
void main(void)
{
	P_SW2 |= 0x80;
	WTST = 0;		//设置程序指令延时参数，赋值为0可将CPU执行指令的速度设置为最快
	EAXSFR();		//扩展SFR(XFR)访问使能
	CKCON = 0; //提高访问XRAM速度

	GPIO_config();//IO口初始化
	UART_config();//串口初始化
  I2C_config();
	Timer_config();
	
	DMA_config();	
  DmaTx2Flag = 0;
  Data_Init();
	spl06_init();

	//气压计初始化
  delay_ms(50);
	SPLo6_CTRL();

	Air_Altitude_Rest();//重置起飞高度
	
	/* 启动测量 */
  SPLo6_CTRL();
  EA = 1;
	LED1=0;
  LED2=0; 
	//主循环
	while (1)
	{	
	  Task_Allocation();
		
	}
}

/************************************************
函数功能：USB-CDC串口接收数据的回调函数
函数描述：回调函数由USB中断在接收到串口数据时自动调用
          回调函数处理完成串口数据后需要返回1
函数返回：返回1：USB中断服务程序自动完成后续的收尾工作
          返回0：USB会暂停接收串口数据，直到用户自行调用
                 usb_OUT_done()函数后USB才会重新恢复接收数据
注意事项：当函数返回1时用户无需调用usb_OUT_done()
          只有返回0时才需要调用usb_OUT_done()进行手动收尾
          强烈建议usb_OUT_callback返回1
************************************************/
BOOL usb_OUT_callback()
{
    //USB_SendData(UsbOutBuffer,OutNumber);           //发送数据缓冲区，长度（接收数据原样返回, 用于测试）
    
    return 1;
}

void Timer0_ISR_Handler (void) interrupt TMR0_VECTOR		//进中断时已经清除标志
{
	switch( OUT_NO )
	{
		case 0:
       PWM_TT(0);
		   OUT_CH1=1;
		   OUT_NO=1;
			 break;
		case 1:
       OUT_CH1=0;			
	     PWM_TT(1);
		   OUT_NO=2;
		   OUT_CH2=1;
			 break;
		case 2: 
			 OUT_CH2=0;
		   TR0=0;
			 OUT_NO=0;
			 break;	
		
	}
}
/*******定时器1，1000HZ基准定时器******************/
void Timer1_ISR_Handler (void) interrupt TMR1_VECTOR		//进中断时已经清除标志
{
	u8 i;
		//50HZPWM计时
	if(PWM_OUT_count>19)//20ms计时
	{
		PWM_OUT_count=0;
		TH0=((65536-2000)>> 8) & 0xff;
	  TL0=(65536-2000) & 0xff;
    TR0=1;//打开定时器0
	  OUT_NO=0;
	}
	PWM_OUT_count+=1;
	//任务计时器
  for(i=0;i<10;i++)
	{
		if(task_TimerCount[i]<1)
		{
			 task_Mark[i]=1;
       task_TimerCount[i]=task_TNumber[i];			
		}
		task_TimerCount[i]-=1;
	}			
}
//设置任务周期时间，（m：任务号，t：任务周期时间1~1000ms,h:其实偏差时间：0~125）
void Set_task_cycle(u8 m,u16 t,u8 h)
{
	task_TNumber[m]=t;//任务0计时数，*1ms
	task_TimerCount[m]=h;
	task_Mark[m]=0;
}
//PWM脉冲翻转
void PWM_TT(u8 m)
{
	TR0=0;
	TH0=((65536-PWM_OUT[m])>> 8) & 0xff;
	TL0=(65536-PWM_OUT[m]) & 0xff;
	TR0=1;	
}