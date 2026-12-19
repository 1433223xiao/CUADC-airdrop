
/*SYS_Data.c       */

/*--本文件集合所有系统参数声明
参数读取保存的函数

--------*/

#include	"SYS_Data.h"
#include	"Base.h"
#include	"SYS_config.h"
#include	"GPS.h"
//USB
char *USER_DEVICEDESC = NULL;
char *USER_PRODUCTDESC = NULL;
char *USER_STCISPCMD = "@STCISP#";                      //设置自动复位到ISP区的用户接口命令
//串口接收断帧相关
u8    xdata UART_TX[64]={0};
u8    TX_count=0;

bit   UA2_RX_stop=0;
u8    UA2_RX_stopCount=0;//帧结束计数
bit   UART2_SEND=0;
u8    UART2_SEND_n=0;

bit   UA3_RX_stop=0;
u8    UA3_RX_stopCount=0;//帧结束计数
bit   UART3_SEND=0;
u8    UART3_SEND_n=0;

bit   UA4_RX_stop=0;
u8    UA4_RX_stopCount=0;//帧结束计数
bit   UART4_SEND=0;
u8    UART4_SEND_n=0;


//任务切换相关变量
int   task_TimerCount[10]={0};
int   task_TNumber[10]={0};
u8    task_Mark[10]={0};


//输出脉冲相关
int8  OUT_CH[2];//横滚、俯仰、油门、方向主要输出量
int   PWM_OUT[2];
u8    PWM_OUT_count;
u8    OUT_NO;
//气压计相关
long  Altitude;//飞机高度*0.1m
int   Air_Speed=0;//空速*0.1m/s
long  Altitude_BAR;//气压高度*0.01m
long  Altitude_BAR_t0;//前次气压高度_升降速率用
int   SPEED_Z;//升降速率m/s
float Air_Pressure;//气压*Pa;
float Air_Density;//空气密度kg/m3
//串口接收断帧相关
u8    UAT1_mode;//主串口模式0:SNOTC格式,1~:自定义格式
bit   UA1_RX_stop;
u8    UA1_RX_stopCount;//帧结束计数

//落点计算相关
//
u32 Target_lat=295800000;//目标维度
u32 Target_lon=1064500000;//目标经度
u32 DownPoint_lat=295800022;//落点维度
u32 DownPoint_lon=1064500033;//落点经度


int  Target_Alt=0;//目标高度*0.1米
int  Target_D_Alt=0;//与目标的相对高度*0.1米
long  Target_max_Fire_Dis=150;//目标最大投掷启动范围0.1米
long  Target_min_Dis=0;//目标最小距离0.1米
long  Target_min_Dis_t0;//目标最小距离0.1米
bit  Target_Fire_EN=0;//目标开火使能
bit  Target_R_OPen;//
bit  Target_OPen;//
int  GPS_Delayms=0;//GPS定位延时*1ms
int  Open_Delayms=0;//舱门打开延时*1ms
long Fly_Rang=0;//*0.1m
int Key1=0;////启动开关
int Key2=0;////强制开舱

GPSC GPSC_TargetPoint;
GPSE gps_Down;
//系统数据读取
void SYSDataRead(void)
{
	u8 EEP_Read_Data[10]={0};	
	EEPROM_read_n(0,&EEP_Read_Data[0],10);//读取EEPROm中的数据
		
	GPS_Delayms=EEP_Read_Data[1]<<8 | EEP_Read_Data[2];	
	Open_Delayms=EEP_Read_Data[3]<<8 | EEP_Read_Data[4];	
		
}

//系统数据保存
void SYSDataSave(void)
{
  u8 i;
	//int intdata;
	//float floatdata;
	u8 EEP_Write_Data[100]={0};
	EEP_Write_Data[0]=0x55;

	EEP_Write_Data[1]=(GPS_Delayms>>8) & 0xFF;	
	EEP_Write_Data[2]=GPS_Delayms & 0xFF;
	EEP_Write_Data[3]=(Open_Delayms>>8) & 0xFF;	
	EEP_Write_Data[4]=Open_Delayms & 0xFF;
	
	
		EEPROM_SectorErase(0);//清空第一扇区
	  delay_ms(1);
		for(i=0;i<6;i++)
		{
		LED1=~LED1;
			delay_ms(50);
		}
		LED1=0;	
		EEP_Write_Data[99]=sum_check(99,EEP_Write_Data);
  	EEPROM_write_n(0,&EEP_Write_Data[0],100);//写入至EEPROM中
	  delay_ms(5);	
}