
/* Task03任务03文件        */
/*---------------------------------------------------------------------*/

#include	"Task03.h"
#include	"SYS_Data.h"
#include	"Base.h"
#include	"SYS_config.h"
#include	"Communication.h"
#include	"STC32G_UART.h"
#include	"SBUS.h"

/*///////////////任务3：/////////
功能:SBUS数据接受处理
运行时间间隔：   10ms
       频率 ：   100HZ
时间轴偏移  ：  ms
*//////////////////////////////
void TASK_03(void)
{
if(COM4.RX_TimeOut > 0)		//超时计数,接收到数据
	{
    COM4.RX_TimeOut=0;
    UA4_RX_stopCount=0;
    UA4_RX_stop=0;	  		
	}
  else//未接收到数据
	{
		UA4_RX_stopCount+=1;
		if(UA4_RX_stopCount>1)
		{
		  UA4_RX_stopCount=2;
			if(UA4_RX_stop==0)//判断是否刚结束
			 {	
         					 
				 SBUS_Parser(RX4_Buffer);
				 USB_SendData(RX4_Buffer,COM4.RX_Cnt);    //发送数据缓冲区，长度
				 COM4.RX_Cnt = 0;
			 }
		   UA4_RX_stop=1;//单帧数据接收结束					
		 }					
	 }	
}