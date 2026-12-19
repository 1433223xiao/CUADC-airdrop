
/* Task01 任务01文件        */
/*---------------------------------------------------------------------*/

#include	"Task01.h"
#include	"Base.h"
#include	"SYS_Data.h"
#include  "SYS_config.h"
#include	"STC32G_UART.h"
#include	"Communication.h"


/*///////////////任务1：/////////
功能:
运行时间间隔：     ms
       频率 ：       HZ·
时间轴偏移  ：     ms
*//////////////////////////////
void TASK_01(void)
{	
   if(COM2.RX_TimeOut > 0)		//超时计数,接收到数据
	 {
     COM2.RX_TimeOut=0;
     UA2_RX_stopCount=0;
     UA2_RX_stop=0;				
	 }
	else//未接收到数据
	{
		UA2_RX_stopCount+=1;
		if(UA2_RX_stopCount>4)
		{
		  UA2_RX_stopCount=5;
		  if(UA2_RX_stop==0)//判断是否刚结束
		  {
         				LED2=~LED2;	
          UART_RX_Pra(RX2_Buffer);				
		      COM2.RX_Cnt = 0;		
        
			 }	
       UA2_RX_stop=1;//单帧数据接收结束					
		 }
		 			
	}	
}
