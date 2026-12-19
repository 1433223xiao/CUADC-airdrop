
/* Task02 任务02文件        */
/*---------------------------------------------------------------------*/

#include	"Task02.h"
#include	"SYS_Data.h"
#include	"Communication.h"
#include	"SYS_config.h"
#include	"GPS.h"
#include	"STC32G_UART.h"

/*///////////////任务2：/////////
功能:串口3 接受处理GPS数据    100HZ 
运行时间间隔：      10ms
       频率 ：     100HZ
时间轴偏移  ：       ms
*//////////////////////////////
void TASK_02(void)
{
if(COM3.RX_TimeOut > 0)		//超时计数,接收到数据
	{
    COM3.RX_TimeOut=0;
    UA3_RX_stopCount=0;
    UA3_RX_stop=0;				
	}
	else//未接收到数据
	{
		UA3_RX_stopCount+=1;
		if(UA3_RX_stopCount>2)
		{
			
		  UA3_RX_stopCount=3;
		  if(UA3_RX_stop==0)//判断是否刚结束
		  {		
        		
		    GPS_RX(COM3.RX_Cnt,RX3_Buffer);//GPS数据拆分				      				
		    COM3.RX_Cnt = 0;		
       
			 }	
      UA3_RX_stop=1;//单帧数据接收结束			
       //*/
		  /*
		   for(i=0;i<160;i++)
		   Dma_UART1_Buffer[i]=0;
		   for(i=0;i<COM3.RX_Cnt;i++)
		     Dma_UART1_Buffer[i] =RX3_Buffer[i];
		   Dma_UART1_Buffer[COM3.RX_Cnt]=0x0D;
		   Dma_UART1_Buffer[COM3.RX_Cnt+1]=0x0A;
						
		   COM3.RX_Cnt = 0;
		   DmaTx1Flag = 0;
		   DmaRx1Flag = 0;
		   DMA_UR1T_TRIG();	//重新触发UART1发送功能
		  //*/
						
		  }
		  					
	  }	   					
	
}