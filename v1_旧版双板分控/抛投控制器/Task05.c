
/* Task05 任务05文件        */
/*---------------------------------------------------------------------*/

#include	"Task05.h"
#include	"SYS_Data.h"
#include	"STC32G_UART.h"
#include  "SYS_config.h"
#include	"Communication.h"
/*///////////////任务5：/////////
功能: 主串口发送数据
运行时间间隔：  ms
       频率 ：  HZ   
时间轴偏移  ：  ms
*//////////////////////////////
void TASK_05(void)
{
  u8 i;	
	UATX(TX_count);
	TX_count+=1;
	if(TX_count>3)
	{
		TX_count=0;
	}
	
	  for(i=0;i<20;i++)
	  {
		   Dma_UART2_Buffer[i]=UART_TX[i];
	  }
		///*
	//if(DeviceState != DEVSTATE_CONFIGURED)//等待USB完成配置
//	{

     //printf("OutNumber=0x%X\r\n",OutNumber);  //使用 printf 函数打印接收数据长度
	  
     //USB_SendData(UART_TX,20);    //发送数据缓冲区，长度
 // }
		 //USB_SendData(RX4_Buffer,23);    //发送数据缓冲区，长度
		 DMA_UR2T_TRIG();	//触发UART2发送功能		
	   DmaTx2Flag = 0;
}