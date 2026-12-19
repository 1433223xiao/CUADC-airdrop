
/* Task_allocation 任务分配文件        */
/*---------------------------------------------------------------------*/

#include	"Task_allocation.h"
#include	"config.h"
#include	"SYS_config.h"
#include	"STC32G_GPIO.h"
#include	"STC32G_ADC.h"
#include	"STC32G_UART.h"
#include	"STC32G_NVIC.h"
#include	"STC32G_Delay.h"
#include	"STC32G_Switch.h"
#include	"STC32G_EEPROM.h"
#include	"STC32G_Timer.h"

#include  "math.h"
#include	"Communication.h"
#include	"SYS_Data.h"

//////////////////////////////
void Task_Allocation(void)
{
		//任务0：
		if(task_Mark[0]==1)
		{
			task_Mark[0]=0;		
      TASK_00();	//主串口：接收数据  1000HZ
		}
		//任务1：
		if(task_Mark[1]==1)
		{
			task_Mark[1]=0;	 
		     TASK_01();//
		}
		//任务2：
		if(task_Mark[2]==1)
		{			
			task_Mark[2]=0;	//
			TASK_02();//
		}
		//任务3：
		if(task_Mark[3]==1)
		{
			task_Mark[3]=0;	
			TASK_03();// 
		}
			//任务4：S
		if(task_Mark[4]==1)
		{
			task_Mark[4]=0;
			TASK_04();// 	
		}
		//任务5：
		if(task_Mark[5]==1)
		{
			task_Mark[5]=0;
			TASK_05();//		
		}
		//任务6：
		if(task_Mark[6]==1)
		{
			task_Mark[6]=0;
			TASK_06();//		
		}
		//任务7：
		if(task_Mark[7]==1)
		{
			task_Mark[7]=0;
			TASK_07();	//电
    }
		//任务8：
		if(task_Mark[8]==1)
		{
			task_Mark[8]=0;
			TASK_08();	//	
		}		
		//任务9：
		if(task_Mark[9]==1)
		{
			task_Mark[9]=0;
			TASK_09();//
	  }
}

