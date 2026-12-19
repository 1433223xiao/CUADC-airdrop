
/* Task08 任务08文件        */
/*---------------------------------------------------------------------*/

#include	"Task08.h"
#include	"SYS_Data.h"
#include	"Task_allocation.h"
#include	"SYS_config.h"
#include	"GPS.h"
#include	"Data_processing.h"

/*///////////////任务8：/////////
功能: 抛投点和目标点距离计算
运行时间间隔：    10ms
       频率 ：    100HZ  
时间轴偏移  ：     ms
*//////////////////////////////
void TASK_08(void)
{
	///*
		//开始执行抛投判断
	if(Key1==1)
	{
		if(GPSC_TargetPoint.Dis<Target_max_Fire_Dis)
		{
			if(GPSC_TargetPoint.Dis>Target_min_Dis_t0)
			{
				Target_Fire_EN=1;
			}		
			else
			{
				Target_min_Dis_t0=GPSC_TargetPoint.Dis;
			}
		}
		else
		{
			Target_Fire_EN=0;
			Target_min_Dis_t0=500;
		}
		
	}
	//不执行抛投判断
	else
	{
		Target_Fire_EN=0;
		Target_min_Dis_t0=500;
	}
	if(Key2==1)//强制开舱门
	{
		Target_Fire_EN=1;
	}
	//*/
	/*//
	if(GPSC_TargetPoint.Dis<500)
			{
				if(GPSC_TargetPoint.Dis>Target_min_Dis_t0)
				{
				   Target_Fire_EN=1;	
				}
				else
				{
				   Target_min_Dis_t0=GPSC_TargetPoint.Dis;
				}
				
			}
	 else
	 {
		 Target_Fire_EN=0;
		 Target_min_Dis_t0=500;
	 }
	//////*/
	if(Target_Fire_EN)
	{
		OUT_CH[0]=-80;
	}
	else
	{
		OUT_CH[0]=100;
	}
	PWM_OUT[0]=PWM_actress(OUT_CH[0],0);//1
	PWM_OUT[1]=PWM_actress(OUT_CH[1],0);//2
}
