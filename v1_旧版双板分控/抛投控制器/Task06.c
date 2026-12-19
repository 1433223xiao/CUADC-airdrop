
/* Task06 任务06文件        */
/*---------------------------------------------------------------------*/

#include	"Task06.h"
#include	"SYS_Data.h"
#include  "SYS_config.h"
#include	"Communication.h"
#include	"Base.h"
#include	"GPS.h"
#include	"SBUS.h"
/*///////////////任务6：/////////
功能: 抛投距离计算
运行时间间隔：  10ms
       频率 ：  100HZ   
时间轴偏移  ：  ms
*//////////////////////////////
void TASK_06(void)
{
	//开始执行数据计算
		float D_H=0;
		float Time_H=0;//
		long Tall_Time=0;//*ms
		D_H=(Altitude-Target_Alt)/10;//计算高度差*m
		//公式S=1/2GT2→T=sqr（2S/G),G=9.8→T=sqr（S/4.9)
		Time_H=SquareRootFloat(D_H/4.9);//下落时间*秒
		Time_H=Time_H*1000;//下落时间*ms
		
		Tall_Time=Time_H+GPS_Delayms+Open_Delayms;
    Fly_Rang=Tall_Time*GPS_Speed;
		Fly_Rang/=1000;//飞行距离*0.1m
		//计算落点GPS坐标
		GPS_BackWardPoint(&gps_Down, GPS_lon, GPS_Lat, Fly_Rang, GPS_HDG);

}
	