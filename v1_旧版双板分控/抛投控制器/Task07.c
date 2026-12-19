
/* Task07 任务07文件        */
/*---------------------------------------------------------------------*/

#include	"Task07.h"
#include	"SYS_Data.h"
#include  "SYS_config.h"
#include	"GPS.h"
/*///////////////任务7：/////////
功能:计算2
运行时间间隔：     10ms
       频率 ：     100HZ
时间轴偏移  ：    0ms
*//////////////////////////////
void TASK_07(void)
{
   	//开始执行数据计算

	//计算目标点到飞机的距离及航向角
		GPS_PointCalculate(&GPSC_TargetPoint,Target_lon,Target_lat,gps_Down.Lon,gps_Down.Lat);
	
}
