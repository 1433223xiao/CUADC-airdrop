
/* Task04 任务04文件        */
/*---------------------------------------------------------------------*/

#include	"Task04.h"
#include	"STC32G_UART.h"
#include	"SYS_config.h"
#include	"SYS_Data.h"
#include  "SPL06.h"


/*///////////////任务4：/////////
功能:
运行时间间隔：  ms
       频率 ：  HZ
时间轴偏移  ：  ms
*//////////////////////////////
void TASK_04(void)
{
	Altitude_BAR=Spl06_get_Altitude()-AL_T0;//获取高度0.01m	
	Altitude=Altitude_BAR/10;//飞机高度*0.1m
  SPLo6_CTRL();	//气压计启动测量	
}
