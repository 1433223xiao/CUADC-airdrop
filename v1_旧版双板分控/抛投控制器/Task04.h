
/* Task04 任务04 头文件          */
/*---------------------------------------------------------------------*/

#ifndef	__Task04_H
#define	__Task04_H

#include "type_def.h"

extern bit   UA4_RX_stop;
extern u8    UA4_RX_stopCount;//帧结束计数
extern bit   SBUS_pr;
extern u8    SBUS_pr_data[26];




extern void TASK_04(void);



#endif

