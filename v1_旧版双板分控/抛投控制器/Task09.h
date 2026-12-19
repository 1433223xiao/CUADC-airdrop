
/* Task09 任务09 头文件          */
/*---------------------------------------------------------------------*/

#ifndef	__Task09_H
#define	__Task09_H

#include "type_def.h"

//P3.2口按键复位所需变量
extern bit Key_Flag;
extern u16 Key_cnt;
extern void KeyResetScan(void);


extern void TASK_09(void);



#endif

