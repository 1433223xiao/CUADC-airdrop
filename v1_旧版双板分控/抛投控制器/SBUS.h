
/* SBUS协议解析头文件            */
/*---------------------------------------------------------------------*/

#ifndef	__SBUS_H
#define	__SBUS_H

#include "type_def.h"


extern int8 xdata RC_IN_CH[16];



void SBUS_Parser(u8 *Sbuf);
int8 RC_3Switch_read(int m);//三档开关数值转换
#endif

