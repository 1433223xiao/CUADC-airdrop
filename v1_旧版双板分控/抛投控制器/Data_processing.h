
/* Communication  通讯相关          */
/*---------------------------------------------------------------------*/

#ifndef	__Data_processing_H
#define	__Data_processing_H

#include	"config.h"
#include "STC32G_DMA.h"
#include "STC32G_UART.h"
#include  "SYS_config.h"



extern int8 IN_to_AutoIN(int8 Rang,int8 Data);

extern void Set_D_IN(void);
//PWM脉冲输出转换
extern int PWM_actress(int m,u8 styp);
	
#endif

