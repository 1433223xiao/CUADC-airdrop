
/* Communication  通讯相关          */
/*---------------------------------------------------------------------*/

#ifndef	__Communication_H
#define	__Communication_H

#include	"config.h"
#include "STC32G_DMA.h"
#include "STC32G_UART.h"
#include  "SYS_config.h"


extern void UATX(u8 m);
extern void UART_RX_Pra(u8 *buf);
extern void U3TX(u8 m);
#endif

