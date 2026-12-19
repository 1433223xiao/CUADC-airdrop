
/* Base            */
/*---------------------------------------------------------------------*/

#ifndef	__Base_H
#define	__Base_H

#include "type_def.h"

u8 sum_check(u8 m,u8 *Udata);//和校验
u8 SUM_CRC8(u8 len,u8* Udata);
bit get_byte_n(u8 byte,u8 n);//获得字节第nbit=1或0
u8 SET_byte_n_H(u8 Byte,u8 n);//置位字节第nbit=1
u8 SET_byte_n_L(u8 Byte,u8 n);//置位字节第nbit=0
float SquareRootFloat(float number);
#endif

