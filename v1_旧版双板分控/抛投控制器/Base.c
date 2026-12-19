
/* Base        */
/*---------------------------------------------------------------------*/

#include	"Base.h"


//和校验
u8 sum_check(u8 m,u8 *Udata)//和校验
{
	u8 i,sum;
	sum=0;
	for(i=0;i<m;i++)
	  sum+=Udata[i];
	return sum;	
}
u8 SUM_CRC8(u8 len,u8* Udata) 
{
    u8 i;
    u8 crc = 0x00;
    for(i=1;i<len;i++)
    {
       crc ^= Udata[i]; 
     }
    return crc;
}
//获得字节第nbit=1或0
/****n=0~7；
*////////////
bit get_byte_n(u8 byte,u8 n)
{
	bit B;
	switch(n)
	{
		case 0:
			B=byte & 0x01;
		break;
		case 1:
			B=byte & 0x02;
		break;
		case 2:
			B=byte & 0x04;
		break;
		case 3:
			B=byte & 0x08;
		break;
		case 4:
			B=byte & 0x10;
		break;
		case 5:
			B=byte & 0x20;
		break;
		case 6:
			B=byte & 0x40;
		break;
		case 7:
			B=byte & 0x80;
		break;	
	}
    return B;		
}
//置位字节第nbit=1
/****n=0~7；
*////////////
u8 SET_byte_n_H(u8 Byte,u8 n)
{
	u8 byte;
	byte=Byte;
	switch(n)
	{
				case 0:
		byte=byte | 0x01;//00000001
		break;
		case 1:
			byte=byte | 0x02;//00000010
		break;
		case 2:
			byte=byte | 0x04;//00000100
		break;
		case 3:
			byte=byte | 0x08;//00001000
		break;
		case 4:
			byte=byte | 0x10;//00010000
		break;
		case 5:
			byte=byte | 0x20;//00100000
		break;
		case 6:
			byte=byte | 0x40;//01000000
		break;
		case 7:
			byte=byte | 0x80;//10000000
		break;
	}
	return byte;
}
//置位字节第nbit=0
/****n=0~7；
*////////////
u8 SET_byte_n_L(u8 Byte,u8 n)
{
	u8 byte;
	byte=Byte;
	switch(n)
	{
		case 0:
			byte=byte & 0xFE;//11111110
		break;
		case 1:
			byte=byte & 0xFD;//11111101
		break;
		case 2:
			byte=byte & 0xFB;//11111011
		break;
		case 3:
			byte=byte & 0xF7;//11110111
		break;
		case 4:
			byte=byte & 0xEF;//11101111
		break;
		case 5:
			byte=byte & 0xDF;//11011111
		break;
		case 6:
			byte=byte & 0xBF;//10111111
		break;
		case 7:
			byte=byte & 0x7F;//01111111
		break;	
	}	
   return byte;	
}
//Quake III中不可思议的求解平方根实现方法
float SquareRootFloat(float number)
{
    long i;
    float x, y;
    const float f = 1.5F;

    x = number * 0.5F;
    y  = number;
    i  = * ( long * ) &y;
    i  = 0x5f3759df - ( i >> 1 );  //卡马克
//   i  = 0x5f375a86 - ( i >> 1 );  //Lomont
    y  = * ( float * ) &i;
    y  = y * ( f - ( x * y * y ) );
    y  = y * ( f - ( x * y * y ) );
    return number * y;
}
