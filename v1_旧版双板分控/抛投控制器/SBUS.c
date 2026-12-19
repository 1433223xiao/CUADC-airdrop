
/* SBUS协议解析           */
/*---------------------------------------------------------------------*/

#include	"SBUS.h"
#include	"Base.h"
#include	"SYS_Data.h"
#include	"Data_processing.h"
#include  "SYS_config.h"
int8 xdata RC_IN_CH[16]={0};
void SBUS_Parser(u8 *Sbuf)
{
	u8 i;
	int Sbus_CH[16];
	Sbus_CH[0]=Sbuf[1] >> 0 | Sbuf[2] << 8 & 0x7ff;
	Sbus_CH[1]=Sbuf[2] >> 3 | Sbuf[3] << 5 & 0x7ff;
	Sbus_CH[2]=Sbuf[3] >> 6 | Sbuf[4] << 2 | Sbuf[5] << 10 & 0x7ff;
	Sbus_CH[3]=Sbuf[5] >> 1 | Sbuf[6] << 7 & 0x7ff;
	Sbus_CH[4]=Sbuf[6] >> 4 | Sbuf[7] << 4 & 0x7ff;
	Sbus_CH[5]=Sbuf[7] >> 7 | Sbuf[8] << 1 | Sbuf[9] << 9 & 0x7ff;
	Sbus_CH[6]=Sbuf[9] >> 2 | Sbuf[10] << 6 & 0x7ff;
	Sbus_CH[7]=Sbuf[10] >>5 | Sbuf[11] << 3 & 0x7ff;
	Sbus_CH[8]=Sbuf[12] >>0 | Sbuf[13] << 8 & 0x7ff;
	Sbus_CH[9]=Sbuf[13] >> 3 | Sbuf[14] << 5 & 0x7ff;
	Sbus_CH[10]=Sbuf[14] >> 6 | Sbuf[15] << 2 | Sbuf[16] << 10 & 0x7ff;
	Sbus_CH[11]=Sbuf[16] >> 1 | Sbuf[17] << 7 & 0x7ff;
	Sbus_CH[12]=Sbuf[17] >> 4 | Sbuf[18] << 4 & 0x7ff;
	Sbus_CH[13]=Sbuf[18] >> 7 | Sbuf[19] << 1 | Sbuf[20] << 9 & 0x7ff;
	Sbus_CH[14]=Sbuf[20] >> 2 | Sbuf[21] << 6 & 0x7ff;
	Sbus_CH[15]=Sbuf[21] >>5 | Sbuf[22] << 3 & 0x7ff;
	////数据值在272~1712/////
	for(i=0;i<16;i++)
	{
		float x;
		//x=(Sbus_CH[i]-992)/1.6;//(-450~+450)	
		x=(Sbus_CH[i]-992)/7.2;//(-100~+100)	
		RC_IN_CH[i]=x;		
		if(RC_IN_CH[i]>100)
			RC_IN_CH[i]=100;
		else if(RC_IN_CH[i]<-100)
			RC_IN_CH[i]=-100;			
	} 
    Key1=RC_3Switch_read(RC_IN_CH[4]);
	  Key2=RC_3Switch_read(RC_IN_CH[5]);
    LED1=~LED1;
}


//三档开关数值转换
int8 RC_3Switch_read(int m)
{
	int8 kit;
	if(m<-70)
		kit=-1;
	else if(m>70)
		kit=1;
	else 
		kit=0;
	return kit;
}
