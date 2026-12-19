
/*Data_processing            */
/*----数据处理文件，对输入输出处理-----------------------------------------------------------------*/

#include	"Data_processing.h"
#include	"GPS.h"
#include  "SYS_config.h"
#include	"SYS_Data.h"
#include	"Base.h"
#include  "SPL06.h"
#include  "GPS.h"
#include  "SBUS.h"
#include	"Base.h"
#include	"SYS_Data.h"

//PWM脉冲输出转换
int PWM_actress(int m,u8 styp)
{
	//m输入-100~+100
	//输出脉冲对应1000us~2000us
	//输出计时数1us=主频MHZ/12
	//float Man_MHZ=35.0;
	float PWM_f;
	int PWM_n;
	int PWM_IN;
	PWM_IN=m;
	
	if(PWM_IN>100)
		PWM_IN=100;
	else if(PWM_IN<-100)
		PWM_IN=-100;
	//数据分三种情况转换为时针数
	switch(styp)
	{
		//35/12=2.91667;
		case 0://普通情况，由-100~100转换为1000us~2000us
			PWM_f=(1500+5*m)*2.91667;
		  break;
		case 1://油门通道，由0~100转换为1000us~2000us
			PWM_f=(1000+10*m)*2.91667;
		  break;
		case 2://特殊情况，由-100~100转换为500us~2500us
			PWM_f=(1500+10*m)*2.91667;
		  break;
	}
	
	PWM_n=PWM_f;
	return PWM_n;
}