
/* Communication通讯            */
/*---------------------------------------------------------------------*/

#include	"Communication.h"
#include  "SYS_config.h"
#include	"SYS_Data.h"
#include	"Base.h"
#include	"Base.h"
#include	"SYS_Data.h"
#include	"GPS.h"
#include	"SBUS.h"
//主串口发送数据
/*
数据格式：20个字符
buf[0]  0xAB  帧头
buf[1]  cmd     功能字
buf[2]=n    数据长度=n
buf[2+1]=0xx  数据
------------------
buf[2+n]=0xx  数据
buf[3+n]=0xx sum校验

*/
void UATX(u8 m)
{
	 u8 buf_len;
//   int intdata;
	 UART_TX[0]=0xAD;//帧头  
   switch (m)
	 {
		 case 1:
			UART_TX[1]=1;//检测数据
      UART_TX[2]=16;//数据长度	
		   //数据////////////
		  UART_TX[3]=(Altitude>>8) & 0xFF;	//高度*0.1m
		  UART_TX[4]=Altitude & 0xFF;
			UART_TX[5]=(GPS_Speed>>8) & 0xFF;   //GPS速度
	    UART_TX[6]=GPS_Speed & 0xFF;
		 	UART_TX[7]=(GPS_HDG>>8) & 0xFF;//航向角
	    UART_TX[8]=GPS_HDG & 0xFF;	
		 	 							
	    UART_TX[9]=(Fly_Rang>>8) & 0xFF;	//抛投距离*0.1m
	    UART_TX[10]=Fly_Rang & 0xFF;	

 	    UART_TX[11]=(GPSC_TargetPoint.Dis>>8) & 0xFF;	//抛投点距离目标点的距离*0.1m
	    UART_TX[12]=GPSC_TargetPoint.Dis & 0xFF;	 
     
	    UART_TX[13]=Key1;	//启动开关
	    UART_TX[14]=Key2;	//强制开舱
		 
		 	UART_TX[15]=(GPS_Altitude>>8) & 0xFF;	//GPS高度
	    UART_TX[16]=GPS_Altitude & 0xFF;	
			UART_TX[17]=GPS_Stat_number;
	
		 break;
	 case 2:
			UART_TX[1]=2;//坐标数据
      UART_TX[2]=16;//数据长度		   //数据////////////	 	
 
			UART_TX[3]=(gps_Down.Lon>>24) & 0xFF;//落点经度
	    UART_TX[4]=(gps_Down.Lon>>16) & 0xFF;	 
	    UART_TX[5]=(gps_Down.Lon>>8) & 0xFF;
	    UART_TX[6]=gps_Down.Lon & 0xFF;
		 
			UART_TX[7]=(gps_Down.Lat>>24) & 0xFF;//落点纬度
	    UART_TX[8]=(gps_Down.Lat>>16) & 0xFF;
	    UART_TX[9]=(gps_Down.Lat>>8) & 0xFF;
	    UART_TX[10]=gps_Down.Lat & 0xFF;		 
			
			UART_TX[11]=(GPS_lon>>24) & 0xFF;//当前经度
	    UART_TX[12]=(GPS_lon>>16) & 0xFF;	 
	    UART_TX[13]=(GPS_lon>>8) & 0xFF;
	    UART_TX[14]=GPS_lon & 0xFF;
		 
			UART_TX[15]=(GPS_Lat>>24) & 0xFF;//当前纬度
	    UART_TX[16]=(GPS_Lat>>16) & 0xFF;
	    UART_TX[17]=(GPS_Lat>>8) & 0xFF;
	    UART_TX[18]=GPS_Lat & 0xFF;		 						

		break; 
		 case 3:
			UART_TX[1]=3;//坐标数据
      UART_TX[2]=16;//数据长度	
		   //数据////////////
		 	 
			UART_TX[3]=(Target_lon>>24) & 0xFF;//目标经度
	    UART_TX[4]=(Target_lon>>16) & 0xFF;	 
	    UART_TX[5]=(Target_lon>>8) & 0xFF;
	    UART_TX[6]=Target_lon & 0xFF;
		 
			UART_TX[7]=(Target_lat>>24) & 0xFF;//目标纬度
	    UART_TX[8]=(Target_lat>>16) & 0xFF;
	    UART_TX[9]=(Target_lat>>8) & 0xFF;
	    UART_TX[10]=Target_lat & 0xFF;	
 						
	    UART_TX[11]=(GPS_Delayms>>8) & 0xFF;	//GPS延迟*ms
	    UART_TX[12]=GPS_Delayms & 0xFF;			 
	    UART_TX[13]=(Open_Delayms>>8) & 0xFF;	//开门延迟*ms	
	    UART_TX[14]=Open_Delayms & 0xFF;		
       if(Target_Fire_EN)
				 UART_TX[15]=0x11;
			 else
				 UART_TX[15]=0x22;
			UART_TX[16]=(Target_min_Dis_t0>>8) & 0xFF;	//开门延迟*ms	
	    UART_TX[17]=Target_min_Dis_t0 & 0xFF;		 
			 
			 
			break; 	 
		 
	 }
	 buf_len=UART_TX[2]+3; 
	 UART_TX[buf_len]=SUM_CRC8(buf_len,UART_TX);//和校验

}

/**************************/
//串口数据解析
void UART_RX_Pra(u8 *buf)
{	
	/***接受数据指令格式
	 buf[0]=0x66 帧头
	 buf[1]=m    功能字
	 buf[2]=n-2    数据长度=n-2
	 buf[3]=0xx  数据
	 ------------------
	 buf[n]=0xx  数据
	 buf[n+1]=0xx sum校验
	/***********/	
	if(buf[0]==0x66)//帧头
	{	
		u8 len;
		////数据校验位=buf[2]+2+1=buf[2]+3；
		len=buf[2]+3;	
		if(buf[len]==SUM_CRC8(len,buf))//和校验
		{
			long Data_L,Data_H;		
			
			switch (buf[1])//功能字
			{
				case 1://写入目标GPS坐标	
						Data_H=(buf[3]<<8)| buf[4];
						Data_L=(buf[5]<<8)| buf[6];
						Target_lon=Data_H*65536+Data_L;//写入目标经度
						Data_H=(buf[7]<<8)| buf[8];
						Data_L=(buf[9]<<8)| buf[10];
						Target_lat=Data_H*65536+Data_L;//写入目标纬度

					break;
				case 2://写入GPS延时*ms写入开门延时*ms
            GPS_Delayms=(buf[3]<<8)| buf[4];//GPS延时*ms
				    Open_Delayms=(buf[5]<<8)| buf[6];//开门延时*ms
					break;
				case 3://
					  
					break;
				case 4://保存数据
					T2R=0;
					SYSDataSave();
				  T2R=1;
			  break;
			}
   }	
 }
}