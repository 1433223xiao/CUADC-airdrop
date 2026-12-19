
/* GPS串口信号解析           */
/*---------------------------------------------------------------------*/

#include	"GPS.h"
#include "stc32g.h"
#include  "math.h"
#include	"Base.h"
#include  "SYS_config.h"
u32    GPS_Lat=0;
u32    GPS_lon=0;
u32    GPS_Lon_T0=0;
u32    GPS_Lat_T0=0;

int    GPS_lat_H=0;
u32    GPS_lat_L=0;
int    GPS_lon_H=0;
u32    GPS_lon_L=0;

//u8     GPS_Time[3];//GPS时间：时，分，秒
u8     GPS_modle=0;//定位模式
bit    GPS_Status=0;//定位状态
u8     GPS_Stat_number=0;//搜星数

bit    GPS_NS=0;//南北纬标志
bit    GPS_EW=0;//东西经标志
int    GPS_Speed=0;//GPS速度*0.1km/h
long   GPS_Altitude=0;//GPS_海拔高度
int    GPS_HDG=0;//航向角度*0.1°
int    GPS_HDG_BACK;//返航航向角度*0.1°



void GPS_Parser(u8 *Buf)
{	
	//$GPGGA
	/*
	 $GPGGA,<1>,<2>,<3>,<4>,<5>,<6>,<7>,<8>,<9>,M,<10>,M,<11>,<12>*hh<CR><LF>
	 * <1> UTC时间，hhmmss（时分秒）格式
	 * <2> 纬度ddmm.mmmm（度分）格式（前面的0也将被传输）
	 * <3> 纬度半球N（北半球）或S（南半球）
	 * <4> 经度dddmm.mmmm（度分）格式（前面的0也将被传输）
	 * <5> 经度半球E（东经）或W（西经）
	 * <6> GPS状态：0=未定位，1=非差分定位，2=差分定位，6=正在估算
	 * <7> 正在使用解算位置的卫星数量（00~12）（前面的0也将被传输）
	 * <8> HDOP水平精度因子（0.5~99.9）
	 * <9> 海拔高度（-9999.9~99999.9）
	 * <10> 地球椭球面相对大地水准面的高度
	 * <11> 差分时间（从最近一次接收到差分信号开始的秒数，如果不是差分定位将为空）
	*/
	
	if(Buf[0]==0x24 && Buf[1]==0x47 )//$G
	{
		if(Buf[3]=='G' && Buf[4]=='G' && Buf[5]=='A')//GGA
		{		
			u8 m,n;
			m=7;
			n=7;
			// <1> UTC时间，hhmmss:tt（时分秒）格式
			while (Buf[m]!=0x2c)//分隔符，逗号
			{
				m+=1;
				if((m-n)>15)
					break;
			}
			/*
			if((m-n)==9)//解析时间
			{
				
			}
			*/
			m+=1;
			n=m;	
     				
			// <2> 纬度ddmm.mmmm（度分）格式（前面的0也将被传输）
			 while (Buf[m]!=0x2c)//分隔符，逗号
			  {
				   m+=1;
				   if((m-n)>15)
				     break;
			  }
				/*
			  if((m-n)==10)
			  {
					
			   }
				*/
				 m+=1;
			   n=m;			
				
		//  <3> 纬度半球N（北半球）或S（南半球）
			while (Buf[m]!=0x2c)//分隔符，逗号
			{
				 m+=1;
				 if((m-n)>3)
				  break;
		  }
			/*
			if((m-n)==1)
			 {
				 
			 }
			*/
			 m+=1;
			 n=m;     	 	
	 // <4> 经度dddmm.mmmm（度分）格式（前面的0也将被传输）
				while (Buf[m]!=0x2c)//分隔符，逗号
			  {
				   m+=1;
				   if((m-n)>15)
				     break;
			  }
				/*
			  if((m-n)==11)
			  {
					
			  }
				*/
				m+=1;
		    n=m;					
	 // <5> 经度半球E（东经）或W（西经）
				 while (Buf[m]!=0x2c)//分隔符，逗号
			  {
					
				   m+=1;
				   if((m-n)>3)
				      break;
		    }
				/*
			  if((m-n)==1)
			  {
					
			  }
				*/
			    m+=1;
			    n=m;				 
	 //<6> GPS状态：0=未定位，1=非差分定位，2=差分定位，6=正在估算
				while (Buf[m]!=0x2c)//分隔符，逗号
			  {
				   m+=1;
				   if((m-n)>3)
				      break;
		    }
				/*
			  if((m-n)==1)
			  {
					
			  }*/
			    m+=1;
			    n=m;				 
	 //<7> 正在使用解算位置的卫星数量（00~12）（前面的0也将被传输）
				while (Buf[m]!=0x2c)//分隔符，逗号
			  {
				   m+=1;
				   if((m-n)>5)
				      break;
		    }
			  if((m-n)==2)
			  {				
					GPS_Stat_number=ASIIC_n(Buf[n])*10+ASIIC_n(Buf[n+1]);
			  }
			    m+=1;
			    n=m;			 
	 //<8> HDOP水平精度因子（0.5~99.9）
				while (Buf[m]!=0x2c)//分隔符，逗号
			  {
				   m+=1;
				   if((m-n)>7)
				      break;
		    }
			  if((m-n)==3)
			  {
					
			  }
			    m+=1;
			    n=m;				 
	 //<9> 海拔高度（-9999.9~99999.9或mmmm）
				while (Buf[m]!=',')//分隔符，逗号
			  {
				   m+=1;
				   if((m-n)>10)
				     break;
			  }		
			  if((m-n)>2 && (m-n)<10)
			  {	
					u8 point_n=0;
				  long alt_k=1;
					long alt=0;
					u8 k;
					k=m-n;
					while(k>0)
					{						
            if(Buf[n+k-1]=='.')
							point_n=m-n-k;
						else if(Buf[n+k-1]=='-')
							alt=0-alt;
						else
						{							
						  alt=alt+ASIIC_n(Buf[n+k-1])*alt_k;
							alt_k=alt_k*10;
						}	
						k-=1;
					}
					if(point_n!=0)
					{
						alt_k=10*point_n;				
					  alt=alt/alt_k;
					}	       
           GPS_Altitude=alt;					
				}
				m+=1;
			  n=m;				 
	// <10> 地球椭球面相对大地水准面的高度			 
	// <11> 差分时间（从最近一次接收到差分信号开始的秒数，如果不是差分定位将为空）
			
		}
		
		/*$GPRMC(推荐定位信息，Recommended Minimum Specific GPS/Transit Data) 
		$GPRMC 语句的基本格式如下：
		$GPRMC,(1),(2),(3),(4),(5),(6),(7),(8),(9),(10),(11),(12)*hh(CR)(LF)
    (1)UTC 时间，hhmmss（时分秒）
    (2)定位状态，A=有效定位，V=无效定位
    (3)纬度 ddmm.mmmmm 度分）
    (4)纬度半球 N（北半球）或 S（南半球）
    (5)经度 dddmm.mmmmm 度分）
    (6)经度半球 E（东经）或 W（西经）
    (7)地面速率（000.0~999.9 节）
    (8)地面航向（000.0~359.9 度，以真北方为参考基准）
    (9)UTC 日期，ddmmyy（日月年）
    (10)磁偏角（000.0~180.0 度，前导位数不足则补 0）
    (11)磁偏角方向，E（东）或 W（西） (12)模式指示（A=自主定位，D=差分，R=RTK，E=估算，N=数据无效
    */
		else if(Buf[3]==0x52 && Buf[4]==0x4D && Buf[5]==0x43)//RMC
		{	
			u8 m,n;	     		
			m=7;
			n=7;
			//* <1> UTC时间，hhmmss:tt（时分秒）格式
			while (Buf[m]!=0x2c)//分隔符，逗号
			{
				m+=1;
				if((m-n)>10)
					break;
			}
			/*
			if((m-n)==10)//解析时间
			{
				
			}*/
			
			m+=1;
			n=m;
			//(2)定位状态，A=有效定位，V=无效定位
			while (Buf[m]!=0x2c)//分隔符，逗号
			{
				m+=1;
				if(m>3)
				break;
			}
			if((m-n)==1)
			{						
				if(Buf[n]=='A')//A=有效定位
					GPS_Status=1;							   				
				else   					
					GPS_Status=0;//定位无效									
			}
			m+=1;
			n=m;	
			//有效定位
			if( GPS_Status==1)
			{												
				int Co;
				//(3)纬度 ddmm.mmmmm 度分）
			   while (Buf[m]!=0x2c)//分隔符，逗号
			  {
				   m+=1;
				   if((m-n)>10)
				     break;
			  }
			  if((m-n)==10)
			  {
					u32 GPS_Lat_D,GPS_Lat_m,GPS_Lat_s;//定位坐标纬度，度、分
          
				//度
				  GPS_Lat_D=ASIIC_n(Buf[n])*10+ASIIC_n(Buf[n+1]);
					GPS_lat_H=GPS_Lat_D;
				//分
				  GPS_Lat_m=ASIIC_n(Buf[n+2])*10+ASIIC_n(Buf[n+3]);
				  GPS_Lat_s=ASIIC_n(Buf[n+5])*10000+ASIIC_n(Buf[n+6])*1000+ASIIC_n(Buf[n+7])*100;
				  GPS_Lat_s=GPS_Lat_s+ASIIC_n(Buf[n+8])*10+ASIIC_n(Buf[n+9]);
					
					GPS_lat_L=((GPS_Lat_m*100000+GPS_Lat_s)*10)/6;
					GPS_Lat=GPS_Lat_D*10000000+GPS_lat_L;
			   }
				 m+=1;
			   n=m;
				//(4)纬度半球 N（北半球）或 S（南半球）
				 	while (Buf[m]!=0x2c)//分隔符，逗号
			    {
				     m+=1;
				     if((m-n)>3)
				       break;
		     	}
			    if((m-n)==1)
			    {
				     if(Buf[n]==0x4E)//N=北半球
				     GPS_NS=1;
				     else
					   GPS_NS=0;//S（南半球）	 
			    }
			    m+=1;
			    n=m;	
				 //(5)经度 dddmm.mmmmm 度分）
				while (Buf[m]!=0x2c)//分隔符，逗号
			  {
				   m+=1;
				   if((m-n)>11)
				     break;
			  }
			  if((m-n)==11)
			  {
					u32  GPS_lon_D,GPS_lon_m,GPS_lon_s;//定位坐标经度，度、分
				//度
				  GPS_lon_D=ASIIC_n(Buf[n])*100+ASIIC_n(Buf[n+1])*10+ASIIC_n(Buf[n+2]);
					GPS_lon_H=GPS_lon_D;
				//分
				  GPS_lon_m=ASIIC_n(Buf[n+3])*10+ASIIC_n(Buf[n+4]);
				  GPS_lon_s=ASIIC_n(Buf[n+6])*10000+ASIIC_n(Buf[n+7])*1000+ASIIC_n(Buf[n+8])*100;
				  GPS_lon_s=GPS_lon_s+ASIIC_n(Buf[n+9])*10+ASIIC_n(Buf[n+10]);
					GPS_lon_L=((GPS_lon_m*100000+GPS_lon_s)*10)/6;	   
				  GPS_lon=GPS_lon_D*10000000+GPS_lon_L;	       
			  }
				m+=1;
			  n=m;	
				 //(6)经度半球 E（东经）或 W（西经）
				while (Buf[m]!=0x2c)//分隔符，逗号
			  {
				   m+=1;
				   if((m-n)>3)
				      break;
		    }
			  if((m-n)==1)
			  {
				   if(Buf[n]==0x45)//E（东经）
				   GPS_EW=1;
				   else
					 GPS_EW=0;//W（西经）
			  }
			    m+=1;
			    n=m;				
				//(7)地面速率（0.000~999.9 节）
        while (Buf[m]!=',')//分隔符，逗号
			  {
				   m+=1;
				   if((m-n)>8)
				     break;
			  }
			  if((m-n)>3)
			  {
					u8 hi;
					u32 GPS_s;
					hi=n;
					while (Buf[hi]!='.')//分隔符.
					{
						hi+=1;
						if((hi-n)>6)
							break;
					}
					switch(hi-n)
					{
						case 1://m.nnn
							GPS_s=(ASIIC_n(Buf[n])*10+ASIIC_n(Buf[n+2]))*514;					  
						  break;
						case 2://mm.nn;
							GPS_s=((ASIIC_n(Buf[n]))*100+ASIIC_n(Buf[n+1])*10+ASIIC_n(Buf[n+3]))*514;					
						  break;
						case 3://mmm.n;
							GPS_s=((ASIIC_n(Buf[n]))*1000+ASIIC_n(Buf[n+1])*100+ASIIC_n(Buf[n+2])*10+ASIIC_n(Buf[n+4]))*514;
						  break;
						case 4://mmmm.n;
							GPS_s=((ASIIC_n(Buf[n]))*10000+(ASIIC_n(Buf[n+1]))*1000+ASIIC_n(Buf[n+2])*100+ASIIC_n(Buf[n+3])*10+ASIIC_n(Buf[n+5]))*514;
						  break;						
					}
					GPS_s=GPS_s/1000;
					GPS_Speed=GPS_s;//GPS速度*0.1m/s
					
			  }
				m+=1;
			  n=m;
				   // (8)地面航向（000.0~359.9 度，以真北方为参考基准）
				while (Buf[m]!=0x2c)//分隔符，逗号
			  {
				   m+=1;
				   if((m-n)>7)
				     break;
			  }
				if((m-n)>3)
				{
					//航向角度*0.1°
				  Co=(ASIIC_n(Buf[n]))*1000+ASIIC_n(Buf[n+1])*100+ASIIC_n(Buf[n+2])*10+ASIIC_n(Buf[n+4]);
				  if(Co>-1 &&Co<3600)
				  {
				    GPS_HDG=Co;
				  }
				}	
			}			
		}
  }
}
//GPS数据串字符分解
void GPS_RX(u8 buf_n,u8 *buf)
{
	if(buf[0]==0x24)
	{			
	  u8 m=0;
	  u8 buf_n_start=0;
	  u8 buf_n_stop=0;	
	  bit msg_ok=0;

	  while(m<(buf_n-1))
	  {
		  m+=1;
		  switch (buf[m])
		  {
			  case '$':
				  buf_n_start=m;
			  break;
			  case '*':
				  buf_n_stop=m;
			    msg_ok=1;
			  break;
		  }
		  if(msg_ok==1)//消息装载完毕
		  {
			  u8 k,i;
			  u8 Read_Data[128]={0};
			  k=buf_n_stop-buf_n_start+2;
			  for(i=0;i<k+1;i++)
			  {
				  Read_Data[i]=buf[buf_n_start+i];
			  }
			  if(buf[buf_n_stop+1]==nmea_calc_checksum(Read_Data));
			  {
			     GPS_Parser(Read_Data);
			  }
			  msg_ok=0;
		  }       				
	  }
  }
	else if(buf[0]==0xB5 )
	{
		Ublox_RX(buf);
	}
}

/*以下代码计算NMEA语句的校验和.
 * Calculate nmea sentence's checksum
 * @buf:        nmea sentence
 * @return:     checksum
 */
unsigned char nmea_calc_checksum(const char *buf)
{
        const char *p = buf;
        unsigned char chs = 0;
        while (*p == '$')               // skip '$'
                p++;
        while (*p != '*' && *p != 0)
                chs ^= *p++;
        return chs;
}

u8 ASIIC_n(u8 buf)
{
	u8 m;	
	if(buf>0x30 && buf<0x3A)
	   m=buf-0x30;
	else
		m=0;
	  return m;	
}


void Ublox_RX(u8 *buf)
{
	if(buf[2]==0x01)
	{
		switch(buf[2])
	  {
			case 0x02:
				
			break;
		  case 0x03:
				
			break;
			case 0x06:
				
			break;
			case 0x12:
				
			break;			
	  }
	}

}


//GPS点位距离和方位角计算
//方位角是以点1为基准计算的方位角，正北=0°，顺时针增大。
void GPS_PointCalculate(GPSC *gpsc,u32 Lo1, u32 La1, u32 Lo2, u32 La2)
{
		//计算纬度方向长度
	float D_Lat;
	float VA_Lat;
	float D_LON;
	float dist;
	
	//计算纬度差*0.000001°
	//纬度相等时
	if(La1==La2){
		D_Lat=0;
		VA_Lat=La1;
	}
	//纬度不等时
	else
		{
	  long A_Lat;
	  float A_Lat_f;
		//求角度差
		if(La1>La2)
		  A_Lat=La1-La2;
	  else
			A_Lat=La2-La1;	
	  A_Lat_f=A_Lat;
	   //计算纬度方向距离*1m;
	  D_Lat=DK_Lat*A_Lat_f;
		//计算平均纬度
	  VA_Lat=(La1+La2)/20000000;
	}	
	 //角度转弧度
	 VA_Lat=VA_Lat/57.295578;
	
	//计算经度方向长度////////////
	//经度相等时
	if(Lo1==Lo2){
		D_LON=0;
		}
	//经度不相等时
	else{
	  long A_LON;
	  float A_LON_f;
	  //计算经度差*0.0000001°
	  if(Lo1>Lo2)
	    A_LON=Lo1-Lo2;
	  else
		  A_LON=Lo2-Lo1;
	  A_LON_f=A_LON;
	  //计算经度方向距离*1m;
	  D_LON=A_LON_f*cos(VA_Lat)*DK_Lon;
	}
	//直线距离求解//////////
	if(D_Lat==0 && D_LON==0)
		dist=0;
	else if(D_Lat==0 && D_LON!=0)
		dist=D_LON;
	else if(D_Lat!=0 &&D_LON==0)
		dist=D_Lat;
	//勾股定理求距离
	else
	{ 
	  dist = sqrt(D_Lat * D_Lat + D_LON * D_LON);
	}
	//dist=dist*0.985;
	//改20250919,DIS距离单位0.1米
	if(dist<1000 || dist==1000)
		dist=dist*9.92;
	else if((dist>1000 && dist<10000) || dist==10000)
		dist=dist*9.93;
	else if((dist>10000 && dist<200000) || dist==200000)
		dist=dist*9.94;	
	else if(dist>200000)
		dist=dist*9.97;	
	
	gpsc->Dis=dist;
	////////////以P1为基准求P2的航向角0~360°/////////////////
	//反三角函数求角度
	//计算角度前提条件//距离需大于5m
	if(dist>5)
	{
		//特殊情况
		//纬度相等
		if(La1==La2)
		{
			//P1经度>P2经度，在东经情况下
			if(Lo1<Lo2)
				gpsc->HDG=900;//航向角*0.1°
			else
				gpsc->HDG=2700;//航向角*0.1°
		}
		//经度相等
		else if(Lo1==Lo2)
		{
			//P1纬度>P2纬度，在东经情况下
			if(La1>La2)
				gpsc->HDG=1800;//航向角*0.1°
			else
				gpsc->HDG=0;//航向角*0.1°						
		}
		//经纬度都不相等
		else
		{
			float C;
			//反正切函数求角度
			C=atan(D_Lat/D_LON);
			//弧度转角度
			C=C*57.295578;
			//在东经北纬的情况下
			if(Lo1<Lo2)
			{
				if(La1<La2)//象限1
					C=(90-C)*10;
				else//象限2
	        C=(90+C)*10;
			}
			else
			{
				if(La1>La2)//象限3
          C=(270-C)*10;
				else//象限4
				  C=(270+C)*10;
			}
			gpsc->HDG=C;
		}	
	}
}

/****
GPS坐标反推算法
通过当前GPS坐标、目标方位角*0.1°和距离*0.1m反推出目标的坐标。
GPS_B *gps_B:目标坐标结构体
now_Lon：起点坐标经度
now_Lat:起点坐标维度
T_Dis：目标距离*0.1米
T_HDG:目标方向角，相对于当前点的方向角*0.1°
//本算法仅针对北纬、东经环境下
******/
void GPS_BackWardPoint(GPSE *gps_B, u32 now_Lon, u32 now_Lat, int T_Dis, int T_HDG)
{
	//首先距离必须大于0
	if(T_Dis==0)
	{
		  gps_B->Lon=now_Lon;
			gps_B->Lat=now_Lat;	
	}
	else if(T_Dis>0)
	{
		float F_Lat,F_Lon;
		u32    u32_Lat,u32_Lon;
   	if(T_HDG==0)//正北,经度=，维度+
		{
			gps_B->Lon=now_Lon;//经度不变
			F_Lat=T_Dis/DK_Lat/10;//维度数值差
			u32_Lat=F_Lat;//转换数据格式
			gps_B->Lat=now_Lat+u32_Lat;
		}
		else if(T_HDG>0 &&T_HDG<900)//东北,经度+，维度+
		{
			float Dis_Lon,Dis_Lat;
			float D_Rad;
			//角度转弧度
			D_Rad=T_HDG/572.95578;//方位角转成弧度			
			//解算经纬度分量
			Dis_Lon=T_Dis*sin(D_Rad)/10;
			Dis_Lat=T_Dis*cos(D_Rad)/10;
			//解算经纬度数值差
			F_Lat=Dis_Lat/DK_Lat;//维度数值差
			F_Lon=Dis_Lon/(DK_Lat*cos(Degree_to_Rad(now_Lat)));//经度数值差
			//终值数据类型转换
			u32_Lon=F_Lon;//转换数据格式
			u32_Lat=F_Lat;//转换数据格式
			//终值计算
			gps_B->Lon=now_Lon+u32_Lon;
			gps_B->Lat=now_Lat+u32_Lat;
		}
		else if(T_HDG==900)//正东,经度+，维度=
		{

			gps_B->Lat=now_Lat;//经度不变
			F_Lon=T_Dis/(DK_Lat*cos(Degree_to_Rad(now_Lat)))/10;//经度数值差
			u32_Lon=F_Lon;//转换数据格式	
			gps_B->Lon=now_Lon+u32_Lon;		
		}
		else if(T_HDG>900 &&T_HDG<1800)//东南,经度+，维度-
		{
			float Dis_Lon,Dis_Lat;
			float D_Rad;
			//角度转弧度
			D_Rad=(1800-T_HDG)/572.95578;//方位角转成弧度			
			//解算经纬度分量
			Dis_Lon=T_Dis*sin(D_Rad)/10;
			Dis_Lat=T_Dis*cos(D_Rad)/10;
			//解算经纬度数值差
			F_Lat=Dis_Lat/DK_Lat;//维度数值差
			F_Lon=Dis_Lon/(DK_Lat*cos(Degree_to_Rad(now_Lat)));//经度数值差
			//终值数据类型转换
			u32_Lon=F_Lon;//转换数据格式
			u32_Lat=F_Lat;//转换数据格式
			//终值计算
			gps_B->Lon=now_Lon+u32_Lon;
			gps_B->Lat=now_Lat-u32_Lat;			
		}
		else if(T_HDG==1800)//正南,经度=，维度-
		{
			gps_B->Lon=now_Lon;//经度不变
			F_Lat=T_Dis/DK_Lat/10;//维度数值差
			u32_Lat=F_Lat;//转换数据格式
			gps_B->Lat=now_Lat-u32_Lat;		
		}
		else if(T_HDG>1800 &&T_HDG<2700)//西南,经度-，维度-
		{
			float Dis_Lon,Dis_Lat;
			float D_Rad;
			//角度转弧度
			D_Rad=(T_HDG-1800)/572.95578;//方位角转成弧度			
			//解算经纬度分量
			Dis_Lon=T_Dis*sin(D_Rad)/10;
			Dis_Lat=T_Dis*cos(D_Rad)/10;
			//解算经纬度数值差
			F_Lat=Dis_Lat/DK_Lat;//维度数值差
			F_Lon=Dis_Lon/(DK_Lat*cos(Degree_to_Rad(now_Lat)));//经度数值差
			//终值数据类型转换
			u32_Lon=F_Lon;//转换数据格式
			u32_Lat=F_Lat;//转换数据格式
			//终值计算
			gps_B->Lon=now_Lon-u32_Lon;
			gps_B->Lat=now_Lat-u32_Lat;				
		}
		else if(T_HDG==2700)//正西,经度-，维度=
		{
			gps_B->Lat=now_Lat;//经度不变
			F_Lon=T_Dis/(DK_Lat*cos(Degree_to_Rad(now_Lat)))/10;//经度数值差
			u32_Lon=F_Lon;//转换数据格式	
			gps_B->Lon=now_Lon-u32_Lon;			
		}	
    else if(T_HDG>2700 &&T_HDG<3600)//西北,经度-，维度+
		{
			float Dis_Lon,Dis_Lat;
			float D_Rad;
			//角度转弧度
			D_Rad=(3600-T_HDG)/572.95578;//方位角转成弧度			
			//解算经纬度分量
			Dis_Lon=T_Dis*sin(D_Rad)/10;
			Dis_Lat=T_Dis*cos(D_Rad)/10;
			//解算经纬度数值差
			F_Lat=Dis_Lat/DK_Lat;//维度数值差
			F_Lon=Dis_Lon/(DK_Lat*cos(Degree_to_Rad(now_Lat)));//经度数值差
			//终值数据类型转换
			u32_Lon=F_Lon;//转换数据格式
			u32_Lat=F_Lat;//转换数据格式
			//终值计算
			gps_B->Lon=now_Lon-u32_Lon;
			gps_B->Lat=now_Lat+u32_Lat;			
		}		
	}
}
//角度专弧度
/*****
//X_Lat输入的纬度

***********/
float  Degree_to_Rad(u32 X_Lat)
{
	float C=0;
	C=X_Lat;
	/******
	C/=10000000;//维度数值有u32转换为float
	//角度转弧度
	C=C/57.295578;
	*///////////
	//合并
	C/=572955780;//维度弧度
	return C;
}