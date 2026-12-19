
/* ANOTC.h匿名科创上位机通讯协议处理            */
/*---------------------------------------------------------------------*/

#ifndef	__GPS_H
#define	__GPS_H

#include	"config.h"


#define	DK_Lon  0.0111333f
#define	DK_Lat  0.0111316f
//extern u8     GPS_Time[3];//GPS时间：时，分，秒
extern u8     GPS_modle;//定位模式
extern bit    GPS_Status;//定位状态
extern u8     GPS_Stat_number;//搜星数

extern bit    GPS_NS;//南北纬标志
extern bit    GPS_EW;//东西经标志
extern int    GPS_Speed; //GPS速度*0.1m/s
extern long   GPS_Altitude;//GPS_海拔高度*0.1m
extern int    GPS_HDG;//航向角度*0.1°
extern int    GPS_HDG_BACK;//返航航向角度*0.1°
extern u32    GPS_Lat,GPS_lon;
extern u32    GPS_Lon_T0,GPS_Lat_T0;

extern  int   GPS_lat_H;
extern  u32   GPS_lat_L;
extern  int   GPS_lon_H;
extern  u32   GPS_lon_L;
// 结构体类型定义
typedef struct 
{
    long  Dis;//计算出的距离*0.1m
    int   HDG;//计算出的航向角*0.1°

}GPSC;//
typedef struct 
{
    u32  Lon;//计算出的经度
    u32  Lat;//计算出的维度°

}GPSE;//

extern GPSC GPSC_TargetPoint;
extern GPSE gps_Down;


extern void GPS_Parser(u8 *Buf);
extern u8 ASIIC_n(u8 buf);
 //GPS点位距离和方位角计算
extern void GPS_PointCalculate(GPSC *gpsc,u32 Lo1, u32 La1, u32 Lo2, u32 La2);
extern void GPS_BackWardPoint(GPSE *gps_B, u32 now_Lon, u32 now_Lat, int T_Dis, int T_HDG);


extern void GPS_RX(u8 buf_n,u8 *buf);
extern unsigned char nmea_calc_checksum(const char *buf);
extern void Ublox_RX(u8 *buf);


extern float  Degree_to_Rad(u32 X_Lat);
#endif

