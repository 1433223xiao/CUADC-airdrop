/* --- SPL06-001气压计数据处理---------------------------------------*/
/* ---  --- SPL06.c---------------------*/
/* --- ------------------------*/
/* -----------------------------------------------*/
/* ---  ---------------------------------------*/


#include  "SPL06.h"
#include	"STC32G_I2C.h"
#include	"STC32G_Delay.h"
#include	"SYS_Data.h"

long AL_T0=0;//起飞时高度
static float _kT, _kP;
int16 _c0, _c1, _c01,_c11, _c20, _c21, _c30;
int32 _c10, _c00;
spl06_result_t spl06_result;

	
//SPL06气压参数配置
void Spl06_pressure_config(u8 rate, u8 oversampling)
{
    u8 regval = 0;
	  u8 send_data[2];
		SLAW=0xEE;//SPL06地址
    SLAR=0xEF;
    switch(oversampling)
    {
        case PM_PRC_1:   _kP = 524288;  break;
        case PM_PRC_2:   _kP = 1572864; break;
        case PM_PRC_4:   _kP = 3670016; break;
        case PM_PRC_8:   _kP = 7864320; break;
        case PM_PRC_16:  _kP = 253952;  break;
        case PM_PRC_32:  _kP = 516096;  break;
        case PM_PRC_64:  _kP = 1040384; break;
        case PM_PRC_128: _kP = 2088960; break;
        default: break;
    }

    regval = rate | oversampling;
		send_data[0]=regval;	
    I2C_WriteNbyte(SP06_PSR_CFG, send_data, 1);	

    if(oversampling > PM_PRC_8)
    {
				send_data[0]=regval;	
        I2C_WriteNbyte(SP06_CFG_REG, send_data, 1);	
        regval |= SPL06_CFG_P_SHIFT;
				send_data[0]=regval;	
        I2C_WriteNbyte(SP06_CFG_REG, send_data, 1);			
    }
}
//SPL06温度参数配置
static void Spl06_temperature_config(u8 rate, u8 oversampling)
{
    u8 regval = 0;
    u8 send_data[2];
		SLAW=0xEE;//SPL06地址
    SLAR=0xEF;
    switch(oversampling)
    {
        case TMP_PRC_1:   _kT = 524288;  break;
        case TMP_PRC_2:   _kT = 1572864; break;
        case TMP_PRC_4:   _kT = 3670016; break;
        case TMP_PRC_8:   _kT = 7864320; break;
        case TMP_PRC_16:  _kT = 253952;  break;
        case TMP_PRC_32:  _kT = 516096;  break;
        case TMP_PRC_64:  _kT = 1040384; break;
        case TMP_PRC_128: _kT = 2088960; break;
        default: break;
    }
    
    regval = rate | oversampling | 0x80;
		send_data[0]=regval;	
    I2C_WriteNbyte(SP06_TMP_CFG, send_data, 1);
		  
    if(oversampling > PM_PRC_8)
    {
			send_data[0]=regval;	
      I2C_WriteNbyte(SP06_CFG_REG, send_data, 1);
      regval |= SPL06_CFG_T_SHIFT;
			send_data[0]=regval;	
      I2C_WriteNbyte(SP06_CFG_REG, send_data, 1);			
    }
}

int spl06_init()
{
    u8 regval = 0;
    u8 send_data[2];
		u8 Read_data[18];
		SLAW=0xEE;//SPL06地址
    SLAR=0xEF;
   
    regval = 0x89;	
	  send_data[0]=regval;	
    I2C_WriteNbyte(SP06_RESET, send_data, 1);
		
    I2C_ReadNbyte(SP06_ID, Read_data, 1);
		regval =Read_data[0];
    
    if (0x10 != regval)
    {
        return -1;
    }
    
    delay_ms(50);
    I2C_ReadNbyte(SP06_COEF, Read_data, 18);
    _c0 = ((int16)Read_data[0] << 4) | ((Read_data[1] & 0xF0) >> 4);
    _c0 = (_c0 & 0x0800) ? (0xF000 | _c0) : _c0;
    _c1 = ((int16)(Read_data[1] & 0x0F) << 8) | Read_data[2];
    _c1 = (_c1 & 0x0800) ? (0xF000 | _c1) : _c1;
    _c00 = ((int32)Read_data[3] << 12) | ((uint32)Read_data[4] << 4 ) | (Read_data[5] >> 4);
    _c00 = (_c00 & 0x080000) ? (0xFFF00000 | _c00) : _c00;
    _c10 = ((int32)(Read_data[5] & 0x0F) << 16) | ((uint32)Read_data[6] << 8) | Read_data[7];
    _c10 = (_c10 & 0x080000) ? (0xFFF00000 | _c10) : _c10;
    _c01 = ((int16)Read_data[8] << 8)  | Read_data[9];
    _c11 = ((int16)Read_data[10] << 8) | Read_data[11];
    _c20 = ((int16)Read_data[12] << 8) | Read_data[13];
    _c21 = ((int16)Read_data[14] << 8) | Read_data[15];
    _c30 = ((int16)Read_data[16] << 8) | Read_data[17];
    
    Spl06_pressure_config(PM_RATE_4, PM_PRC_4);
    Spl06_temperature_config(TMP_RATE_1, TMP_PRC_1);
    
    /* 启动测量 */
    send_data[0]=	MEAS_CTRL_ContinuousPressTemp;	  
    I2C_WriteNbyte(SP06_MEAS_CFG, send_data, 1);			
    return 0;
}

void spl06_get_raw_data(spl06_result_t *p_res)
{
    u8 regval[3] = {0};
		SLAW=0xEE;//SPL06地址
    SLAR=0xEF; 
		I2C_ReadNbyte(SP06_PSR_B2, regval, 3);
			
    p_res->Praw = (int32)regval[0] << 16 | (int32)regval[1] << 8 | regval[2];
    p_res->Praw = (p_res->Praw & 0x00800000) ? (0xFF000000 | p_res->Praw) : p_res->Praw;
		
    I2C_ReadNbyte(SP06_TMP_B2, regval, 3);
    p_res->Traw = (int32)regval[0] << 16 | (int32)regval[1] << 8 | regval[2];
    p_res->Traw = (p_res->Traw & 0x00800000) ? (0xFF000000 | p_res->Traw) : p_res->Traw;
}
/* 启动测量 */
void SPLo6_CTRL(void)
{
    u8 send_data[2];
		SLAW=0xEE;//SPL06地址
    SLAR=0xEF;
	  send_data[0]=	MEAS_CTRL_ContinuousPressTemp;	  
    I2C_WriteNbyte(SP06_MEAS_CFG, send_data, 1);	
}
void spl06_get_result(spl06_result_t *p_res)
{

    float Praw_sc = p_res->Praw / _kP;
    float Traw_sc = p_res->Traw / _kT;
	
    spl06_get_raw_data(p_res);
    p_res->Pcomp = _c00 + Praw_sc * (_c10 + Praw_sc * (_c20 + Praw_sc * _c30))+ Traw_sc * _c01+ Traw_sc * Praw_sc * (_c11 + Praw_sc * _c21);
    
    p_res->Tcomp = _c0 * 0.5 + _c1 * Traw_sc;
}
//获取高度0.01m
float Spl06_get_Altitude(void)
{
	float AL_r;
	//读取数据
	spl06_get_result(&spl06_result);
			

  AL_r=spl06_result.Pcomp;//-AL_T0;	
	Air_Pressure=AL_r;//记录当前气压值
	
	AL_r=(101325-AL_r)*8.5;//0.01m
	return AL_r;	
}
//重置气压高度计
void Air_Altitude_Rest(void)
{
	float air_R[10];
	u8 i;
	//先测量5次舍弃
	for(i=0;i<5;i++)
	{
		Spl06_get_Altitude();
		SPLo6_CTRL();
		delay_ms(100);
	}
	//再测量5次求中位数
	for(i=0;i<5;i++)
	{
		air_R[i]=Spl06_get_Altitude();
		SPLo6_CTRL();
		delay_ms(100);
	}
   AL_T0=Median_filtering(5 ,air_R);
}
//中值滤波算法
//
long Median_filtering(u8 n ,float *Sdata)
{
	u8 i,k;
	float D_OUT,D_L;
	for(k=0;k<n-1;k++)
	{
		for(i=0;i<n-1;i++)
	  {
		  //由大到小排
		  if(Sdata[i]<Sdata[i+1])//判断大小
		  {
				 D_L=Sdata[i];        //暂存
		     Sdata[i]=Sdata[i+1]; //对调位置
			   Sdata[i+1]=D_L;      //对调位置
		  }
	   }
	}
	D_OUT=Sdata[(n-1)/2];//输出中值
	return D_OUT;
}
