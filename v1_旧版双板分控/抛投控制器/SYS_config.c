/* --- -系统初始化函数---------------------------------------*/
/* ---  ---SYS_config.c---------------------*/
/* --- ------------------------*/
/* -----------------------------------------------*/
/* ---  ---------------------------------------*/
/* ---  -------------------------------------------------*/

/*---------------------------------------------------------------------*/

#include  "SYS_config.h"
bit	DmaTx1Flag;
bit	DmaRx1Flag;
bit	DmaTx2Flag;
bit	DmaRx2Flag;
bit	DmaTx3Flag;
bit	DmaRx3Flag;
bit	DmaTx4Flag;
bit	DmaRx4Flag;

u8 xdata Dma_UART2_Buffer[64]={0};	//收发共用缓存，同时使用多路串口时每个串口需分别定义缓存，以免相互干扰

/******************* IO配置函数 *******************/
void	GPIO_config(void)
{
	P0_MODE_IO_PU( GPIO_Pin_0|GPIO_Pin_1|GPIO_Pin_2|GPIO_Pin_3);		//P1.0123 设置为准双向口	
	P1_MODE_IO_PU( GPIO_Pin_0|GPIO_Pin_1|GPIO_Pin_4|GPIO_Pin_5);		//P1.0145 设置为准双向口	
	P2_MODE_OUT_PP( GPIO_Pin_4|GPIO_Pin_5);		//P2.45 设置为推免输出	
	P3_MODE_OUT_PP( GPIO_Pin_4|GPIO_Pin_5);		//P3.45 设置为推免输出	
	
}

/***************  串口初始化函数 *****************/
void	UART_config(void)
{
	COMx_InitDefine		COMx_InitStructure;					//结构定义
	
	//串口2：数传 115200
	COMx_InitStructure.UART_Mode      = UART_8bit_BRTx;	//模式, UART_ShiftRight,UART_8bit_BRTx,UART_9bit,UART_9bit_BRTx
	COMx_InitStructure.UART_BRT_Use   = BRT_Timer2;			//选择波特率发生器, BRT_Timer1, BRT_Timer2 (注意: 串口2固定使用BRT_Timer2)
	COMx_InitStructure.UART_BaudRate  = 115200ul;			//波特率, 一般 110 ~ 115200
	COMx_InitStructure.UART_RxEnable  = ENABLE;				//接收允许,   ENABLE或DISABLE
	COMx_InitStructure.BaudRateDouble = DISABLE;			//波特率加倍, ENABLE或DISABLE
	UART_Configuration(UART2, &COMx_InitStructure);		//初始化串口1 UART1,UART2,UART3,UART4
	NVIC_UART2_Init(ENABLE,Priority_3);		//中断使能, ENABLE/DISABLE; 优先级(低到高) Priority_0,Priority_1,Priority_2,Priority_3
	UART2_SW(UART2_SW_P10_P11);		//UART2_SW_P10_P11,UART2_SW_P46_P47
  
	//串口3：GPS
	COMx_InitStructure.UART_Mode      = UART_8bit_BRTx;	//模式, UART_ShiftRight,UART_8bit_BRTx,UART_9bit,UART_9bit_BRTx
	COMx_InitStructure.UART_BRT_Use   = BRT_Timer3;			//选择波特率发生器, BRT_Timer3, BRT_Timer2 (注意: 串口2固定使用BRT_Timer2)
	COMx_InitStructure.UART_BaudRate  = 115200ul;//串口
	COMx_InitStructure.UART_RxEnable  = ENABLE;				//接收允许,   ENABLE或DISABLE
	UART_Configuration(UART3, &COMx_InitStructure);		//初始化串口2 UART1,UART2,UART3,UART4
	NVIC_UART3_Init(ENABLE,Priority_2);		//中断使能, ENABLE/DISABLE; 优先级(低到高) Priority_0,Priority_1,Priority_2,Priority_3
	UART3_SW(UART3_SW_P00_P01);		//UART2_SW_P10_P11,UART2_SW_P46_P47
	
//串口4SBUS
	COMx_InitStructure.UART_Mode      = UART_8bit_BRTx;	//模式, UART_ShiftRight,UART_8bit_BRTx,UART_9bit,UART_9bit_BRTx
	COMx_InitStructure.UART_BRT_Use   = BRT_Timer4;			//选择波特率发生器, BRT_Timer3, BRT_Timer2 (注意: 串口2固定使用BRT_Timer2)
	COMx_InitStructure.UART_BaudRate  = 100000ul;//串口
	COMx_InitStructure.UART_RxEnable  = ENABLE;				//接收允许,   ENABLE或DISABLE
	UART_Configuration(UART4, &COMx_InitStructure);		//初始化串口2 UART1,UART2,UART3,UART4
	NVIC_UART4_Init(ENABLE,Priority_2);		//中断使能, ENABLE/DISABLE; 优先级(低到高) Priority_0,Priority_1,Priority_2,Priority_3
	UART4_SW(UART4_SW_P02_P03);		//UART2_SW_P10_P11,UART2_SW_P46_P47	
}
/****************  I2C初始化函数 *****************/
void	I2C_config(void)
{
  I2C_InitTypeDef		I2C_InitStructure;

	I2C_InitStructure.I2C_Mode      = I2C_Mode_Master;	//主从选择   I2C_Mode_Master, I2C_Mode_Slave
	I2C_InitStructure.I2C_Enable    = ENABLE;						//I2C功能使能,   ENABLE, DISABLE
	I2C_InitStructure.I2C_MS_WDTA   = DISABLE;					//主机使能自动发送,  ENABLE, DISABLE
	I2C_InitStructure.I2C_Speed     = 20;								//总线速度=Fosc/2/(Speed*2+4),      0~63
	I2C_Init(&I2C_InitStructure);
	NVIC_I2C_Init(I2C_Mode_Master,DISABLE,Priority_0);		//主从模式, I2C_Mode_Master, I2C_Mode_Slave; 中断使能, ENABLE/DISABLE; 优先级(低到高) Priority_0,Priority_1,Priority_2,Priority_3
	I2C_SW(I2C_P14_P15);					//I2C_P14_P15,I2C_P24_P25,I2C_P76_P77,I2C_P33_P32
}
/************************ 定时器配置 ****************************/
void	Timer_config(void)
{

	TIM_InitTypeDef		TIM_InitStructure;						//结构定义
	
	
	TIM_InitStructure.TIM_Mode      = TIM_16BitAutoReload;	//指定工作模式,   TIM_16BitAutoReload,TIM_16Bit,TIM_8BitAutoReload,TIM_16BitAutoReloadNoMask
	TIM_InitStructure.TIM_ClkSource = TIM_CLOCK_12T;		//指定时钟源,     TIM_CLOCK_1T,TIM_CLOCK_12T,TIM_CLOCK_Ext
	TIM_InitStructure.TIM_ClkOut    = DISABLE;				//是否输出高速脉冲, ENABLE或DISABLE
	TIM_InitStructure.TIM_Value     = (u16)(65536UL - (MAIN_Fosc /12/ 100UL));		//中断频率, 100次/秒
	TIM_InitStructure.TIM_Run       = DISABLE;					//是否初始化后启动定时器, ENABLE或DISABLE
	Timer_Inilize(Timer0,&TIM_InitStructure);					//初始化Timer0	  Timer0,Timer1,Timer2,Timer3,Timer4
	NVIC_Timer0_Init(ENABLE,Priority_2);		//中断使能, ENABLE/DISABLE; 优先级(低到高) Priority_0,Priority_1,Priority_2,Priority_3
	
	TIM_InitStructure.TIM_Value     = (u16)(65536UL - (MAIN_Fosc /12/ 1000UL));		//中断频率, 1000次/秒
	TIM_InitStructure.TIM_ClkSource = TIM_CLOCK_12T;		//指定时钟源,     TIM_CLOCK_1T,TIM_CLOCK_12T,TIM_CLOCK_Ext
	TIM_InitStructure.TIM_Run       = ENABLE;					//是否初始化后启动定时器, ENABLE或DISABLE
	Timer_Inilize(Timer1,&TIM_InitStructure);					//初始化Timer0	  Timer0,Timer1,Timer2,Timer3,Timer4
	NVIC_Timer1_Init(ENABLE,Priority_0);		//中断使能, ENABLE/DISABLE; 优先级(低到高) Priority_0,Priority_1,Priority_2,Priority_3	
}
/******************** DMA 配置 ********************/
void	DMA_config(void)
{
//DAM串口
	  DMA_UART_InitTypeDef		DMA_UART_InitStructure;		//结构定义
	//MDA串口2初始化
	  DMA_UART_InitStructure.DMA_TX_Length = 19;				//DMA传输总字节数  	(0~65535) + 1
	  DMA_UART_InitStructure.DMA_TX_Buffer = (u16)Dma_UART2_Buffer;	//发送数据存储地址
	  DMA_UART_InitStructure.DMA_RX_Length = 19;				//DMA传输总字节数  	(0~65535) + 1
	  DMA_UART_InitStructure.DMA_RX_Buffer = (u16)Dma_UART2_Buffer;	//接收数据存储地址
	  DMA_UART_InitStructure.DMA_TX_Enable = ENABLE;		//DMA使能  	ENABLE,DISABLE
	  DMA_UART_InitStructure.DMA_RX_Enable = DISABLE;		//DMA使能  	ENABLE,DISABLE
	  DMA_UART_Inilize(UART2, &DMA_UART_InitStructure);	//初始化
	  NVIC_DMA_UART2_Tx_Init(ENABLE,Priority_0,Priority_0);		//中断使能, ENABLE/DISABLE; 优先级(低到高) Priority_0~Priority_3; 总线优先级(低到高) Priority_0~Priority_3
	  NVIC_DMA_UART2_Rx_Init(DISABLE,Priority_0,Priority_0);		//中断使能, ENABLE/DISABLE; 优先级(低到高) Priority_0~Priority_3; 总线优先级(低到高) Priority_0~Priority_3
	  DMA_UR2R_CLRFIFO();		//清空 DMA FIFO
 
}