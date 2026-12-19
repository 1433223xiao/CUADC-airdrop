
/* Task09 任务09文件        */
/*---------------------------------------------------------------------*/

#include	"Task09.h"
#include	"SYS_config.h"
#include	"SYS_Data.h"

//P3.2口按键复位所需变量
bit Key_Flag;
u16 Key_cnt;
/*///////////////任务9：/////////
功能:USB下载检测
运行时间间隔：  25   ms
       频率 ：     HZ
时间轴偏移  ：     ms
*//////////////////////////////
void TASK_09(void)
{
	KeyResetScan();
}
//========================================================================
// 函数: void KeyResetScan(void)
// 描述: P3.2口按键长按1秒触发软件复位，进入USB下载模式。
// 参数: none.
// 返回: none.
// 版本: VER1.0
// 日期: 2022-6-11
// 备注: 
//========================================================================
void KeyResetScan(void)
{
    if(!P32)
    {
        if(!Key_Flag)
        {
            Key_cnt++;
            if(Key_cnt >= 20)		//连续2000ms有效按键检测
            {
                Key_Flag = 1;		//设置按键状态，防止重复触发

                USBCON = 0x00;      //清除USB设置
                USBCLK = 0x00;
                IRC48MCR = 0x00;
                
                delay_ms(10);
                IAP_CONTR = 0x60;   //触发软件复位，从ISP开始执行
                while (1);
            }
        }
    }
    else
    {
        Key_cnt = 0;
        Key_Flag = 0;
    }
}
