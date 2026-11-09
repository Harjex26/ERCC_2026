#include "uart.h"
#include "motor.h"
#include "delay.h"
#include "servo.h"

unsigned char Current_mode=Stop;
extern int ctrl_flag;

void Uart_Init()  //定时器1作为波特率发生器
{
	PCON &= 0x7F;  // 波特率不倍速（SMOD=0）
	SCON = 0x50;   // 8位数据，1位停止位，可变波特率（方式1）
	TMOD &= 0x0F;  // 清除定时器1模式位
	TMOD |= 0x20;  // 定时器1工作在模式2（8位自动重装）
	TL1 = 0xFD;    // 9600波特率初值（11.0592MHz晶振）
	TH1 = 0xFD;    // 定时器1重装值（与初值相同）
	ET1 = 0;       // 禁止定时器1中断（无需中断，仅用于波特率发生器）
	TR1 = 1;       // 启动定时器1
	EA = 1;        // 开放总中断
	ES = 1;        // 开放串口中断
}
void Usart() interrupt 4
{
	unsigned char receiveData;
	receiveData=SBUF;
	RI = 0;

	// 只有行驶指令才允许动行驶状态：喂驱动看门狗 + 重写 Lv/Rv。
	// 舵机指令和其它任何字节（回车换行、包头等）都直接返回，
	// 否则停车后按一下舵机键，会按 Current_mode 把上一档速度再走一遍。
	switch(receiveData)
	{
		case 'W':
			Current_mode=Go;
			TR0 = 1;
			LED = 0;
			break;
		case 'A':
			Current_mode=Left;
			TR0 = 1;
			LED = 0;
			break;
		case 'S':
			Current_mode = Back;
			TR0 = 1;
			LED = 0;
			break;
		case 'D':
			Current_mode=Right;
			TR0 = 1;
			LED = 0;
			break;
		case 'O':
			Current_mode=Stop;
			LED = 1;
			break;
		case 'E':
			Current_mode=Stop;
			Servo_SetAngle(200U);
			return;
		case 'F':
			Current_mode=Stop;
			Servo_SetAngle(SERVO_INITIAL_ANGLE);
			return;
		default:
			return;
	}

	ctrl_flag=0;
	switch(Current_mode)
	{
		case Stop: Lv=Lv_zero;Rv=Rv_zero;         		    					break;
		case Go:   Lv=MAX_SPEEDL*0.5;Rv=MAX_SPEEDR;     	    					break;
		case Back: Lv=-MAX_SPEEDL;Rv=-MAX_SPEEDR;		  				      break;
		case Right: Lv=MAX_SPEEDL;Rv=-MAX_SPEEDR;       			      break;
		case Left: Lv=-MAX_SPEEDL;Rv=MAX_SPEEDR;         				    break;
	}
//	delay_ms(50);
}
  
