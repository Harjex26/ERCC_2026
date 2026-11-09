#include "uart.h"
#include "motor.h"
#include "servo.h"
#include "delay.h"

void main()
{
	Uart_Init();
	Servo_Timer0_Init();
	LED=1;
	while(1)
	{	

	}
}

