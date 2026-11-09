#include "servo.h"
#include "motor.h"

#define SERVO_MIN_TICKS  461U
#define SERVO_MAX_TICKS 2304U

#define SERVO_TICKS(angle) (SERVO_MIN_TICKS + \
	(unsigned int)(((unsigned long)(angle) * \
	(SERVO_MAX_TICKS - SERVO_MIN_TICKS)) / 270UL))

volatile unsigned int servo_pulse_ticks = SERVO_TICKS(SERVO_MIN_ANGLE);

void Servo_Timer0_Init(void)
{
	/* boot value MUST go through the clamp: 0.5ms would sit on the mechanical end stop */
	Servo_SetAngle(SERVO_INITIAL_ANGLE);
	InitTimer0();
}

void Servo_SetAngle(unsigned int angle)
{
	bit timer0_irq_enabled;

	if(angle < SERVO_MIN_ANGLE)
		angle = SERVO_MIN_ANGLE;
	if(angle > SERVO_MAX_ANGLE)
		angle = SERVO_MAX_ANGLE;

	timer0_irq_enabled = ET0;
	ET0 = 0;
	servo_pulse_ticks = SERVO_TICKS(angle);
	ET0 = timer0_irq_enabled;
}
