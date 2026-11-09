#include "motor.h"

sbit left=P1^0;
sbit right=P1^3;
sbit steering_servo=P1^7;

#define MOTOR_SERVO_PERIOD_TICKS  18432U   /* 20.00ms */

#define MOTOR_PULSE_MIN_TICKS     1198U    /* 1.300ms 全速 */
#define MOTOR_PULSE_MAX_TICKS     1566U    /* 1.700ms 全速 */
#define MOTOR_LEFT_NEUTRAL_TICKS  1382U    /* 1.500ms 停止 */
#define MOTOR_RIGHT_NEUTRAL_TICKS 1382U    /* 1.500ms 停止 */

extern volatile unsigned int servo_pulse_ticks;

unsigned int speedleft=MOTOR_LEFT_NEUTRAL_TICKS,speedright=MOTOR_RIGHT_NEUTRAL_TICKS;
int Rv=Rv_zero,Lv=Lv_zero;
int ctrl_flag=0;

static unsigned int left_pulse_ticks=MOTOR_LEFT_NEUTRAL_TICKS;
static unsigned int right_pulse_ticks=MOTOR_RIGHT_NEUTRAL_TICKS;
static unsigned int steering_pulse_ticks=1382U;   /* 1.5ms，上电先停在中位 */
static unsigned int frame_elapsed_ticks=0;
static unsigned int timer_interval_ticks=1U;
static unsigned char timer_phase=0;

static void Timer0LoadTicks(unsigned int ticks)
{
    unsigned int reload;

    if(ticks==0U)
        ticks=1U;
    timer_interval_ticks=ticks;
    reload=(unsigned int)(0x10000UL-ticks);
    TH0=(unsigned char)(reload>>8);
    TL0=(unsigned char)reload;
}

static unsigned int MotorClampPulse(int pulse)
{
    if(pulse<(int)MOTOR_PULSE_MIN_TICKS)
        return MOTOR_PULSE_MIN_TICKS;
    if(pulse>(int)MOTOR_PULSE_MAX_TICKS)
        return MOTOR_PULSE_MAX_TICKS;
    return (unsigned int)pulse;
}

static unsigned int MotorNextEdgeTicks(void)
{
    unsigned int next=MOTOR_SERVO_PERIOD_TICKS;

    if(left_pulse_ticks>frame_elapsed_ticks && left_pulse_ticks<next)
        next=left_pulse_ticks;
    if(right_pulse_ticks>frame_elapsed_ticks && right_pulse_ticks<next)
        next=right_pulse_ticks;
    if(steering_pulse_ticks>frame_elapsed_ticks && steering_pulse_ticks<next)
        next=steering_pulse_ticks;
    return next;
}

static void MotorStartPulseFrame(void)
{
    unsigned int next;

    if(Current_mode==Stop)
    {
        speedleft=MOTOR_LEFT_NEUTRAL_TICKS;
        speedright=MOTOR_RIGHT_NEUTRAL_TICKS;
    }
    else
    {
        /* 左右轮镜像安装：同一脉宽下两轮转向相反。
         * Lv/Rv 定义为“左/右轮向前速度”，故右轮取反。
         * 若实车前进时反向跑，把这里右轮的减号改成加号。 */
        speedleft=(unsigned int)((int)MOTOR_LEFT_NEUTRAL_TICKS+Lv);
        speedright=(unsigned int)((int)MOTOR_RIGHT_NEUTRAL_TICKS-Rv);
    }
    left_pulse_ticks=MotorClampPulse((int)speedleft);
    right_pulse_ticks=MotorClampPulse((int)speedright);
    steering_pulse_ticks=servo_pulse_ticks;

    left=1;
    right=1;
    steering_servo=1;
    frame_elapsed_ticks=0;
    timer_phase=1;
    next=MotorNextEdgeTicks();
    Timer0LoadTicks(next);
}

void InitTimer0(void)
{
    TR0=0;
    TMOD=(TMOD&0xF0)|0x01;
    left=0;
    right=0;
    steering_servo=0;
    frame_elapsed_ticks=0;
    timer_phase=0;
    TF0=0;
    Timer0LoadTicks(1U);
    PT0=1;      /* Timer0 high priority: never let the UART ISR delay a pulse edge */
    ET0=1;
    EA=1;
    TR0=1;
}

void Timer0SharedInterrupt(void) interrupt 1
{
    unsigned int next;

    TF0=0;
    if(timer_phase==0)
    {
        MotorStartPulseFrame();
        return;
    }

    frame_elapsed_ticks+=timer_interval_ticks;
    if(timer_phase==1)
    {
        if(frame_elapsed_ticks>=left_pulse_ticks)
            left=0;
        if(frame_elapsed_ticks>=right_pulse_ticks)
            right=0;
        if(frame_elapsed_ticks>=steering_pulse_ticks)
            steering_servo=0;

        next=MotorNextEdgeTicks();
        if(next<MOTOR_SERVO_PERIOD_TICKS)
        {
            Timer0LoadTicks(next-frame_elapsed_ticks);
        }
        else
        {
            timer_phase=2;
            Timer0LoadTicks(MOTOR_SERVO_PERIOD_TICKS-frame_elapsed_ticks);
        }
        return;
    }

    ctrl_flag+=8;
    if(ctrl_flag>=100)
    {
        Rv=Rv_zero;
        Lv=Lv_zero;
    }

    MotorStartPulseFrame();
}
