/* 20007 host test: what the extracted current / ramp code needs */
#include <stdint.h>
#include <stdlib.h>
#define XbeeTest
#define SampleLength 4
#define ShiftBits 2
#define LMotor 0
#define RMotor 1
#define Flipper 2
#define True 1
#define False 0
#define HIGH_SPEED 0
#define DECEL_AFTER_HIGH_SPEED 1
#define FWP_OL_RAMP 23
#define FWP_FLIP_RAMP 46   /* 2.0.9 */
extern uint16_t ol_flip_zero_first;   /* 2.0.9 */
extern uint8_t control_current_div;
extern long MotorCurrentAD[3][SampleLength], RealTimeCurrent[3], Current4Control[3][8], ControlCurrent[3], TotalCurrent;
extern int Current4ControlPointer[3], CurrentFBTimerExpired, CurrentFBTimerEnabled, OverCurrent;
extern int16_t Xbee_MOTOR_VELOCITY[3], Robot_Motor_TargetSpeedUSB[3];
extern volatile uint16_t ol_ramp_ms;
extern int state, REG_MOTOR_SLOW_SPEED, Xbee_Low_Speed_mode;
uint16_t fwp_get(uint8_t id);
int flipper_apply_min_effort(int e);
void GetCurrent(int Channel);
void GetControlCurrent(int Channel);
void current_fb_block(void);
int speed_control_loop(unsigned char i, int desired_speed, int step);
void high_speed_case(void);
