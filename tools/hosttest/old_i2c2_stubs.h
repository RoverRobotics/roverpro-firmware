/* 20007 host test: what the extracted 20006 I2C2Update() needs */
#include <stdint.h>
#include <stdlib.h>
#include "i2c2_sim.h"
#define True 1
#define False 0
#define FANCtrlAddressW 0b00110000
#define FANCtrlAddressR 0b00110001
#define BATTERY_ADDRESS 0x0b
typedef struct { int16_t left, right, board; } TMP_3EL_16BI;
extern TMP_3EL_16BI REG_MOTOR_TEMP, REG_MOTOR_TEMP_STATUS;
extern int16_t REG_ROBOT_REL_SOC_A;
extern int I2C2XmitReset, I2C2TimerExpired;
extern uint8_t Xbee_SIDE_FAN_SPEED, Xbee_SIDE_FAN_NEW;
extern int16_t Xbee_MOTOR_VELOCITY[3];
int CheckI2C2Idle(void);
void I2C2Update(void);
