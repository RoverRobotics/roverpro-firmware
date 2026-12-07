/* 20007 host test: what the extracted battery-current check needs */
#include <stdint.h>
#define BATProtectionON
#define SampleLength 4
#define ShiftBits 2
#define LMotor 0
#define RMotor 1
#define Flipper 2
#define True 1
#define False 0
#define Cell_A 0
#define Cell_B 1
#define Cell_ON 1
#define FWP_BAT_OC_TRIP 18
extern int Cell_A_Current[SampleLength], Cell_B_Current[SampleLength];
extern int REG_PWR_A_CURRENT, REG_PWR_B_CURRENT, OverCurrent;
extern int BATVolCheckingTimerExpired, BATRecoveryTimerExpired, BATRecoveryTimerCount, BATRecoveryTimerEnabled;
uint16_t fwp_get(uint8_t id);
void PWM1Duty(int d); void PWM2Duty(int d); void PWM3Duty(int d);
void ProtectHB(int ch); void Cell_Ctrl(int ch, int st);
void closed_loop_note_bat_current(unsigned int a, unsigned int b);
void closed_loop_note_bat_oc(unsigned int a, unsigned int b, uint16_t trip_level);
void bat_check_block(void);
/* 2.0.9: test-hook injection and the OC counter trace (unused by older trees) */
uint8_t closed_loop_hook_take(void);
void closed_loop_note_oc_counter(int counter);
