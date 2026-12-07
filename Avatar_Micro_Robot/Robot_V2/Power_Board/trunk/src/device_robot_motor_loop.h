#ifndef DEVICE_ROBOT_MOTOR_LOOP_H
#define DEVICE_ROBOT_MOTOR_LOOP_H

#include <stdint.h>

void handle_closed_loop_control(unsigned int OverCurrent);
void closed_loop_control_init(void);
int return_closed_loop_control_effort(unsigned char motor);
void set_desired_velocities(int left, int right, int flipper);

/* 20004 */
void closed_loop_apply_params(void);
void closed_loop_set_mode(uint8_t state);
uint8_t closed_loop_take_fresh(void);
void closed_loop_comms_lost(void);
void closed_loop_comms_ok(void);
int flipper_apply_min_effort(int effort);
void closed_loop_note_voltage(unsigned int a, unsigned int b);
uint16_t fw_capabilities(void);
uint16_t closed_loop_register(uint8_t reg);
int closed_loop_thermal_limit(int duty);   /* 20009: thermal derate, battery soft limit and low-voltage derate */
/* 20009 */
uint8_t closed_loop_schedule(uint8_t tick_due);              /* 1 = run handle_closed_loop_control now */
void    closed_loop_hook_frame(uint8_t cmd, uint8_t val, int motors_neutral);   /* UART RX ISR */
void    closed_loop_hook_tick_ms(void);                      /* main loop, 1 kHz */
uint8_t closed_loop_hook_take(void);                         /* 1 kHz battery check: inject a trip */
void    closed_loop_note_oc_counter(int counter);            /* 1 kHz battery check */
/* 20007 */
void closed_loop_note_bat_current(unsigned int a, unsigned int b);
void closed_loop_note_bat_oc(unsigned int a, unsigned int b, uint16_t trip_level);

/* 20007: regs 116..122 report ERPM >> CL_SPEED_TEL_SHIFT (reg 245), so the
 * full speed range fits int16 (+-131 068 ERPM = 9.3 m/s; 1 count = 4 ERPM
 * = 0.28 mm/s).  The controller itself works in float ERPM. */
#define CL_SPEED_TEL_SHIFT  2u
#define CL_SPEED_TEL_K      0.25f

/* reg 110 DRIVE_MODE = USBInput() state */
#define CL_MODE_OPEN_LOOP       0
#define CL_MODE_DECEL_AFTER_OL  1
#define CL_MODE_CLOSED_LOOP     2
#define CL_MODE_DECEL_AFTER_CL  3

/* regs 112 (live) / 114 (sticky since closed-loop entry) LOOP_FAULTS */
#define CL_FAULT_TACH_L          0x0001u  /* +1 = right side for the per-side bits */
#define CL_FAULT_TACH_R          0x0002u
#define CL_FAULT_ILIM_L          0x0004u
#define CL_FAULT_ILIM_R          0x0008u
#define CL_FAULT_SAT_L           0x0010u
#define CL_FAULT_SAT_R           0x0020u
#define CL_FAULT_MEAS_L          0x0040u
#define CL_FAULT_MEAS_R          0x0080u
#define CL_FAULT_BAT_OC          0x0100u
#define CL_FAULT_LOWV            0x0200u
#define CL_FAULT_OVERRUN         0x0400u
#define CL_FAULT_PARAM_FALLBACK  0x0800u
#define CL_FAULT_COMMS           0x1000u
#define CL_FAULT_CL_ACTIVE       0x2000u
#define CL_FAULT_OC_LATCH        0x4000u  /* 20007: repeated battery trips, effort held 0 until the command is 0 */

#define MAX_NUM_CONTROLLERS   8

#endif
