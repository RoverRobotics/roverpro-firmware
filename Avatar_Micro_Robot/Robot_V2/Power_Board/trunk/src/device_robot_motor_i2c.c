#include "p24FJ256GB106.h"
#include "stdhdr.h"
#include "device_robot_motor.h"
#include "debug_uart.h"
#include "device_robot_motor_i2c.h"
#include "i2c2_jobs.h"   // 20007
#include "fw_params.h"   // 20007
#include "i2c_boot.h"    // 20009
#include "board_health.h" // 20009
#include "fan_boot.h"     // 20009: late burst
#include "boot_diag.h"    // 20009: BD_RCON_POR/BOR
#include <stdlib.h>

int CheckI2C2Idle();
int CheckI2C3Idle();

extern uint16_t boot_rcon;   // device_robot_motor.c, latched at reset

int I2C2XmitReset = 0;
int I2C3XmitReset = 0;

int I2C2TimerExpired = 0;
int I2C3TimerExpired = 0;

// 20007: I2C2 (fan controller 0x18, battery A 0x0B) runs as independent,
// time-bounded jobs (i2c2_jobs.c).  The 1.0.9..20006 step machine that was
// here never got past step 12 ("stop the module": StepNumber++ commented
// out): reg 20 kept the one byte read at step 11 without a register pointer
// (0x66 = 102 = the duty-step value FANCtrlIni wrote last to reg 0x13),
// reg 22 and reg 34 kept their init value 255, the fan write (step 49) sat
// in a comment block, and the main loop re-initialised the module every
// 25 ms with SDA2/SCL2 driven low.

// motion floor: parameter FAN_MOTION_MIN (id 31, default 120 = 50 %, 0 = off)
#define FAN_MOTION_HOLD_MS     5000u   // keep the floor this long after the tracks stop
#define FAN_MOTION_THRESHOLD   10      // |L| + |R| command, as the old step-49 rule

static uint16_t fan_motion_ms = 0;
static uint8_t  fan_motion_on = 0;
static uint8_t  fan_host_on = 0;

// 20009: the motion floor only while the robot is
// warm.  Heat test 2026-11-24: with the 50 % floor the board settled at
// 36.5-38.5 degC; the chip's own profile starts at FAN_T_START (40).  The floor
// now applies from FAN_T_START - BH_FAN_GATE_MARGIN_C (35 degC by default) on
// the hotter valid input, off again BH_FAN_GATE_HYST_C below that; with no
// valid temperature it always applies (fail safe).  The host floor (cmd 20) is
// not gated.  FAN_GATE_ENABLE 0 restores 20008 (floor whenever the tracks move).
#define FAN_GATE_ENABLE    1
static uint8_t  fan_gate_quiet = 0;

static void fan_gate_update(uint8_t t_start)
{
  uint8_t hot = 0, have = 0;
  if (i2c2j.cnt[I2C2J_JOB_TEMP1].valid && i2c2j.temp[0] <= I2C2J_FAN_T_VALID_MAX) { hot = i2c2j.temp[0]; have = 1; }
  if (i2c2j.cnt[I2C2J_JOB_TEMP2].valid && i2c2j.temp[1] <= I2C2J_FAN_T_VALID_MAX)
  {
    if (!have || i2c2j.temp[1] > hot) hot = i2c2j.temp[1];
    have = 1;
  }
  fan_gate_quiet = FAN_GATE_ENABLE ? bh_fan_gate(fan_gate_quiet, have, hot, t_start) : 0;
}

// called every main-loop pass
void I2C2Update(void)
{
  uint8_t host, floor, motion_min;

  // fan floor requests: host cmd 20 (held for Xbee_FanSpeedTimer after the
  // last frame, 0 releases) and tracks moving.  Both can only raise the fan.
  host = Xbee_SIDE_FAN_NEW ? Xbee_SIDE_FAN_SPEED : 0;
  fan_host_on = host != 0;
  if ((abs(Xbee_MOTOR_VELOCITY[0]) + abs(Xbee_MOTOR_VELOCITY[1])) > FAN_MOTION_THRESHOLD)
  {
    fan_motion_ms = i2c2j.ms;
    fan_motion_on = 1;
  }
  else if (fan_motion_on && (uint16_t)(i2c2j.ms - fan_motion_ms) >= FAN_MOTION_HOLD_MS)
  {
    fan_motion_on = 0;
  }
  floor = host;
  { // 20009: one late burst after a cold start (fan_boot.h), max()ed with cmd 20
    uint8_t late = fan_late_step(i2c2j.ms, (uint8_t)((boot_rcon & (BD_RCON_POR | BD_RCON_BOR)) != 0u));
    if (late > floor) floor = late;
  }
  motion_min = (uint8_t)fwp_get(FWP_FAN_MOTION_MIN);
  fan_gate_update((uint8_t)fwp_get(FWP_FAN_T_START));   // 20009
  if (fan_motion_on && !fan_gate_quiet && floor < motion_min) floor = motion_min;
  i2c2j_set_fan_floor(floor);
  // fan chip profile (ids 29/30); the job engine re-programs the chip if it differs
  i2c2j_set_profile((uint8_t)fwp_get(FWP_FAN_T_START), (uint8_t)fwp_get(FWP_FAN_T_FULL));

  i2c2j_poll();

  // regs 20/22: the fan controller's two temperature inputs (255 = no valid read)
  REG_MOTOR_TEMP.left = i2c2j.cnt[I2C2J_JOB_TEMP1].valid ? i2c2j.temp[0] : 255;
  REG_MOTOR_TEMP.right = i2c2j.cnt[I2C2J_JOB_TEMP2].valid ? i2c2j.temp[1] : 255;
  if (i2c2j.bat_a_new)
  {
    i2c2j.bat_a_new = 0;
    REG_ROBOT_REL_SOC_A = i2c2j.bat_a_soc;   // same decoding as the old steps 35-37
  }
}

// 20007: regs 201..221, odd so they never meet a parameter register (called by closed_loop_register)
uint16_t i2c2_register(uint8_t reg, uint8_t *handled)
{
  uint16_t v;
  *handled = 1;
  switch (reg)
  {
    case 201: return i2c2j_status();
    case 203: return i2c2j.done;
    case 205: return i2c2j_job_counts(I2C2J_JOB_TEMP1);
    case 207: return i2c2j_job_counts(I2C2J_JOB_TEMP2);
    case 209: return i2c2j_job_counts(I2C2J_JOB_FAN_DUTY);
    case 211: return i2c2j_job_counts(I2C2J_JOB_BAT_A);
    case 213: return i2c2j_job_counts(I2C2J_JOB_FAN_CTRL);
    case 215: return i2c2j.cnt[I2C2J_JOB_FAN_DUTY].valid ? i2c2j.duty_now : 0x00FFu;
    case 217: return i2c2j.cnt[I2C2J_JOB_TEMP1].valid ? i2c2j.temp[0] : 0x00FFu;
    case 219: return i2c2j.cnt[I2C2J_JOB_TEMP2].valid ? i2c2j.temp[1] : 0x00FFu;
    case 221:
      v = i2c2j_fan_status();
      if (fan_host_on) v |= 0x20u;
      if (fan_motion_on && !fan_gate_quiet) v |= 0x40u;
      if (fan_motion_on && fan_gate_quiet) v |= 0x80u;   // 20009: motion floor held off (robot cool)
      if (i2c2j.chip_mode == I2C2J_CHIP_MANUAL) v |= (uint16_t)(i2c2j.manual_duty >> 1) << 8;
      return v;
  }
  // 20009: I2C2 health, 15-bit totals
  switch (reg)
  {
    case 101: return i2c2j.recoveries;
    case 103: return i2c2j_bus_status();
    case 105: return i2c2j.err_total;
    case 107: return i2c2j.to_total;
  }
  *handled = 0;
  return 0x8000u;
}

// ---- I2C2 hardware access for i2c2_jobs.c ----
uint8_t i2c2_hal_idle(void)
{
  return !(I2C2CONbits.SEN || I2C2CONbits.RSEN || I2C2CONbits.PEN || I2C2CONbits.RCEN ||
           I2C2CONbits.ACKEN || I2C2STATbits.TRSTAT);
}
uint8_t i2c2_hal_sen_busy(void)   { return I2C2CONbits.SEN; }
uint8_t i2c2_hal_pen_busy(void)   { return I2C2CONbits.PEN; }
uint8_t i2c2_hal_rcen_busy(void)  { return I2C2CONbits.RCEN; }
uint8_t i2c2_hal_acken_busy(void) { return I2C2CONbits.ACKEN; }
uint8_t i2c2_hal_tx_busy(void)    { return I2C2STATbits.TRSTAT; }
uint8_t i2c2_hal_nack(void)       { return I2C2STATbits.ACKSTAT; }
uint8_t i2c2_hal_collision(void)
{
  uint8_t c = I2C2STATbits.BCL || I2C2STATbits.IWCOL;
  if (c)
  {
    I2C2STATbits.BCL = 0;
    I2C2STATbits.IWCOL = 0;
  }
  return c;
}
void i2c2_hal_start(void)        { I2C2CONbits.SEN = 1; }
void i2c2_hal_restart(void)      { I2C2CONbits.RSEN = 1; }      // 20009
uint8_t i2c2_hal_rsen_busy(void) { return I2C2CONbits.RSEN; }   // 20009
uint8_t i2c2_hal_lines(void)     // 20009: RF4 = SDA2, RF5 = SCL2 (PORT reads the pin with the module on)
{
  return (uint8_t)((PORTFbits.RF4 ? I2C2J_LINE_SDA : 0u) | (PORTFbits.RF5 ? I2C2J_LINE_SCL : 0u));
}
void i2c2_hal_stop(void)         { I2C2CONbits.PEN = 1; }
void i2c2_hal_tx(uint8_t b)      { I2C2TRN = b; }
void i2c2_hal_rcen(void)         { I2C2CONbits.RCEN = 1; }
uint8_t i2c2_hal_rx(void)
{
  I2C2STATbits.I2COV = 0;
  return (uint8_t)I2C2RCV;
}
void i2c2_hal_ack(uint8_t nack)
{
  I2C2CONbits.ACKDT = nack ? 1 : 0;
  I2C2CONbits.ACKEN = 1;
}

static void i2c2_bus_delay(void)   // ~10 us (half a clock at < 100 kHz)
{
  volatile unsigned int i;
  for (i = 0; i < 20; i++) ;
}

// After a timeout: module off, up to 9 clocks with SDA released so a slave
// stuck mid-byte lets go, a STOP, module on again (same BRG as I2C2Ini).
// Pins are released (inputs, open drain via TRIS) or pulled low, never
// driven high.  RF4 = SDA2, RF5 = SCL2.
// 20009: waits (bounded, ~2 ms) for SCL to be released before each
// clock, so a slave stretching the clock is not clocked over; returns
// I2C2J_REC_* (0 = both lines high at the end); the module comes back with
// SMBus input levels (I2C_SMBUS_LEVELS).
static uint8_t scl_wait_high(volatile uint16_t *port, uint16_t mask)
{
  uint8_t n;
  for (n = 0; n < 200u; n++)
  {
    if (*port & mask) return 1;
    i2c2_bus_delay();
  }
  return 0;
}

uint8_t i2c2_hal_recover(void)
{
  unsigned char k;
  uint8_t st = 0;
  I2C2CONbits.I2CEN = 0;
  _LATF4 = 0;
  _LATF5 = 0;
  _TRISF4 = 1;                      // SDA released
  _TRISF5 = 1;                      // SCL released
  i2c2_bus_delay();
  if (!scl_wait_high((volatile uint16_t *)&PORTF, 1u << 5)) st |= I2C2J_REC_SCL_LOW;
  for (k = 0; k < 9 && !PORTFbits.RF4 && !(st & I2C2J_REC_SCL_LOW); k++)
  {
    _TRISF5 = 0;                    // SCL low
    i2c2_bus_delay();
    _TRISF5 = 1;                    // SCL released
    i2c2_bus_delay();
    if (!scl_wait_high((volatile uint16_t *)&PORTF, 1u << 5)) st |= I2C2J_REC_SCL_LOW;
  }
  _TRISF4 = 0;                      // SDA low while SCL high ...
  i2c2_bus_delay();
  _TRISF4 = 1;                      // ... then released: STOP
  i2c2_bus_delay();
  if (!PORTFbits.RF4) st |= I2C2J_REC_SDA_LOW;
  if (!PORTFbits.RF5) st |= I2C2J_REC_SCL_LOW;
  I2C2CON = 0;
  I2C2STAT = 0;
  I2C2BRG = 0xff;
#if I2C_SMBUS_LEVELS
  I2C2CONbits.SMEN = 1;
#endif
  I2C2CONbits.I2CEN = 1;
  return st;
}

// ---- 20009: I2C3 (battery B gauge) access for the bounded boot reads (i2c_boot.c) ----
// RE6 = SCL3, RE7 = SDA3 (pin table of the board files).
static uint8_t i2c3_hal_idle(void)
{
  return !(I2C3CONbits.SEN || I2C3CONbits.RSEN || I2C3CONbits.PEN || I2C3CONbits.RCEN ||
           I2C3CONbits.ACKEN || I2C3STATbits.TRSTAT);
}
static uint8_t i2c3_hal_sen_busy(void)   { return I2C3CONbits.SEN; }
static uint8_t i2c3_hal_rsen_busy(void)  { return I2C3CONbits.RSEN; }
static uint8_t i2c3_hal_pen_busy(void)   { return I2C3CONbits.PEN; }
static uint8_t i2c3_hal_rcen_busy(void)  { return I2C3CONbits.RCEN; }
static uint8_t i2c3_hal_acken_busy(void) { return I2C3CONbits.ACKEN; }
static uint8_t i2c3_hal_tx_busy(void)    { return I2C3STATbits.TRSTAT; }
static uint8_t i2c3_hal_nack(void)       { return I2C3STATbits.ACKSTAT; }
static uint8_t i2c3_hal_collision(void)
{
  uint8_t c = I2C3STATbits.BCL || I2C3STATbits.IWCOL;
  if (c)
  {
    I2C3STATbits.BCL = 0;
    I2C3STATbits.IWCOL = 0;
  }
  return c;
}
static void i2c3_hal_start(void)        { I2C3CONbits.SEN = 1; }
static void i2c3_hal_restart(void)      { I2C3CONbits.RSEN = 1; }
static void i2c3_hal_stop(void)         { I2C3CONbits.PEN = 1; }
static void i2c3_hal_tx(uint8_t b)      { I2C3TRN = b; }
static void i2c3_hal_rcen(void)         { I2C3CONbits.RCEN = 1; }
static uint8_t i2c3_hal_rx(void)
{
  I2C3STATbits.I2COV = 0;
  return (uint8_t)I2C3RCV;
}
static void i2c3_hal_ack(uint8_t nack)
{
  I2C3CONbits.ACKDT = nack ? 1 : 0;
  I2C3CONbits.ACKEN = 1;
}
static uint8_t i2c3_hal_lines(void)
{
  return (uint8_t)((PORTEbits.RE7 ? I2C2J_LINE_SDA : 0u) | (PORTEbits.RE6 ? I2C2J_LINE_SCL : 0u));
}
static uint8_t i2c3_hal_recover(void)
{
  unsigned char k;
  uint8_t st = 0;
  I2C3CONbits.I2CEN = 0;
  _LATE6 = 0;
  _LATE7 = 0;
  _TRISE7 = 1;                      // SDA released
  _TRISE6 = 1;                      // SCL released
  i2c2_bus_delay();
  if (!scl_wait_high((volatile uint16_t *)&PORTE, 1u << 6)) st |= I2C2J_REC_SCL_LOW;
  for (k = 0; k < 9 && !PORTEbits.RE7 && !(st & I2C2J_REC_SCL_LOW); k++)
  {
    _TRISE6 = 0;
    i2c2_bus_delay();
    _TRISE6 = 1;
    i2c2_bus_delay();
    if (!scl_wait_high((volatile uint16_t *)&PORTE, 1u << 6)) st |= I2C2J_REC_SCL_LOW;
  }
  _TRISE7 = 0;
  i2c2_bus_delay();
  _TRISE7 = 1;
  i2c2_bus_delay();
  if (!PORTEbits.RE7) st |= I2C2J_REC_SDA_LOW;
  if (!PORTEbits.RE6) st |= I2C2J_REC_SCL_LOW;
  I2C3CON = 0;
  I2C3STAT = 0;
  I2C3BRG = 0xff;
#if I2C_SMBUS_LEVELS
  I2C3CONbits.SMEN = 1;
#endif
  I2C3CONbits.I2CEN = 1;
  return st;
}

static void ib_board_poll(void)          // between bounded polls: ~10 us, watchdog fed
{
  ClrWdt();
  i2c2_bus_delay();
}

const ib_bus_t ib_bus2 = {
  i2c2_hal_idle, i2c2_hal_sen_busy, i2c2_hal_rsen_busy, i2c2_hal_pen_busy, i2c2_hal_rcen_busy,
  i2c2_hal_acken_busy, i2c2_hal_tx_busy, i2c2_hal_nack, i2c2_hal_collision, i2c2_hal_start,
  i2c2_hal_restart, i2c2_hal_stop, i2c2_hal_tx, i2c2_hal_rcen, i2c2_hal_rx, i2c2_hal_ack,
  i2c2_hal_recover, i2c2_hal_lines, ib_board_poll
};
const ib_bus_t ib_bus3 = {
  i2c3_hal_idle, i2c3_hal_sen_busy, i2c3_hal_rsen_busy, i2c3_hal_pen_busy, i2c3_hal_rcen_busy,
  i2c3_hal_acken_busy, i2c3_hal_tx_busy, i2c3_hal_nack, i2c3_hal_collision, i2c3_hal_start,
  i2c3_hal_restart, i2c3_hal_stop, i2c3_hal_tx, i2c3_hal_rcen, i2c3_hal_rx, i2c3_hal_ack,
  i2c3_hal_recover, i2c3_hal_lines, ib_board_poll
};

void I2C3Update(void)
{

 	static int StepNumber=1; 
	static unsigned int a,b;
 	//static int TMPHigh,TMPLow;

 	if(I2C3XmitReset==True)
 	{
 		I2C3XmitReset=False;//clear the flag
 		StepNumber=1;//go to step 1, start from the beginning
 		//assume all the data is good

 	}
 	switch(StepNumber)
 	{
	 	case 1://make sure the module is idle
 			if(CheckI2C3Idle()==True)
 			{
 				StepNumber++;//run second step
 				I2C3CONbits.SEN=1;	// initiate Start on SDA and SCL pins
 			}
 		 	break;
 		case 2://wait until start is complete, then transmit data
 			if(I2C3CONbits.SEN==0)
 			{
 				StepNumber++;//run next step
 				I2C3TRN=BATTERY_ADDRESS<<1;//transmit data
 			}
 			break;
 		case 3://wait for transmit to complete
 			if(I2C3STATbits.IWCOL==1)//write collision occurs, go to the first step
 			{
				I2C3STATbits.IWCOL = 0;
 			 	//REG_MOTOR_TEMP_STATUS.left=0;
				//StepNumber = 0;
 			}
 			if(I2C3STATbits.TRSTAT==0)// wait for the transmitting to complete
 			{
 				StepNumber++;
 			}
 			break;
 		case 4://make sure the module is idle
 			if(CheckI2C3Idle()==True)//make sure the module is idle
 			{
 				StepNumber++;//run next step
 			}
 			break;
 		case 5://check ACK from slave
 			if(I2C3STATbits.ACKSTAT==1)//if no ACK, tell the data is bad
 			{
 				//REG_MOTOR_TEMP_STATUS.left=0;
 			}
 			StepNumber++;
 			break;
 		case 6://send data
 			I2C3TRN=0x0d;//transmit data
 			StepNumber++;
 			break;
 		case 7://wait for transmit to complete
 			if(I2C3STATbits.IWCOL==1)//write collision occurs, go to the first step
 			{
				I2C3STATbits.IWCOL = 0;
				//StepNumber = 0;
 			 	//REG_MOTOR_TEMP_STATUS.left==0;
 			}
 			if(I2C3STATbits.TRSTAT==0)// wait for the transmitting to complete
 			{
 				StepNumber++;
 			}
 			break;
 		case 8://make sure the module is idle
 			if(CheckI2C3Idle()==True)//make sure the module is idle
 			{
 				StepNumber++;//run next step
 				I2C3CONbits.SEN=1;	// initiate Start on SDA and SCL pins
 			}
 			break;
		case 9:
			 if(I2C3CONbits.SEN==0)
 			{
 				StepNumber++;//run next step
 				I2C3TRN=(BATTERY_ADDRESS<<1)+1;//transmit data
 			}
 			break;
 		case 10:
 			if(CheckI2C3Idle()==True)
 			{
 				StepNumber++;//run second step
 				I2C3CONbits.RCEN=1;//enable receive model
 			}
 			break;
 		case 11://wait until receive is completed
 			if(I2C3CONbits.RCEN==0)
 			{
 				StepNumber++;
 				I2C3STATbits.I2COV = 0;
 				a=I2C3RCV;
				I2C3CONbits.ACKDT = 0; //ACK
				I2C3CONbits.ACKEN = 1;
 			}
 			break;
		case 12:
		 	if(CheckI2C3Idle()==True)
 			{
 				StepNumber++;//run second step
 				I2C3CONbits.RCEN=1;//enable receive model
 			}
		break;
		case 13:
		 	if(I2C3CONbits.RCEN==0)
 			{
 				StepNumber++;
 				I2C3STATbits.I2COV = 0;
 				b=I2C3RCV;
				REG_ROBOT_REL_SOC_B = a  + (b<<8);
				I2C3CONbits.ACKDT = 1; //NACK
				I2C3CONbits.ACKEN = 1;
 			}
		break;		
 		case 14://stop the module
		 	if(CheckI2C3Idle()==True)
 			{
	 			I2C3CONbits.PEN=1;	// initiate Stop on SDA and SCL pins
	 			StepNumber++;
			}
 			break;
		case 15:
 			if(CheckI2C3Idle()==True)
 			{
 				StepNumber++;//run second step
 				//StepNumber=1;//cycle ends, go to the first step

 			}
		break;
	 	case 16://make sure the module is idle
 			if(CheckI2C3Idle()==True)
 			{
 				StepNumber++;//run second step
 				I2C3CONbits.SEN=1;	// initiate Start on SDA and SCL pins
 			}
 		 	break;
 		case 17://wait until start is complete, then transmit data
 			if(I2C3CONbits.SEN==0)
 			{
 				StepNumber++;//run next step
 				I2C3TRN=BATTERY_CHARGER_ADDRESS<<1;//transmit data
 			}
 			break;
 		case 18://wait for transmit to complete
 			if(I2C3STATbits.IWCOL==1)//write collision occurs, go to the first step
 			{
				I2C3STATbits.IWCOL = 0;
 			 	//REG_MOTOR_TEMP_STATUS.left=0;
				//StepNumber = 0;
 			}
 			if(I2C3STATbits.TRSTAT==0)// wait for the transmitting to complete
 			{
 				StepNumber++;
 			}
 			break;
 		case 19://make sure the module is idle
 			if(CheckI2C3Idle()==True)//make sure the module is idle
 			{
 				StepNumber++;//run next step
 			}
 			break;
 		case 20://check ACK from slave
 			if(I2C3STATbits.ACKSTAT==1)//if no ACK, tell the data is bad
 			{
 				//REG_MOTOR_TEMP_STATUS.left=0;
 			}
 			StepNumber++;
 			break;
 		case 21://send data
 			I2C3TRN=0xca;//transmit data
 			StepNumber++;
 			break;
 		case 22://wait for transmit to complete
 			if(I2C3STATbits.IWCOL==1)//write collision occurs, go to the first step
 			{
				I2C3STATbits.IWCOL = 0;
				//StepNumber = 0;
 			 	//REG_MOTOR_TEMP_STATUS.left==0;
 			}
 			if(I2C3STATbits.TRSTAT==0)// wait for the transmitting to complete
 			{
 				StepNumber++;
 			}
 			break;
 		case 23://make sure the module is idle
 			if(CheckI2C3Idle()==True)//make sure the module is idle
 			{
 				StepNumber++;//run next step
 				I2C3CONbits.SEN=1;	// initiate Start on SDA and SCL pins
 			}
 			break;
		case 24:
			 if(I2C3CONbits.SEN==0)
 			{
 				StepNumber++;//run next step
 				I2C3TRN=(BATTERY_CHARGER_ADDRESS<<1)+1;//transmit data
 			}
 			break;
 		case 25:
 			if(CheckI2C3Idle()==True)
 			{
 				StepNumber++;//run second step
 				I2C3CONbits.RCEN=1;//enable receive model
 			}
 			break;
 		case 26://wait until receive is completed
 			if(I2C3CONbits.RCEN==0)
 			{
 				StepNumber++;
 				I2C3STATbits.I2COV = 0;
 				a=I2C3RCV;
				I2C3CONbits.ACKDT = 0; //ACK
				I2C3CONbits.ACKEN = 1;
 			}
 			break;
		case 27:
		 	if(CheckI2C3Idle()==True)
 			{
 				StepNumber++;//run second step
 				I2C3CONbits.RCEN=1;//enable receive model
 			}
		break;
		case 28:
		 	if(I2C3CONbits.RCEN==0)
 			{
 				StepNumber++;
 				I2C3STATbits.I2COV = 0;
 				b=I2C3RCV;
				REG_MOTOR_CHARGER_STATE = a  + (b<<8);
        		//REG_MOTOR_CHARGER_STATE = b;
				I2C3CONbits.ACKDT = 1; //NACK
				I2C3CONbits.ACKEN = 1;
 			}
		break;		
 		case 29://stop the module
		 	if(CheckI2C3Idle()==True)
 			{
	 			I2C3CONbits.PEN=1;	// initiate Stop on SDA and SCL pins
	 			StepNumber++;
			}
 			break;
		case 30:
 			if(CheckI2C3Idle()==True)
 			{
 				StepNumber++;//run second step
 				//StepNumber=1;//cycle ends, go to the first step
 				I2C3TimerExpired=False;//reset the I2C2 update timer
 			}
		break;
    default:
      StepNumber = 1;
    break;

	} 

}

//*********************************************//
//I2C library
int CheckI2C2Idle()
{

 	if(I2C2CONbits.SEN||I2C2CONbits.PEN||I2C2CONbits.RCEN||I2C2CONbits.ACKEN||I2C2STATbits.TRSTAT)
 	{
 		return False;
 	}else
 	{
 		return True;
 	}
}

int CheckI2C3Idle()
{

 	if(I2C3CONbits.SEN||I2C3CONbits.PEN||I2C3CONbits.RCEN||I2C3CONbits.ACKEN||I2C3STATbits.TRSTAT)
 	{
 		return False;
 	}else
 	{
 		return True;
 	}
}

void re_init_i2c3(void)
{


  I2C3CON = 0;
  I2C3STAT = 0;
 
  _TRISE6 = 0;
  _TRISE7 = 0;
  _LATE6 = 0;
  _LATE7 = 0;

	//FCY should be 16M
	//I2C2BRG = FCY/100000-FCY/10000000-1;	//should be 157.4 (between 9D and 9E)
	I2C3BRG = 0xff;
#if I2C_SMBUS_LEVELS
  I2C3CONbits.SMEN = 1;   // 20009
#endif
  I2C3CONbits.I2CEN = 1;
 
}
