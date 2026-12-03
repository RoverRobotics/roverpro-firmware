#include "p24FJ256GB106.h"
#include "stdhdr.h"
#include "device_robot_motor.h"
#include "debug_uart.h"
#include "device_robot_motor_i2c.h"
#include "i2c2_jobs.h"   // 20007
#include "fw_params.h"   // 20007
#include <stdlib.h>

int CheckI2C2Idle();
int CheckI2C3Idle();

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
  motion_min = (uint8_t)fwp_get(FWP_FAN_MOTION_MIN);
  if (fan_motion_on && floor < motion_min) floor = motion_min;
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
      if (fan_motion_on) v |= 0x40u;
      if (i2c2j.chip_mode == I2C2J_CHIP_MANUAL) v |= (uint16_t)(i2c2j.manual_duty >> 1) << 8;
      return v;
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
void i2c2_hal_recover(void)
{
  unsigned char k;
  I2C2CONbits.I2CEN = 0;
  _LATF4 = 0;
  _LATF5 = 0;
  _TRISF4 = 1;                      // SDA released
  _TRISF5 = 1;                      // SCL released
  i2c2_bus_delay();
  for (k = 0; k < 9 && !PORTFbits.RF4; k++)
  {
    _TRISF5 = 0;                    // SCL low
    i2c2_bus_delay();
    _TRISF5 = 1;                    // SCL released
    i2c2_bus_delay();
  }
  _TRISF4 = 0;                      // SDA low while SCL high ...
  i2c2_bus_delay();
  _TRISF4 = 1;                      // ... then released: STOP
  i2c2_bus_delay();
  I2C2CON = 0;
  I2C2STAT = 0;
  I2C2BRG = 0xff;
  I2C2CONbits.I2CEN = 1;
}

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
  I2C3CONbits.I2CEN = 1;
 
}
