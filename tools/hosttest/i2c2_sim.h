/* i2c2_sim.h -- 20007 host model of the PIC24 I2C2 master (SFR level) with
 * a MAX6615 fan controller at 0x18 and an SBS battery gauge at 0x0B on the
 * bus.  Used by test_i2c2.c for both the 20007 job engine (through the
 * i2c2_hal_*() functions) and the 20006 I2C2Update() (through the SFR
 * names, extracted from the baseline source). */
#ifndef I2C2_SIM_H
#define I2C2_SIM_H
#include <stdint.h>

typedef struct { unsigned SEN:1, RSEN:1, PEN:1, RCEN:1, ACKEN:1, ACKDT:1, I2CEN:1; } sim_con_t;
typedef struct { unsigned TRSTAT:1, ACKSTAT:1, BCL:1, IWCOL:1, I2COV:1; } sim_stat_t;
extern sim_con_t I2C2CONbits;
extern sim_stat_t I2C2STATbits;
extern uint16_t I2C2TRN;     /* 0xFFFF = empty; any byte written is sent at the next sim_step() */
extern uint16_t I2C2RCV;

/* devices and faults */
typedef struct {
  uint8_t reg[256];
  uint8_t ptr;
  int     present;           /* 0: NACKs its address */
  int     t1, t2;            /* temperatures, degC */
  int     writes_0b_zero;    /* runtime writes of 0 to 0x0B (after sim_mark_boot_done) */
  int     auto_ignores_0b;   /* variant: 0x0B writes in automatic mode are ignored */
  int     drop_writes;       /* 2.0.9: data bytes are ACKed but not stored (chip not ready) */
  int     read_const;        /* 2.0.9: >= 0: every register read returns this byte (read-back semantics differ) */
  int     v12;               /* 2.0.9: the fan has its +12 V (carrier board); 0 = tach stalled (0xFF) */
  int     tach_zero;         /* 2.0.9: tach not measuring: reg 0x18 reads 0x00 */
} sim_fan_t;
typedef struct {
  uint16_t soc;
  uint8_t  ptr;
  int present;
  int stuck_when_addressed;  /* holds SCL low after its address byte, until a bus clear */
  /* 2.0.9: battery and bus-clear behaviour */
  char     name[16];         /* SBS DeviceName (0x21), block read: length byte, then the characters */
  int      needs_rs;         /* a STOP after the command byte loses it: the read address is NACKed */
  int      refuses_rs;       /* a repeated START after the command byte loses it (needs STOP + START) */
  int      nack_next;        /* NACK this many address bytes first (gauge not ready) */
  int      cmd_pending, cmd_lost;
} sim_bat_t;

extern sim_fan_t sim_fan;
extern sim_bat_t sim_bat;
extern int sim_bus_stuck;       /* SCL held low by someone: nothing completes until cleared */
extern int sim_bus_stuck_permanent;
extern int sim_sda_low;         /* 2.0.9: SDA held low (slave mid-byte): START refused until a bus clear */
extern int sim_sda_low_permanent;
extern int sim_restarts;        /* 2.0.9: repeated STARTs seen */
extern int sim_collision_once;  /* next START loses arbitration (BCL) */
extern int sim_recoveries;
extern int sim_txn_to[128];     /* address bytes seen per 7-bit address */
extern int sim_reads_ptrless;   /* reads of 0x18 without a register pointer written since START */

void    sim_reset(void);
void    sim_step(void);          /* the peripheral advances; call between polls */
void    sim_mark_boot_done(void);
uint8_t sim_fan_auto(void);      /* chip in automatic mode */
uint8_t sim_fan_applied(void);   /* duty the chip drives now */
uint8_t sim_profile(int t);      /* FANCtrlIni profile */
#endif
