/*
 * i2c_boot.h -- 20009: bounded, blocking I2C/SMBus transactions for
 * boot time (docs/fan-and-i2c2.md).
 *
 * Replaces readI2C2_Block()/readI2C3_Block() (stdfunctions.c) in
 * handle_power_bus(): those wait on the plib IdleI2Cx()/MasterReadI2Cx()
 * busy loops without a deadline, so a held bus at power-up could run into
 * the watchdog (the likely cause of a WDT reset seen on a test robot), and
 * they never report a NACK.
 *
 * Every bus phase polls at most IB_PHASE_POLLS times (bus->poll between
 * polls: ~10 us + ClrWdt on the board, a bus-model step on the host).  On a
 * timeout or a collision the transaction is abandoned with a bus clear; on a
 * NACK with a STOP.  START is only issued with both lines high.
 *
 * The bus is reached through an ib_bus_t of function pointers, so the same
 * code serves I2C2 (battery A, fan chip) and I2C3 (battery B) on the board
 * (device_robot_motor_i2c.c: ib_bus2, ib_bus3) and the bus model on the host
 * (tools/hosttest/i2c2_sim.c).
 */
#ifndef I2C_BOOT_H
#define I2C_BOOT_H
#include <stdint.h>

/* SMBus input levels (CON.SMEN) on I2C2 and I2C3, as the upstream rewrite
 * (PowerBoard/src/i2clib.c i2c_enable).  0 = the 20008 I2C levels. */
#ifndef I2C_SMBUS_LEVELS
#define I2C_SMBUS_LEVELS 1
#endif

#define IB_PHASE_POLLS  4000u   /* ~40 ms with the board's ~10 us poll (SMBus tTIMEOUT is 25..35 ms) */

/* results */
#define IB_OK       0u
#define IB_NACK     1u   /* address or command byte not acknowledged */
#define IB_TIMEOUT  2u   /* a phase did not complete: bus cleared */
#define IB_COLL     3u   /* collision (lost arbitration): bus cleared */
#define IB_LINES    4u   /* a line stayed low before START: bus cleared */
#define IB_NOTRUN   7u

typedef struct {
  uint8_t (*idle)(void);
  uint8_t (*sen_busy)(void);
  uint8_t (*rsen_busy)(void);
  uint8_t (*pen_busy)(void);
  uint8_t (*rcen_busy)(void);
  uint8_t (*acken_busy)(void);
  uint8_t (*tx_busy)(void);
  uint8_t (*nack)(void);
  uint8_t (*collision)(void);   /* BCL or IWCOL; clears them */
  void    (*start)(void);
  void    (*restart)(void);
  void    (*stop)(void);
  void    (*tx)(uint8_t b);
  void    (*rcen)(void);
  uint8_t (*rx)(void);
  void    (*ack)(uint8_t nack);
  uint8_t (*recover)(void);     /* bus clear; I2C2J_REC_* */
  uint8_t (*lines)(void);       /* bit 0 SDA high, bit 1 SCL high */
  void    (*poll)(void);
} ib_bus_t;

extern const ib_bus_t ib_bus2, ib_bus3;   /* the board's I2C2 and I2C3 (device_robot_motor_i2c.c) */

/* SMBus Block Read as readI2Cx_Block(): command byte, repeated START, nbytes
 * bytes (the first is the gauge's length byte), ACK each but the last, NACK,
 * STOP.  raw[0..nbytes-1] gets the bytes; on failure the unread bytes are 'e'
 * (as the old routine).  Returns IB_*. */
uint8_t ib_read_block(const ib_bus_t *bus, uint8_t addr, uint8_t cmd, uint8_t nbytes, uint8_t *raw);

/* ---- handle_power_bus() bookkeeping (reg 109, regs 111..129) ---- */
#define PB_PATH_NONE      0u   /* handle_power_bus not run yet */
#define PB_PATH_ALREADY   1u   /* power bus already on (bootloader) */
#define PB_PATH_WARM      2u   /* not POR/EXTR: switched straight on */
#define PB_PATH_BB2590    3u   /* old method */
#define PB_PATH_BT70791B  4u   /* new method */
#define PB_PATH_BT70791C  5u   /* new method */
#define PB_PATH_ROBOTEX   6u   /* old method */
#define PB_PATH_UNKNOWN   7u   /* hybrid method */

typedef struct {
  uint8_t path;          /* PB_PATH_* */
  uint8_t matched;       /* bit 0 bus A (I2C2) matched, bit 1 bus B (I2C3) */
  uint8_t tries;         /* name read rounds used, 1..3 */
  uint8_t st[2];         /* IB_* of the last read on A / B */
  uint8_t raw[2][10];    /* the last bytes read on A / B (raw[x][0] = length byte) */
} pb_diag_t;
extern pb_diag_t pb_diag;
uint16_t pb_diag_register(uint8_t reg, uint8_t *handled);   /* regs 109, 111..129 */

#endif
