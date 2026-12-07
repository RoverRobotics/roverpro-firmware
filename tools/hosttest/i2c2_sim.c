/* i2c2_sim.c -- see i2c2_sim.h (20007 host test) */
#include <string.h>
#include "i2c2_sim.h"
#include "i2c2_jobs.h"

sim_con_t I2C2CONbits;
sim_stat_t I2C2STATbits;
uint16_t I2C2TRN = 0xFFFF;
uint16_t I2C2RCV = 0;

sim_fan_t sim_fan;
sim_bat_t sim_bat;
int sim_bus_stuck, sim_bus_stuck_permanent, sim_collision_once, sim_recoveries;
int sim_sda_low, sim_sda_low_permanent, sim_restarts;   /* 2.0.9 */
int sim_txn_to[128];
int sim_reads_ptrless;

enum { B_IDLE, B_ADDR, B_WRITE, B_READ };
static int bus, dev, first, rd_idx, ptr_set, boot_done;

void sim_reset(void)
{
  memset(&I2C2CONbits, 0, sizeof I2C2CONbits);
  memset(&I2C2STATbits, 0, sizeof I2C2STATbits);
  I2C2CONbits.I2CEN = 1;
  I2C2TRN = 0xFFFF; I2C2RCV = 0;
  memset(&sim_fan, 0, sizeof sim_fan);
  sim_fan.v12 = 1;                       /* fan powered unless a test says otherwise */
  memset(&sim_bat, 0, sizeof sim_bat);
  sim_fan.present = 1; sim_fan.t1 = 30; sim_fan.t2 = 28; sim_fan.read_const = -1;
  /* as FANCtrlIni leaves the chip: automatic, both inputs, 0x0B = 0, pointer at 0x13 = 0x66 */
  sim_fan.reg[0x07] = sim_fan.reg[0x08] = 120; sim_fan.reg[0x09] = sim_fan.reg[0x0A] = 240;
  sim_fan.reg[0x0F] = sim_fan.reg[0x10] = 40; sim_fan.reg[0x11] = 0x3C; sim_fan.reg[0x12] = 0x48;
  sim_fan.reg[0x13] = 0x66; sim_fan.ptr = 0x13;
  sim_bat.present = 1; sim_bat.soc = 92;
  sim_bus_stuck = sim_bus_stuck_permanent = sim_collision_once = sim_recoveries = 0;
  sim_sda_low = sim_sda_low_permanent = sim_restarts = 0;
  strcpy(sim_bat.name, "BT-70791CK");
  memset(sim_txn_to, 0, sizeof sim_txn_to);
  sim_reads_ptrless = 0;
  bus = B_IDLE; dev = 0; first = 0; rd_idx = 0; ptr_set = 0; boot_done = 0;
}

void sim_mark_boot_done(void) { boot_done = 1; }

/* automatic mode as programmed in the chip: start duty 120 at the start
 * temperature (0x0F / 0x10 per input), + 2 * step per degC (0x13 nibble), max 240 */
static uint8_t chip_profile(int t, uint8_t start, uint8_t step)
{
  int d;
  if (t < start) return 0;
  d = 120 + (t - start) * 2 * step;
  return (uint8_t)(d > 240 ? 240 : d);
}
uint8_t sim_profile(int t) { return chip_profile(t, sim_fan.reg[0x0F], sim_fan.reg[0x13] & 0x0F); }
static uint8_t sim_profile2(int t) { return chip_profile(t, sim_fan.reg[0x10], sim_fan.reg[0x13] >> 4); }
uint8_t sim_fan_auto(void) { return sim_fan.reg[0x11] != 0x00; }
uint8_t sim_fan_applied(void)
{
  uint8_t a, b;
  if (!sim_fan_auto()) return sim_fan.reg[0x0B] > 240 ? 240 : sim_fan.reg[0x0B];
  a = sim_profile(sim_fan.t1); b = sim_profile2(sim_fan.t2);
  return a > b ? a : b;
}

static uint8_t fan_read(void)
{
  uint8_t p = sim_fan.ptr;
  if (sim_fan.read_const >= 0) return (uint8_t)sim_fan.read_const;   /* 2.0.9 */
  if (p == 0x00) return (uint8_t)sim_fan.t1;
  if (p == 0x01) return (uint8_t)sim_fan.t2;
  if (p == 0x0D) return sim_fan_applied();
  if (p == 0x18) {                       /* 2.0.9: fan 1 tach (1.95 kHz cycles between pulses) */
    uint8_t d = sim_fan_applied();
    if (sim_fan.tach_zero) return 0x00;
    if (!sim_fan.v12 || d < 30) return 0xFF;            /* stalled / overflow */
    return (uint8_t)(20 + (240 - d) / 2);               /* full duty ~20 (~3000 rpm), slower at lower duty */
  }
  return sim_fan.reg[p];
}

void sim_step(void)
{
  if (sim_bus_stuck) return;                    /* SCL low: nothing completes */
  if (I2C2CONbits.SEN || I2C2CONbits.RSEN) {
    if (I2C2CONbits.RSEN) { sim_restarts++; if (sim_bat.cmd_pending && sim_bat.refuses_rs) sim_bat.cmd_lost = 1; }
    I2C2CONbits.SEN = 0; I2C2CONbits.RSEN = 0;
    if (sim_collision_once || sim_sda_low) { sim_collision_once = 0; I2C2STATbits.BCL = 1; bus = B_IDLE; return; }
    bus = B_ADDR;
    return;
  }
  if (I2C2CONbits.PEN) {
    I2C2CONbits.PEN = 0; bus = B_IDLE;
    if (sim_bat.cmd_pending && sim_bat.needs_rs) sim_bat.cmd_lost = 1;   /* 2.0.9 */
    sim_bat.cmd_pending = 0;
    return;
  }
  if (I2C2TRN != 0xFFFF) {
    uint8_t b = (uint8_t)I2C2TRN;
    I2C2TRN = 0xFFFF;
    I2C2STATbits.TRSTAT = 0;
    if (bus == B_ADDR) {
      uint8_t a = b >> 1;
      sim_txn_to[a]++;
      dev = a == 0x18 ? 1 : a == 0x0B ? 2 : 0;
      if ((dev == 1 && !sim_fan.present) || (dev == 2 && !sim_bat.present) || dev == 0) {
        I2C2STATbits.ACKSTAT = 1; bus = B_IDLE; return;
      }
      if (dev == 2 && sim_bat.nack_next > 0) { sim_bat.nack_next--; I2C2STATbits.ACKSTAT = 1; bus = B_IDLE; return; }
      if (dev == 2 && (b & 1) && sim_bat.cmd_lost) {               /* 2.0.9: lost its command */
        sim_bat.cmd_lost = 0; I2C2STATbits.ACKSTAT = 1; bus = B_IDLE; return;
      }
      if (dev == 2 && !(b & 1)) sim_bat.cmd_lost = 0;
      I2C2STATbits.ACKSTAT = 0;
      if (dev == 2 && sim_bat.stuck_when_addressed) { sim_bus_stuck = 1; I2C2STATbits.TRSTAT = 1; return; }
      bus = (b & 1) ? B_READ : B_WRITE; first = 1; rd_idx = 0;
      if (bus == B_READ && dev == 1) { if (!ptr_set) sim_reads_ptrless++; ptr_set = 0; }
      if (bus == B_WRITE && dev == 1) ptr_set = 0;
      return;
    }
    if (bus == B_WRITE) {
      I2C2STATbits.ACKSTAT = 0;
      if (dev == 1) {
        if (first) { sim_fan.ptr = b; ptr_set = 1; }
        else {
          if (sim_fan.ptr == 0x0B && boot_done && b == 0) sim_fan.writes_0b_zero++;
          if (!sim_fan.drop_writes && !(sim_fan.ptr == 0x0B && sim_fan_auto() && sim_fan.auto_ignores_0b)) sim_fan.reg[sim_fan.ptr] = b;
        }
      } else if (dev == 2) {
        sim_bat.ptr = b;
        sim_bat.cmd_pending = 1;   /* 2.0.9 */
      }
      first = 0;
      return;
    }
    I2C2STATbits.IWCOL = 1;                    /* TRN written in a read or idle phase */
    return;
  }
  if (I2C2CONbits.RCEN) {
    I2C2CONbits.RCEN = 0;
    if (bus != B_READ) { I2C2RCV = 0xFF; return; }
    if (dev == 1) I2C2RCV = fan_read();
    else if (sim_bat.ptr == 0x21) {                                  /* 2.0.9: block read DeviceName */
      int n = (int)strlen(sim_bat.name);
      I2C2RCV = rd_idx == 0 ? (uint8_t)n : (rd_idx <= n ? (uint8_t)sim_bat.name[rd_idx - 1] : 0);
    }
    else I2C2RCV = rd_idx == 0 ? (uint8_t)sim_bat.soc : (uint8_t)(sim_bat.soc >> 8);
    sim_bat.cmd_pending = 0;
    rd_idx++;
    return;
  }
  if (I2C2CONbits.ACKEN) { I2C2CONbits.ACKEN = 0; return; }
}

/* ---- the 20007 engine's HAL on top of the model ---- */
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
  I2C2STATbits.BCL = 0; I2C2STATbits.IWCOL = 0;
  return c;
}
void i2c2_hal_start(void)   { I2C2CONbits.SEN = 1; }
void i2c2_hal_restart(void) { I2C2CONbits.RSEN = 1; }                    /* 2.0.9 */
uint8_t i2c2_hal_rsen_busy(void) { return I2C2CONbits.RSEN; }           /* 2.0.9 */
uint8_t i2c2_hal_lines(void)                                            /* 2.0.9 */
{
  return (uint8_t)((sim_sda_low ? 0u : 1u) | (sim_bus_stuck ? 0u : 2u));
}
void i2c2_hal_stop(void)    { I2C2CONbits.PEN = 1; }
void i2c2_hal_tx(uint8_t b) { I2C2TRN = b; I2C2STATbits.TRSTAT = 1; }
void i2c2_hal_rcen(void)    { I2C2CONbits.RCEN = 1; }
uint8_t i2c2_hal_rx(void)   { return (uint8_t)I2C2RCV; }
void i2c2_hal_ack(uint8_t nack) { I2C2CONbits.ACKDT = nack ? 1 : 0; I2C2CONbits.ACKEN = 1; }
#ifdef I2C2J_REC_SDA_LOW            /* 2.0.9: the bus clear reports the line state */
uint8_t i2c2_hal_recover(void)
#else
static uint8_t recover_impl(void);
void i2c2_hal_recover(void) { (void)recover_impl(); }
static uint8_t recover_impl(void)
#endif
{
  uint8_t st = 0;
  sim_recoveries++;
  if (!sim_bus_stuck_permanent) sim_bus_stuck = 0;
  if (!sim_sda_low_permanent) sim_sda_low = 0;                           /* 2.0.9: 9 clocks free it */
  if (sim_sda_low) st |= 0x01u;
  if (sim_bus_stuck) st |= 0x02u;
  sim_bat.cmd_pending = sim_bat.cmd_lost = 0;
  memset(&I2C2CONbits, 0, sizeof I2C2CONbits);
  I2C2CONbits.I2CEN = 1;
  I2C2STATbits.TRSTAT = 0; I2C2STATbits.ACKSTAT = 0;
  I2C2TRN = 0xFFFF;
  bus = B_IDLE;
  return st;
}
