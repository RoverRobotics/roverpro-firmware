/*
 * fan_boot.h -- 20009: boot-time fan controller set-up with bounded I2C2
 * transactions, ACK checks, read-back and retries (replaces the body of
 * FANCtrlIni; docs/fan-and-i2c2.md).
 *
 * Why: on a test robot the boot fan burst was never heard after a battery
 * plug-in (cold start), but was heard after a cmd-230 reset (2026-12-02).
 * The old FANCtrlIni wrote the MAX6615 20 ms after the power bus came on,
 * through writeI2C2Reg(), which neither checks the ACK nor bounds its waits.
 *
 * Sequence (fan_boot_run):
 *   1. bus clear (i2c2_hal_recover: 9 clocks + STOP)
 *   2. wait until the chip answers: read 0x11 every FB_POLL_MS, up to FB_WAIT_MS
 *   3. chip reset (0x02), then manual mode 0x11 = 0, rate 0x12 = 0, duty 0x0B = 240,
 *      each written, read back and retried (FB_TRIES, bus clear between tries)
 *   4. burst FB_BURST_MS (block_ms units, see device_robot_motor.c) once the
 *      chip has ACKed the duty; 0x0D (instantaneous duty) is read during it
 *   5. 0x0B = 0, then the automatic profile exactly as 20008 FANCtrlIni
 *      (0x07/0x08 = 120, 0x09/0x0A = 240, 0x0F/0x10 = 40, 0x12 = 0x48,
 *      0x11 = 0x3C, 0x13 = 0x66), each written, read back and retried
 * If the chip never answers, nothing waits for the burst; the 20007 I2C2 job
 * engine re-asserts 0x11 = 0x3C every 2 s at run time anyway.
 *
 * All waits are bounded: every bus phase polls at most FB_PHASE_POLLS times
 * (ops->poll between polls), then the transaction is abandoned with a bus clear.
 *
 * Hardware access only through the i2c2_hal_*() functions of i2c2_jobs.h
 * (device_robot_motor_i2c.c on the board, tools/hosttest/i2c2_sim.c on the host).
 */
#ifndef FAN_BOOT_H
#define FAN_BOOT_H
#include <stdint.h>

#define FB_ADDR          0x18u   /* MAX6615 */
#define FB_WAIT_MS       1000u   /* longest wait for the chip after the bus clear */
#define FB_POLL_MS       20u
#define FB_TRIES         5u      /* per register, FB_RETRY_MS apart (a cold chip may ACK and drop writes) */
#define FB_RETRY_MS      20u
#define FB_BURST_MS      3000u   /* in block_ms() units: ~4.9 s real at the board's -O0 timing (20008: 2.4 s) */
#define FB_PHASE_POLLS   2000u   /* per bus phase; ~10 ms with a ~5 us poll on the board */

/* reg 255 (fan_boot_register): 0 = not run yet */
#define FB_ST_RAN        0x0001u
#define FB_ST_ANSWERED   0x0002u  /* the chip ACKed within FB_WAIT_MS */
#define FB_ST_BURST      0x0004u  /* manual 240 written (ACKed) and the burst ran */
#define FB_ST_PROFILE    0x0008u  /* every profile register written and read back */
#define FB_ST_FAILED     0x0010u  /* the chip never answered, or a register could not be written */
#define FB_ST_MISMATCH   0x0020u  /* a register was ACKed but read back different after FB_TRIES */
#define FB_ST_DUTY_SEEN  0x0040u  /* 0x0D read >= 200 during the burst */
#define FB_ST_SPIN_SEEN  0x0080u  /* 20009: tach (0x18) showed rotation during the burst */
/* bits 8..10: retries (saturates 7; was 8..11 / 15 in earlier development images); bit 11: FB_ST_LATE;
 * bits 12..14: wait for the chip in 100 ms units (saturates 7) */
#define FB_ST_LATE       0x0800u  /* 20009: the late burst ran (cold start only) */

/* 20009: the tach is read every FB_TACH_POLL_MS during the burst
 * (rotation seen -> FB_ST_SPIN_SEEN, reg 255 bit 7; seconds to it in reg 159).  Earlier
 * development images extended the burst by up to ~9.8 s while the tach read 0xFF.  Now it is
 * never extended -- the tach was shown unreliable on a test robot (0xFF, then a constant 0x0B, while the
 * fan followed PWM 0..100 %), and a tach alternating between 0xFF and a valid value
 * confirmed neither rotation nor "unavailable", so that boot always took the full ~15 s
 * burst.  The boot burst is FB_BURST_MS (~4.9 s real) whatever the tach reads. */
#define FB_TACH_POLL_MS  250u     /* block_ms units */
#define FB_SPIN_CONFIRM  2u
#define FB_SPIN_MAX      0xF0u
#define FB_REAL_MS_X100  163u     /* real ms per 100 block_ms units at -O0 (see FB_BURST_MS) */
/* 20009 (test robot: the tach read 0xFF through a burst that was
 * heard, so the extension ran to its cap and boot took 24.6 s): a tach that
 * reads 0xFF continuously for FB_TACH_UNAVAIL_MS while the chip reports duty
 * >= FB_DUTY_HI is taken as "tach unavailable" (no tach wire, or the chip's tach
 * input not measuring): the burst then ends at the FB_BURST_MS minimum. It
 * cannot be told apart from "fan without 12 V yet" -- with a working tach path
 * that case still extended (in earlier development images), because the tach then leaves 0xFF
 * as soon as the fan turns.  Now kept for reg 159 bit 14 only; nothing extends the burst. */
#define FB_TACH_UNAVAIL_MS 1840u  /* block_ms units: ~3.0 s real */
#define FB_DUTY_HI        200u
#define FB_REG_1C         0x1Cu   /* read once, never written: its meaning is not
                                     confirmed (in-tree MAX6615AEE.h: TEMP1_LSB;
                                     third-party datasheet mirrors: fan config/
                                     status with tach-disable bits D4/D5) */

/* 20009: late fan burst.  The fan runs on
 * the carrier board's +12 V, which on a test robot comes up ~18 s after the board
 * first answers -- after the boot burst, so a cold start was silent (reg 255
 * 0x4F, nothing heard) while cmd 20 later was heard.  After a POR/BOR start the
 * main loop therefore raises the fan floor to FB_LATE_DUTY once, from
 * FB_LATE_DELAY_MS to FB_LATE_DELAY_MS + FB_LATE_MS after its first pass
 * (READY is ~14 s after the board answers, so the burst lands ~26-32 s after
 * power-on), through the normal floor path: it never blocks or delays READY,
 * it is max()ed with a host cmd 20, and the chip goes back to its automatic
 * profile when the floor drops.  Not after a warm reset (cmd 230, WDT, MCLR):
 * the 12 V is already up and the boot burst is heard. */
#define FB_LATE_DELAY_MS 12000u   /* real ms (1 kHz i2c2j.ms) after the first main-loop pass */
#define FB_LATE_MS       6000u    /* real ms at FB_LATE_DUTY */
#define FB_LATE_DUTY     240u
/* call every main-loop pass with the 1 kHz time base; cold = start was POR/BOR.
 * Returns the floor this asks for (0 or FB_LATE_DUTY); sets FB_ST_LATE when it starts. */
uint8_t  fan_late_step(uint16_t now_ms, uint8_t cold);
uint8_t  fan_late_state(void);   /* 0 waiting, 1 running, 2 done, 3 skipped (warm start) */
void     fan_late_reset(void);   /* back to "not called yet" (host tests) */

typedef struct {
  void (*poll)(void);              /* between bus polls (board: ~5 us delay; host: the bus model steps) */
  void (*delay_ms)(uint16_t ms);   /* board: block_ms with ClrWdt; host: advances the model clock */
} fb_ops_t;

/* results of one bounded transaction */
#define FB_OK       0u
#define FB_NACK     1u
#define FB_TIMEOUT  2u
#define FB_COLL     3u

uint8_t  fb_write(const fb_ops_t *o, uint8_t reg, uint8_t val);
uint8_t  fb_read(const fb_ops_t *o, uint8_t reg, uint8_t *val);
uint16_t fan_boot_run(const fb_ops_t *o);   /* returns the status, also kept for fan_boot_status() */
uint16_t fan_boot_status(void);
/* 20009: real seconds from the start of the burst to the first
 * confirmed rotation (0..14), 15 = not seen */
uint8_t  fan_boot_spin_secs(void);
/* 20009: the tach read 0x00 (not measuring) during the burst (not in
 * reg 255: its bit 15 must stay clear, 0x8000 means "unsupported") */
uint8_t  fan_boot_tach_zero(void);
/* 20009: the boot burst declared the tach unavailable (see FB_TACH_UNAVAIL_MS) */
uint8_t  fan_boot_tach_unavail(void);
/* 20009: raw MAX6615 reg 0x1C read once after the burst; returns 1 if
 * the read was ACKed (value in *v), 0 if it failed or never ran */
uint8_t  fan_boot_reg1c(uint8_t *v);
#endif
