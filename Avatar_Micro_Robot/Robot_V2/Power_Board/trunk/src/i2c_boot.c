/*
 * i2c_boot.c -- see i2c_boot.h (20009).
 * No hardware access here: everything goes through the ib_bus_t.
 */
#include "i2c_boot.h"

pb_diag_t pb_diag;

/* wait while busy() is true; 0 on timeout */
static uint8_t ib_wait(const ib_bus_t *b, uint8_t (*busy)(void))
{
  uint16_t n;
  for (n = 0; n < IB_PHASE_POLLS; n++) {
    if (!busy()) return 1;
    b->poll();
  }
  return 0;
}

static const ib_bus_t *ib_cur;
static uint8_t ib_not_idle(void) { return (uint8_t)!ib_cur->idle(); }
static uint8_t ib_lines_low(void) { return (uint8_t)(ib_cur->lines() != 0x03u); }

/* abandon: clear the bus (timeout, collision, held line) */
static uint8_t ib_abort(const ib_bus_t *b, uint8_t why)
{
  (void)b->collision();
  (void)b->recover();
  return why;
}

/* NACK: release the bus with a STOP (bounded), then report */
static uint8_t ib_nack(const ib_bus_t *b)
{
  b->stop();
  if (!ib_wait(b, b->pen_busy)) return ib_abort(b, IB_TIMEOUT);
  return IB_NACK;
}

/* send a byte; IB_OK / IB_NACK (bus released) / IB_TIMEOUT / IB_COLL */
static uint8_t ib_send(const ib_bus_t *b, uint8_t v)
{
  b->tx(v);
  if (b->collision()) return ib_abort(b, IB_COLL);
  if (!ib_wait(b, b->tx_busy)) return ib_abort(b, IB_TIMEOUT);
  if (b->collision()) return ib_abort(b, IB_COLL);
  if (b->nack()) return ib_nack(b);
  return IB_OK;
}

uint8_t ib_read_block(const ib_bus_t *b, uint8_t addr, uint8_t cmd, uint8_t nbytes, uint8_t *raw)
{
  uint8_t i, r;
  for (i = 0; i < nbytes; i++) raw[i] = 'e';
  ib_cur = b;
  (void)b->collision();                         /* a stale flag from before */
  if (!ib_wait(b, ib_not_idle)) return ib_abort(b, IB_TIMEOUT);
  if (!ib_wait(b, ib_lines_low)) return ib_abort(b, IB_LINES);
  b->start();
  if (!ib_wait(b, b->sen_busy)) return ib_abort(b, IB_TIMEOUT);
  if (b->collision()) return ib_abort(b, IB_COLL);
  if ((r = ib_send(b, (uint8_t)(addr << 1))) != IB_OK) return r;
  if ((r = ib_send(b, cmd)) != IB_OK) return r;
  b->restart();                                 /* repeated START, as readI2Cx_Block */
  if (!ib_wait(b, b->rsen_busy)) return ib_abort(b, IB_TIMEOUT);
  if (b->collision()) return ib_abort(b, IB_COLL);
  if ((r = ib_send(b, (uint8_t)((addr << 1) | 1u))) != IB_OK) return r;
  for (i = 0; i < nbytes; i++) {
    b->rcen();
    if (!ib_wait(b, b->rcen_busy)) return ib_abort(b, IB_TIMEOUT);
    raw[i] = b->rx();
    b->ack((uint8_t)(i + 1u == nbytes));        /* NACK the last byte */
    if (!ib_wait(b, b->acken_busy)) return ib_abort(b, IB_TIMEOUT);
  }
  b->stop();
  if (!ib_wait(b, b->pen_busy)) return ib_abort(b, IB_TIMEOUT);
  return b->collision() ? ib_abort(b, IB_COLL) : IB_OK;
}

/* reg 109: lo nibble path (PB_PATH_*), bits 4..5 matched bus (A, B),
 * bits 6..7 name-read rounds used, bits 8..10 last status on A (IB_*),
 * bits 12..14 last status on B.  Regs 111..119: the bytes read on A (byte
 * 2k in the low byte, 2k+1 in the high byte; byte 0 = the length byte),
 * regs 121..129 the same for B. */
uint16_t pb_diag_register(uint8_t reg, uint8_t *handled)
{
  uint8_t k;
  *handled = 1;
  if (reg == 109)
    return (uint16_t)((pb_diag.path & 0x0Fu) | ((pb_diag.matched & 0x03u) << 4) |
                      ((pb_diag.tries & 0x03u) << 6) | ((uint16_t)(pb_diag.st[0] & 0x07u) << 8) |
                      ((uint16_t)(pb_diag.st[1] & 0x07u) << 12));
  if (reg >= 111u && reg <= 129u && (reg & 1u)) {
    k = (uint8_t)(reg >= 121u ? 1u : 0u);
    reg = (uint8_t)((reg - (k ? 121u : 111u)) >> 1);   /* 0..4 */
    return (uint16_t)(pb_diag.raw[k][2u * reg] | ((uint16_t)pb_diag.raw[k][2u * reg + 1u] << 8));
  }
  *handled = 0;
  return 0x8000u;
}
