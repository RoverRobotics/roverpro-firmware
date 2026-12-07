/* 2.0.9: the no-progress report across the int16 wrap of the net hall position, both directions, both sides' glue */
#include <stdio.h>
#include <string.h>
#include <stdint.h>
#include "speed_ctrl.h"
static int fails;
#define CHECK(c, m) do { if (!(c)) { printf("FAIL: %s\n", m); fails++; } else printf("ok  : %s\n", m); } while (0)
static void g_init(sc_gains_t *g, uint8_t flags)
{
  memset(g, 0, sizeof *g);
  g->kp = 250e-4f; g->ki = 60e-3f; g->ks = 64.0f; g->ks_rev = 72.0f; g->kv = 1843e-5f;
  g->i_max = 1000; g->u_max = 1000; g->accel = 20000; g->decel = 28000;
  g->tach_fault_u = 400; g->tach_fault_n = 50; g->u_slew = 660; g->flags = flags;
}
/* drive sp (ERPM, signed, robot frame) for secs with an ideal tach; IC count starts at ic0;
 * right = 1: the glue negates (right side DIRO 1 = forward) */
static int drive(uint16_t ic0, float sp, int right, uint8_t flags, float secs)
{
  sc_gains_t g; sc_side_t s; g_init(&g, flags);
  memset(&s, 0, sizeof s); sc_init_learned(&s);
  s.since_edge = 0.0f;
  uint16_t ic = ic0; double acc = 0; int latched = 0;
  s.pos = (int16_t)(right ? (uint16_t)(0u - ic) : ic); s.pos_ok = 1; sc_reset(&s, &g);
  for (int k = 0; k < (int)(secs * 100); k++) {
    /* edges this sample: |sp| / 20 per s; DIRO 0 edge counts up in the ISR.
     * left: forward = DIRO 0 (+1); right: forward = DIRO 1 (-1) */
    acc += (sp < 0 ? -sp : sp) / 20.0 * 0.01;
    while (acc >= 1.0) { acc -= 1.0; int fwd = sp > 0; int diro0 = right ? !fwd : fwd; if (diro0) ic++; else ic--; }
    s.pos = (int16_t)(right ? (uint16_t)(0u - ic) : ic); s.pos_ok = 1;
    s.since_edge = 0.001f;
    float u = sc_step(&s, &g, sp, sp, SC_TACH_OK, 0, 0);
    (void)u;
    if (s.np_cnt || (s.latched & SC_F_TACH)) latched = 1;
  }
  return latched;
}
int main(void)
{
  /* ks 64 + kv: at 0.5 m/s ff ~ 194 >= 150, at 0.5 m/s ff ~ 194: the report level (ff + 75) is reached only with P, travel resets it */
  const uint16_t starts[3] = {0, 32700, 65500};
  int bad = 0;
  for (int side = 0; side < 2; side++)
    for (int d = 0; d < 2; d++)
      for (int k = 0; k < 3; k++)
        for (int f = 0; f < 2; f++)
          bad += drive(starts[k], d ? -7037.0f : 7037.0f, side, f ? 15 : 3, 120.0f);   /* 120 s at 0.5 m/s = 42 000 edges: wraps */
  CHECK(bad == 0, "0.5 m/s for 120 s (42k edges, through the int16 / uint16 wrap), both sides, both directions, flags 3/15: no no-progress report, no FF latch");
  /* sign check: travel against the command (side pushed back) must latch */
  {
    int l = 0;
    for (int side = 0; side < 2; side++) {
      sc_gains_t g; sc_side_t s; g_init(&g, 3); memset(&s, 0, sizeof s); sc_init_learned(&s); sc_reset(&s, &g);
      uint16_t ic = 32760; int lat = 0;
      for (int k = 0; k < 300; k++) {
        if (k % 2 == 0) { int diro0 = side ? 1 : 0; if (diro0) ic++; else ic--; }   /* backwards for a forward command */
        s.pos = (int16_t)(side ? (uint16_t)(0u - ic) : ic); s.pos_ok = 1; s.since_edge = 0.001f;
        sc_step(&s, &g, 7037.0f, 0.0f, SC_TACH_NONE, 0, 0);
        if (s.np_cnt) lat = 1;
      }
      l += lat;
    }
    CHECK(l == 2, "pushed back through the wrap (both sides): the no-progress report is set");
  }
  return fails != 0;
}
