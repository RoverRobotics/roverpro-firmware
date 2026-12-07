/* 2.0.9: native tests of
 * src/drive_aux.c (battery soft limit, voltage-compensated FF scale, the
 * battery-trip test hook, the OC counter trace) and of the ff_scale input of
 * closed_loop_control/speed_ctrl.c, with a simple drive/battery plant. */
#include <stdio.h>
#include <string.h>
#include <math.h>
#include "drive_aux.h"
#include "speed_ctrl.h"

static int fails = 0;
#define CHECK(c,m) do{ if(!(c)){printf("FAIL: %s (line %d)\n",m,__LINE__);fails++;} else printf("ok  : %s\n",m);}while(0)

/* 20008 defaults as closed_loop_apply_params() sets them (fw_params.c) */
static void gains(sc_gains_t *g)
{
  memset(g, 0, sizeof *g);
  g->kp = 250e-4f; g->ki = 60e-3f; g->ks = 64.0f; g->ks_rev = 72.0f; g->kv = 1843e-5f;
  g->i_max = 1000; g->u_max = 1000; g->alpha = 0; g->accel = 20000; g->decel = 28000;
  g->tach_fault_u = 400; g->tach_fault_n = 50; g->u_slew = 660;
  g->ks_run = 60.6f; g->ks_run_rev = 59.6f; g->ka = 900e-6f; g->v_knee = 14000; g->flags = 3;
}

/* first-order track: steady speed (|u| - ks_true) / kv_true, kv_true scaled by
 * 931 / v_counts (the measured voltage dependence, 217 -> 181 RPM/byte) */
typedef struct { float v; float tau; float ks; float kv; } plant_t;
static void plant_step(plant_t *p, float u, float v_counts)
{
  float kv = p->kv * 931.0f / v_counts, ks = p->ks * 931.0f / v_counts;
  float au = fabsf(u), tgt = au > ks ? (au - ks) / kv : 0.0f;
  if (u < 0) tgt = -tgt;
  p->v += (tgt - p->v) * (0.010f / p->tau);
}

/* closed-loop step 0 -> sp at battery v_counts; returns the mean |error| (%) over 0.2..0.6 s */
static float cl_step(float sp, float v_counts, int vcomp, float *ss_err)
{
  sc_gains_t g; sc_side_t s; plant_t p = { 0, 0.13f, 60.0f, 1843e-5f };
  da_vc_t vc; float acc = 0; int k, n = 0;
  gains(&g); memset(&s, 0, sizeof s); sc_init_learned(&s); sc_reset(&s, &g); s.meas = 0;
  da_vc_init(&vc);
  for (k = 0; k < 300; k++) {
    float sc = da_vc_step(&vc, (uint8_t)vcomp, (uint16_t)v_counts, (uint16_t)v_counts), u;
    g.ff_scale = vcomp ? sc : 0.0f;
    u = sc_step(&s, &g, sp, p.v, SC_TACH_OK, 0, 0);
    plant_step(&p, u, v_counts);
    if (k >= 20 && k < 60) { acc += fabsf(p.v - sp) / sp; n++; }
  }
  *ss_err = fabsf(p.v - sp) / sp * 100.0f;
  return acc / n * 100.0f;
}

int main(void)
{
  /* --- ff_scale: 0 keeps the 20008 controller exactly; s scales the FF --- */
  { sc_gains_t g; sc_side_t a, b; int k, same = 1; float ua, ub;
    gains(&g);
    memset(&a, 0, sizeof a); memset(&b, 0, sizeof b);
    sc_init_learned(&a); sc_init_learned(&b); sc_reset(&a, &g); sc_reset(&b, &g);
    for (k = 0; k < 200; k++) {
      float m = 3000.0f * (1.0f - expf(-(float)k / 13.0f));
      g.ff_scale = 0.0f; ua = sc_step(&a, &g, 7042.0f, m, SC_TACH_OK, 0, 0);
      g.ff_scale = 1.0f; ub = sc_step(&b, &g, 7042.0f, m, SC_TACH_OK, 0, 0);
      if (ua != ub) same = 0;
    }
    CHECK(same, "ff_scale 0 and 1.0 give bit-identical efforts (a zero-initialised sc_gains_t keeps 20008)"); }
  { sc_gains_t g; sc_side_t s; float u1, u2;
    gains(&g); g.kp = 0; g.ki = 0; g.ka = 0; g.u_slew = 0; g.ks_run = 0; g.flags = 0;
    memset(&s, 0, sizeof s); sc_init_learned(&s); sc_reset(&s, &g);
    g.ff_scale = 0; u1 = sc_step(&s, &g, 7042.0f, 7042.0f, SC_TACH_OK, 0, 0);
    sc_reset(&s, &g); g.ff_scale = 1.135f; u2 = sc_step(&s, &g, 7042.0f, 7042.0f, SC_TACH_OK, 0, 0);
    printf("     FF only at 0.5 m/s: %.1f duty, x1.135 -> %.1f\n", u1, u2);
    CHECK(fabsf(u2 - u1 * 1.135f) < 0.05f, "ff_scale multiplies the whole feedforward (kS + kV v)"); }

  /* --- voltage scale ---------------------------------------------------- */
  { da_vc_t v; float s; int k;
    da_vc_init(&v);
    s = da_vc_step(&v, 0, 820, 824);
    CHECK(s == 1.0f && !(da_vc_register(&v, 0) & 0x1000u), "off: scale 1.0 (the filter still tracks)");
    s = da_vc_step(&v, 1, 820, 824);
    printf("     14.1 V/section (ADC 822): scale %.4f (931/822 = %.4f)\n", s, 931.0 / 822.0);
    CHECK(fabsf(s - 931.0f / 822.0f) < 0.002f, "on: scale = 931 / mean(A, B) = 1.133 at 14.1 V/section (jack kV 2233 vs 1843: 1.21)");
    CHECK((da_vc_register(&v, 1) & 0x0FFFu) == 1133u && (da_vc_register(&v, 1) & 0x1000u), "reg 149: scale x 1000 = 1133, enabled bit");
    for (k = 0; k < 10; k++) s = da_vc_step(&v, 1, 700, 704);   /* 100 ms of sag */
    CHECK(s > 1.13f && s < 1.16f, "a 100 ms sag to 702 moves the scale only a little (tau ~1 s: no feedback with current spikes)");
    da_vc_init(&v); s = da_vc_step(&v, 1, 931, 0);
    CHECK(fabsf(s - 1.0f) < 0.001f && !(da_vc_register(&v, 1) & 0x4000u), "one pack absent (B reads 0): A alone is used");
    da_vc_init(&v); s = da_vc_step(&v, 1, 0, 3);
    CHECK(s == 1.0f && (da_vc_register(&v, 1) & 0x4000u), "no valid voltage: scale 1.0, reg 149 bit 14");
    da_vc_init(&v); s = da_vc_step(&v, 1, 600, 600);
    CHECK(fabsf(s - DA_VC_SCALE_MAX) < 1e-6f && (da_vc_register(&v, 1) & 0x2000u), "very low voltage: scale clamped at 1.25, bit 13");
    da_vc_init(&v); s = da_vc_step(&v, 1, 1090, 1090);
    CHECK(fabsf(s - DA_VC_SCALE_MIN) < 1e-6f, "very high reading: clamped at 0.90"); }

  /* --- closed loop on a voltage-dependent plant ---------------------------- */
  { float e_full_off, e_low_off, e_low_on, ss1, ss2, ss3;
    e_full_off = cl_step(7042.0f, 931.0f, 0, &ss1);
    e_low_off = cl_step(7042.0f, 822.0f, 0, &ss2);
    e_low_on = cl_step(7042.0f, 822.0f, 1, &ss3);
    printf("     0.5 m/s step, mean |err| 0.2..0.6 s: 16.05 V %.1f %%, 14.1 V %.1f %% (vcomp on: %.1f %%); steady %.2f / %.2f / %.2f %%\n",
           e_full_off, e_low_off, e_low_on, ss1, ss2, ss3);
    CHECK(e_low_off > e_full_off + 1.0f && fabsf(e_low_on - e_full_off) < 0.2f * (e_low_off - e_full_off),
          "vcomp: at 14.1 V the step tracks like at full charge (> 80 % of the extra low-battery error removed)");
    CHECK(ss2 < 1.0f && ss3 < 1.0f, "steady state is reached either way (the integral covers the rest without vcomp)"); }

  /* --- battery soft limit --------------------------------------------------- */
  { da_bil_t b; uint16_t c; int k, tripped = 0, maxi = 0, eng0;
    da_bil_init(&b);
    c = da_bil_step(&b, 0, 512, 80, 500, 900);
    CHECK(c == DA_CAP_MAX && !(da_bil_register(&b, 0) & 0x0800u), "off: cap 1000 whatever the current");
    c = da_bil_step(&b, 1, 512, 80, 409, 900);
    CHECK(c == DA_CAP_MAX && b.lim == 410, "on: limit = 80 % of BAT_OC_TRIP 512 = 410; 409 does not engage");
    c = da_bil_step(&b, 1, 512, 80, 410, 700);
    CHECK(c == 700 - DA_BIL_STEP_DOWN && b.engagements == 1 && (da_bil_register(&b, 1) & 0x3800u) == 0x3800u,
          "at 410: the first fold starts at the effort now (700 -> 660), engagement counted, reg 141 enabled|limiting|over");
    c = da_bil_step(&b, 1, 300, 80, 240, 900);
    CHECK(b.lim == 240 && c == 620, "follows a lowered BAT_OC_TRIP (300 -> limit 240)");
    da_bil_init(&b);
    for (k = 0; k < 200; k++) c = da_bil_step(&b, 1, 512, 80, 1000, 1000);
    CHECK(c == DA_BIL_CAP_MIN, "never below 150 duty (the robot can still creep away)");
    for (k = 0; k < 10; k++) c = da_bil_step(&b, 1, 512, 80, 380, 150);
    CHECK(c == DA_BIL_CAP_MIN, "between 90 % and 100 % of the limit (369..409): hold");
    for (k = 0; k < 141; k++) c = da_bil_step(&b, 1, 512, 80, 300, 150);
    CHECK(c == 996 && b.active, "below 90 %: rises 6 duty per sample (600 duty/s, under the 660 duty/s ramps): 996 after 141");
    c = da_bil_step(&b, 1, 512, 80, 300, 150);
    CHECK(c == 1000 && !b.active, "... and 1000 (released) after 142 samples (1.4 s)");
    /* plant: battery-side current ~ effort in a hard spin (current 0.6 x duty, so full effort = 600 > the 512 trip).
     * The board trip = more than 10 ms over 512.  The soft limit keeps it below. */
    da_bil_init(&b); eng0 = b.engagements;
    { float cap = 1000, u = 0, cur = 0; int over = 0;
      for (k = 0; k < 300; k++) {                 /* 3 s, u ramps at 660 duty/s toward 1000 */
        int ms;
        u += 6.6f; if (u > 1000) u = 1000; if (u > cap) u = cap;
        for (ms = 0; ms < 10; ms++) {
          cur += (0.6f * u - cur) * 0.2f;           /* ~5 ms current lag */
          if (cur >= 512) { if (++over > 10) tripped = 1; } else if (cur <= 341) over = 0;
          if ((int)cur > maxi) maxi = (int)cur;
        }
        cap = (float)da_bil_step(&b, 1, 512, 80, (uint16_t)cur, (uint16_t)u);
      }
      printf("     hard-spin plant: peak battery current %d (limit 410, trip 512), cap %u, engagements %u\n", maxi, b.cap, b.engagements);
      CHECK(!tripped && maxi < 512 && b.engagements > eng0, "hard-spin plant: the soft limit holds the current under the trip (no board trip)"); }
    { float u = 0, cur = 0; int over = 0; tripped = 0;
      for (k = 0; k < 300; k++) { int ms; u += 6.6f; if (u > 1000) u = 1000;
        for (ms = 0; ms < 10; ms++) { cur += (0.6f * u - cur) * 0.2f; if (cur >= 512) { if (++over > 10) tripped = 1; } else if (cur <= 341) over = 0; } }
      CHECK(tripped, "same plant without the soft limit: the board trips (the case it is for)"); } }

  /* --- test hook ------------------------------------------------------------ */
  { da_hook_t h; int k;
    da_hook_init(&h);
    da_hook_frame(&h, 235, 0xC3, 0); da_hook_frame(&h, 235, 0xC3, 0); da_hook_frame(&h, 235, 0xC3, 0);
    CHECK(!h.pending && !da_hook_take(&h), "locked: 3 x inject does nothing");
    da_hook_frame(&h, 236, 0x3C, 0); da_hook_frame(&h, 236, 0x3C, 0); da_hook_frame(&h, 236, 0x3C, 0);
    CHECK(h.unlock_ms == 0, "unlock needs the motors neutral");
    da_hook_frame(&h, 236, 0x3C, 1); da_hook_frame(&h, 236, 0x3C, 1);
    CHECK(h.unlock_ms == 0, "2 frames: not yet");
    da_hook_frame(&h, 236, 0x3C, 1);
    CHECK(h.unlock_ms == DA_HOOK_UNLOCK_MS && (da_hook_register(&h) & 1u) && (da_hook_register(&h) >> 8) == 60u, "3 neutral frames: unlocked for 60 s (reg 147)");
    da_hook_frame(&h, 235, 0xC3, 0); da_hook_frame(&h, 235, 0xC3, 0);
    da_hook_frame(&h, 10, 0, 0);                                         /* an interrupting frame */
    da_hook_frame(&h, 235, 0xC3, 0);
    CHECK(!h.pending, "inject: an interrupting frame restarts the count");
    da_hook_frame(&h, 235, 0xC3, 0); da_hook_frame(&h, 235, 0xC3, 0);
    CHECK(h.pending && (da_hook_register(&h) & 2u), "inject: 3 identical frames while driving -> pending");
    CHECK(da_hook_take(&h) == 1 && da_hook_take(&h) == 0 && h.injected == 1, "the battery check takes it exactly once");
    da_hook_frame(&h, 235, 0xC3, 0); da_hook_frame(&h, 235, 0xC3, 0); da_hook_frame(&h, 235, 0xC3, 0);
    CHECK(!h.pending, "spent: repeating the same frames does not inject again");
    da_hook_frame(&h, 10, 0, 0);
    da_hook_frame(&h, 235, 0xC3, 0); da_hook_frame(&h, 235, 0xC3, 0); da_hook_frame(&h, 235, 0xC3, 0);
    CHECK(h.pending, "after a different frame: a second injection");
    da_hook_frame(&h, 235, 0x00, 0); da_hook_frame(&h, 235, 0x00, 0); da_hook_frame(&h, 235, 0x00, 0);
    for (k = 0; k < (int)DA_HOOK_UNLOCK_MS; k++) da_hook_tick_ms(&h);
    CHECK(h.unlock_ms == 0 && !h.pending && da_hook_take(&h) == 0 && (da_hook_register(&h) & 3u) == 0,
          "after 60 s the unlock expires and a pending injection is dropped"); }

  /* --- OC counter trace ------------------------------------------------------ */
  { volatile da_occ_t o; memset((void *)&o, 0, sizeof o);
    da_occ_note(&o, 3); da_occ_note(&o, 7); da_occ_note(&o, 0);
    CHECK(da_occ_read(&o) == 7u, "reg 145: lo = highest since the last read (7), hi = now (0)");
    da_occ_note(&o, 2);
    CHECK(da_occ_read(&o) == ((2u << 8) | 2u), "a read starts a new max");
    da_occ_note(&o, 500);
    CHECK((da_occ_read(&o) & 0xFFu) == 127u, "saturates at 127 (never 0x8000)"); }

  printf(fails ? "\n%d FAILURES\n" : "\nALL PASS\n", fails);
  return fails != 0;
}
