/* Starts after a blocked push and the start-cap pass-through threshold.  On the test_stickslip.c plant
 * (real IC1_ISR + IC_UpdatePeriods, sc_est, sc_plaus, sc_step; glue as device_robot_motor_loop.c, left side).
 *
 * B: a direct reversal right after a 2 s blocked push (np_post armed), 8 seeds, no zero sample between,
 *    SP_DECEL 28000: the start cap must stay on for the new command (0 artefact readings, reading
 *    > 1.5 x sp and > 1.5 x the true speed; an earlier development image had 11 at 0.06 m/s, cap off in 8/8).
 * P: sc_plaus pass-through in a kick window: never below 1.9 x sp (o1 is 1.70 x at 0.284 m/s).
 */
#define main stickslip_main
#include "test_stickslip.c"
#undef main

/* one 10 ms controller step, keeping the effort; reading in the commanded direction */
static double stepk(double sp) { g_keep_u = 1; run(sp, 0.010, NULL); g_keep_u = 0; return sp > 0 ? S.meas : -S.meas; }

/* B: drive forward free 1.5 s, block 2 s, then reverse at once (no zero sample) */
static void partB_one(double sp, int seed, int *art, int *capoff)
{
  const fric_t smooth = {100, 6, 94, 300};
  setup(smooth, smooth, ROCK_GP, 15, 400, (uint64_t)(900 + seed));
  P.lash_n = 3 + (seed % 5); P.lash_erpm = 2100; P.rock_stuck_s = ROCK_STUCK;
  g_keep_u = 1; g_u_keep = 0;
  for (int k = 0; k < 150; k++) stepk(sp);
  P.fr[0].fs = 5000; P.fs_now[0] = 5000; P.v = 0;
  for (int k = 0; k < 200; k++) stepk(sp);
  P.fr[0].fs = 100; new_stick(&P);
  double th[10] = {0};
  *art = 0; *capoff = 0;
  for (int k = 0; k < 60; k++) {
    double rd = stepk(-sp);
    th[k % 10] = fabs(P.v); double tmax = 0; for (int q = 0; q < 10; q++) if (th[q] > tmax) tmax = th[q];
    if (rd > 1.5 * sp && rd > 1.5 * tmax) (*art)++;
    if (k == 5 && PL.st_n >= SC_PLAUS_START_NMAX) *capoff = 1;
  }
}

int main(void)
{
  /* B */
  int art_all = 0, capoff_all = 0;
  for (int i = 0; i < 3; i++) {
    const double bsp[3] = {845, 1408, 2817};
    int art_sum = 0, co = 0;
    for (int sd = 1; sd <= 8; sd++) { int a, c; partB_one(bsp[i], sd, &a, &c); art_sum += a; co += c; }
    printf("     B reversal right after a 2 s blocked push, %.2f m/s, 8 seeds: start artefact readings %d, start cap off at +60 ms in %d/8\n",
           bsp[i] / 14075.0, art_sum, co);
    art_all += art_sum; capoff_all += co;
  }
  CHECK(art_all == 0 && capoff_all == 0,
        "direct reversal right after a blocked push (0.06/0.10/0.20 m/s, SP_DECEL ramp, no zero sample): the start cap stays on, 0 start artefacts (an earlier development image: 11 at 0.06 m/s, cap off 8/8)");
  /* P: pass-through threshold */
  {
    sc_plaus_t q; memset(&q, 0, sizeof q);
    float spv = 4000.0f;   /* 0.284 m/s: o1 = sp + 2817 = 1.70 x sp */
    q.open = 1;
    float w1 = sc_plaus(&q, 1.8f * spv, spv, SC_TACH_OK);
    memset(&q, 0, sizeof q); q.open = 1;
    float w2 = sc_plaus(&q, 2.0f * spv, spv, SC_TACH_OK);
    memset(&q, 0, sizeof q); q.open = 1;
    float w3 = sc_plaus(&q, 2.5f * 845.0f, 845.0f, SC_TACH_OK);   /* 0.06 m/s: o1 = 3 x */
    memset(&q, 0, sizeof q); q.open = 1;
    float w4 = sc_plaus(&q, 3.5f * 845.0f, 845.0f, SC_TACH_OK);
    printf("     P kick window, first reading: 1.8x at 0.284 m/s -> %.2fx, 2.0x -> %.2fx; 2.5x at 0.06 m/s -> %.2fx, 3.5x -> %.2fx\n",
           w1 / spv, w2 / spv, w3 / 845.0f, w4 / 845.0f);
    CHECK(fabsf(w1 - 1.4f * spv) < 1.0f && fabsf(w2 - 2.0f * spv) < 1.0f && fabsf(w3 - 1.4f * 845.0f) < 1.0f && fabsf(w4 - 3.5f * 845.0f) < 1.0f,
          "start cap in a kick window: a reading passes uncapped only above max(o1, 1.9 x sp) (an earlier development image passed 1.8x at 0.284 m/s)");
  }
  if (fails) { printf("\n%d FAILURES\n", fails); return 1; }
  printf("\nALL PASS\n");
  return 0;
}
