/* Healthy but loaded tracks keep moving.
 *
 * Regression form of proving tests that showed an earlier development image's progress guard cutting
 * healthy loaded sides to FF for good.  Same plant as test_stickslip.c (included), start from rest,
 * 10 s, travel = fraction of the commanded distance.  "FF" = the SC_F_TACH latch (the only FF-only
 * path left: the no-reading guard).
 *   1. steady heavy load (payload / slope-like constant friction, no stalls, no rocking):
 *      0.01..0.10 m/s, break-away 120..350, flags 3 and 15
 *   2. heavy break-away at 0.3 / 0.5 / 1.0 m/s, break-away 260..450, flags 3 and 15
 *   3. the suite's ground slow-stall plant (events every 2 s, break-away 117..226), flags 3/11/15
 *   4. no-progress report (reg 161): set on a braked track, never on these moving ones
 *   5. heavy rocking stick-slip: the ground slow-stall plant with break-aways 230..330 / 280..400 and
 *      rocking while stopped, flags 3 and 15, 0.06/0.10/0.20 m/s: rows printed, every flags 15 stop
 *      bounded
 *   6. one artefact reading while a chattering blocked track is pushed (flags 15): the push is kept
 */
#define main stickslip_main
#include "test_stickslip.c"
#undef main

typedef struct { double lat_s, first, trav, maxu; int latch_end, np_cnt; } gr_t;
static gr_t go(double sp, double secs)
{
  gr_t g; memset(&g, 0, sizeof g); g.first = -1;
  for (int k = 0; k < (int)(secs * 100 + 0.5); k++) {
    g_keep_u = 1; run(sp, 0.010, NULL); g_keep_u = 0;
    if (S.faults & SC_F_TACH) { g.lat_s += 0.01; if (g.first < 0) g.first = k * 0.01; }
    g.trav += P.v * 0.01;
    if (fabs(g_u_keep) > g.maxu) g.maxu = fabs(g_u_keep);
  }
  g.latch_end = (S.faults & SC_F_TACH) != 0;
  g.trav /= sp * secs;
  g.np_cnt = S.np_cnt;
  return g;
}
static gr_t heavy(uint8_t flags, double fs, double fc, double sp, double secs, float tfu, int quiet)
{
  fric_t f = {fs, 0, fc, 300};
  setup(f, f, 0, flags, tfu, 11);
  P.rocks_off = 1;
  g_keep_u = 1; g_u_keep = 0;
  gr_t g = go(sp, secs);
  if (!quiet)
    printf("     flags %2u sp %5.0f ERPM (%.3f m/s) break-away %3.0f running %3.0f TFU %3.0f: FF %5.2f s (first %5.2f s) travel %.2f, max |u| %3.0f, reports %d\n",
           flags, sp, sp / 14075.0, fs, fc, tfu, g.lat_s, g.first, g.trav, g.maxu, g.np_cnt);
  return g;
}

/* heavy rocking stick-slip.  One line per group:
 * "HR <flags> <sp ERPM> <brk lo> <events> <mean stop> <max stop> <travel>" */
typedef struct { int fl, sp, lo, n; double mean, max, trav; } hr_t;
#define HR_N 12
#define HR_SEEDS 12   /* fewer seeds make the groups noisy (6 seeds: +7 % on one group, 30 seeds: +1.3 %) */
static int hr_run(hr_t *out)
{
  const fric_t smooth = {100, 6, 94, 300};
  const fric_t sticky = {135, 35, 97, 1000};
  const double los[2] = {230, 280}, vars[2] = {100, 120}, sps[3] = {-845, -1408, -2817};
  const uint8_t fls[2] = {3, 15};
  int k = 0;
  for (int a = 0; a < 2; a++) for (int b = 0; b < 3; b++) for (int c = 0; c < 2; c++) {
    double sum = 0, mx = 0, trav = 0; int n = 0;
    for (int sd = 1; sd <= HR_SEEDS; sd++) {
      setup(smooth, sticky, 0, fls[a], 400, (uint64_t)(300 + sd));
      run(0, 0.5, NULL);
      P.ev_every = 2.0; P.ev_fs_lo = los[c]; P.ev_fs_var = vars[c]; P.rock_stuck_s = ROCK_STUCK; P.ev_tau = EV_TAU;
      P.ev_at = t_now + 3.0; P.ev_sp = fabs(sps[b]);
      g_keep_u = 1; g_u_keep = 0;
      for (int s2 = 0; s2 < 2100; s2++) { g_keep_u = 1; run(sps[b], 0.010, NULL); g_keep_u = 0; trav += P.v * 0.01; }
      for (int i = 0; i < P.ev_n; i++) { sum += P.ev_stop[i]; if (P.ev_stop[i] > mx) mx = P.ev_stop[i]; }
      if (P.in_ev) { double d = t_now - P.ev_t0; if (d > mx) mx = d; }
      n += P.ev_n + P.in_ev;
    }
    hr_t h = {fls[a], (int)fabs(sps[b]), (int)los[c], n, n ? sum / n : 0, mx, trav / (sps[b] * HR_SEEDS * 21.0)};
    out[k++] = h;
  }
  return k;
}

int main(void)
{
  printf("== steady heavy load (payload), start from rest, 10 s\n");
  const double sps[] = {141, 282, 563, 845, 1408};
  const double fss[] = {120, 150, 170, 200, 230, 260, 300, 350};
  int ff_any = 0; double tr15 = 9, tr3 = 9, tr3_lo = 9; int np_moving = 0;
  for (int fl = 0; fl < 2; fl++)
    for (unsigned i = 0; i < sizeof sps / sizeof *sps; i++)
      for (unsigned j = 0; j < sizeof fss / sizeof *fss; j++) {
        gr_t g = heavy(fl ? 15 : 3, fss[j], fss[j] - 15, sps[i], 10.0, 400, 0);
        if (g.lat_s > 0) ff_any = 1;
        if (fl && g.trav > 0.9) np_moving += g.np_cnt;   /* moving at (or above) the command: no report */
        if (sps[i] >= 563) {
          if (fl) { if (g.trav < tr15) tr15 = g.trav; }
          else if (sps[i] >= 845) { if (g.trav < tr3) tr3 = g.trav; }
          else if (g.trav < tr3_lo) tr3_lo = g.trav;
        }
      }
  CHECK(!ff_any, "steady heavy load (break-away 120..350, 0.01..0.10 m/s, flags 3/15): never FF-only (an earlier development image latched at 0.65..2 s, travel 0)");
  CHECK(tr15 >= 0.95, "steady heavy load, flags 15, 0.04..0.10 m/s: travel >= 95 % of the commanded distance (an earlier development image: 0)");
  CHECK(tr3 >= 0.4 && tr3_lo >= 0.15, "steady heavy load, flags 3: travel >= 40 % at 0.06..0.10 m/s, >= 15 % at 0.04 m/s (the ki ramp to break-away, as in the flags 3 controller before)");

  printf("== heavy break-away at 0.3 / 0.5 / 1.0 m/s, start from rest, 10 s\n");
  const double sps2[] = {4225, 7037, 14075};
  const double fss2[] = {260, 300, 350, 400, 450};
  double trf = 9; int ff2 = 0, ff_tfu = 0, ff_tfu600 = 0; double maxu15 = 0;
  for (int fl = 0; fl < 2; fl++)
    for (unsigned i = 0; i < 3; i++)
      for (unsigned j = 0; j < 5; j++) {
        gr_t g = heavy(fl ? 15 : 3, fss2[j], fss2[j] - 20, sps2[i], 10.0, 400, 0);
        if (fss2[j] < 400 || !fl || sps2[i] > 10000) { if (g.lat_s > 0) ff2 = 1; if (g.trav < trf) trf = g.trav; }
        else if (g.latch_end) ff_tfu++;
        if (fl && fss2[j] <= 350 && sps2[i] < 10000 && g.maxu > maxu15) maxu15 = g.maxu;
      }
  printf("     flags 15, break-away >= TACH_FAULT_U (400) at 0.3/0.5 m/s, no edge while stuck: %d of 4 end in the no-reading guard; with TACH_FAULT_U 600:\n", ff_tfu);
  for (unsigned i = 0; i < 2; i++) for (unsigned j = 3; j < 5; j++) {
    gr_t g = heavy(15, fss2[j], fss2[j] - 20, sps2[i], 10.0, 600, 0);
    if (g.lat_s > 0 || g.trav < 0.85) ff_tfu600++;
  }
  CHECK(!ff2 && trf >= 0.8, "heavy break-away 260..450 at 0.3/0.5/1.0 m/s (flags 3; flags 15 below TACH_FAULT_U): starts, travel >= 80 %, never FF (an earlier development image, flags 15: max 250, latched, travel 0)");
  CHECK(maxu15 > 330, "flags 15, break-away 260..350 at 0.3/0.5 m/s: the effort passes the 250 kick ceiling (ff + P + integral are not capped)");
  CHECK(ff_tfu600 == 0, "flags 15, break-away 400..450 at 0.3/0.5 m/s: starts once TACH_FAULT_U is above the break-away (the no-reading bound, a parameter)");

  printf("== heavy break-away at 0.06 m/s (payload start, flags 3 / 15)\n");
  double tr06 = 9; int ff06 = 0;
  for (int fl = 0; fl < 2; fl++) for (unsigned j = 5; j < 8; j++) {
    gr_t g = heavy(fl ? 15 : 3, fss[j], fss[j] - 20, 845, 10.0, 400, 0);
    if (g.lat_s > 0) ff06 = 1;
    if (g.trav < tr06) tr06 = g.trav;
  }
  CHECK(!ff06 && tr06 >= 0.4, "payload start at 0.06 m/s, break-away 260..350, flags 3/15: starts, never FF, travel >= 40 % (flags 3: the ki ramp)");

  printf("== ground slow-stall plant (events every 2 s, break-away 117..226), 21 s, 4 seeds\n");
  {
    const fric_t smooth = {100, 6, 94, 300};
    const fric_t sticky = {135, 35, 97, 1000};
    uint8_t fls[3] = {3, 11, 15};
    double spv[2] = {-845, -1408}, worst = 9; int lat_any = 0;
    for (int a = 0; a < 3; a++) for (int b = 0; b < 2; b++) {
      double lat = 0, trav = 0;
      for (int k = 1; k <= 4; k++) {
        setup(smooth, sticky, 0, fls[a], 400, (uint64_t)(100 + k));
        run(0, 0.5, NULL);
        P.ev_every = 2.0; P.ev_fs_lo = 117; P.ev_fs_var = 109; P.rock_stuck_s = ROCK_STUCK; P.ev_tau = EV_TAU;
        P.ev_at = t_now + 3.0; P.ev_sp = fabs(spv[b]);
        g_keep_u = 1; g_u_keep = 0;
        for (int s = 0; s < 2100; s++) {
          g_keep_u = 1; run(spv[b], 0.010, NULL); g_keep_u = 0;
          if (S.faults & SC_F_TACH) lat += 0.01;
          trav += P.v * 0.01;
        }
      }
      printf("     flags %2u sp %5.0f: FF-only %5.2f s of 84 s, travel %.2f of commanded\n", fls[a], spv[b], lat, trav / (spv[b] * 84.0));
      if (lat > 0) lat_any = 1;
      if (trav / (spv[b] * 84.0) < worst) worst = trav / (spv[b] * 84.0);
    }
    CHECK(!lat_any && worst >= 0.85, "ground slow-stall plant, flags 3/11/15, 0.06/0.10 m/s: never FF-only, travel >= 85 % (an earlier development image, flags 3: FF 68 of 84 s, travel 0.09)");
  }

  printf("== no-progress report (reg 161) on a braked track, flags 3 / 15, 0.06 / 0.3 / 0.5 m/s\n");
  {
    int ok = 1;
    const double bsp[3] = {845, 4225, 7037};
    for (int fl = 0; fl < 2; fl++) for (int i = 0; i < 3; i++) {
      gr_t g = heavy(fl ? 15 : 3, 5000, 5000, bsp[i], 4.0, 400, 1);
      printf("     braked, flags %2u %.2f m/s: reports %d, report now %u, max |u| %3.0f, FF %4.2f s\n", fl ? 15 : 3, bsp[i] / 14075.0, g.np_cnt, S.np, g.maxu, g.lat_s);
      if (g.np_cnt < 1) ok = 0;
    }
    CHECK(ok, "braked track: the no-progress report counts it (reg 161), flags 3 and 15, 0.06/0.3/0.5 m/s");
    CHECK(np_moving == 0, "no report on the steady heavy loads that travel >= 90 % (flags 15, 0.01..0.10 m/s)");
  }
  printf("== heavy rocking stick-slip (break-away 230..330 / 280..400, rocking while stopped), 12 seeds x 21 s\n");
  {
    hr_t h[HR_N]; int n = hr_run(h);
    for (int i = 0; i < n; i++)
      printf("     flags %2d %.2f m/s brk %d..: events %3d stop mean %.3f max %.2f s travel %.3f\n", h[i].fl, h[i].sp / 14075.0, h[i].lo, h[i].n, h[i].mean, h[i].max, h[i].trav);
    double bmax = 0;
    for (int i = 0; i < n; i++) if (h[i].fl == 15 && h[i].max > bmax) bmax = h[i].max;
    CHECK(bmax <= 0.46, "heavy rocking stick-slip, flags 15: every stop <= 0.46 s (an earlier development image: 1.94 s)");
  }
  printf("== one artefact reading (OK, sp + 6000 ERPM) while a chattering blocked track is pushed, flags 15\n");
  {
    int ok = 1;
    const double bsp[2] = {845, 2817};
    for (int i = 0; i < 2; i++) {
      double mean[2] = {0, 0};
      for (int inj = 0; inj < 2; inj++) {
        fric_t f = {5000, 0, 5000, 300};
        setup(f, f, 0, 15, 400, 11);
        P.rocks_off = 1; P.rock_stuck_s = ROCK_STUCK;
        g_keep_u = 1; g_u_keep = 0;
        for (int s2 = 0; s2 < 220; s2++) {
          if (inj && s2 == 120) g_inject = 6000.0f + (float)bsp[i];
          g_keep_u = 1; run(bsp[i], 0.010, NULL); g_keep_u = 0;
          if (s2 > 120) mean[inj] += fabs(g_u_keep) / 99.0;
        }
      }
      printf("     %.2f m/s: mean |u| over the next 1 s %.0f without, %.0f with the artefact\n", bsp[i] / 14075.0, mean[0], mean[1]);
      if (mean[1] < 0.95 * mean[0]) ok = 0;
    }
    CHECK(ok, "one artefact reading during a push: mean effort over the next 1 s within 5 % of no artefact (earlier development images: 246 vs 299 and 294 vs 369 at 0.06 m/s)");
  }
  if (fails) { printf("\n%d FAILURES\n", fails); return 1; }
  printf("\nALL PASS\n");
  return 0;
}
