/* Native test of F4: InputCapture.c IC1_ISR + IC_UpdatePeriods (extracted). */
#include <stdio.h>
#include <stdint.h>
#include <limits.h>
#include <stdbool.h>
#undef UINT_MAX
#define UINT_MAX 65535u  /* PIC24: 16-bit unsigned int */
#define MAX_NUM_IC_PINS 9
#define T4_TICKS_PER_MS 4
#define STALL_PROTECTION_CYCLES 5
#define __builtin_disi(x)
#define Nop()
#define NO 0
#define YES 1
static unsigned _IC1IF, _IC2IF, IC1BUF, IC2BUF, M1_DIRO, M2_DIRO;
#include "tach_extracted.c"
static int fails=0;
#define CHECK(c,m) do{ if(!(c)){printf("FAIL: %s\n",m);fails++;} else printf("ok  : %s\n",m);}while(0)
static uint32_t t5=0;      /* Timer5 in 16 us ticks, 16-bit wrap */
static double now_ms=0;
static void advance(double ms){ /* main loop every 1 ms, T4 at 3951 Hz */
  for(double x=0;x<ms;x+=1.0){ now_ms+=1.0; static double acc=0; acc+=3.951; while(acc>=1){time++;acc-=1;} t5+=(uint32_t)(1000/16); IC_UpdatePeriods(); } }
static void edge(void){ IC1BUF=t5&0xFFFF; IC1_ISR(); }
static int rpm(void){ uint32_t p=periods[0]; uint32_t t=1250000/p-19; return (int)(t>>1); }
int main(void){
  timeouts[0]=250; periods[0]=UINT_MAX-1; /* as IC_Init does now */
  measuredMotorDirection[0]=0; M1_DIRO=0;
  CHECK(rpm()==0,"boot: 0 RPM before first edge (no divide by 0)");
  /* motor running: edge every 5 ms */
  for(int i=0;i<40;i++){ edge(); advance(5); }
  printf("     running period=%u rpm=%d\n",periods[0],rpm());
  CHECK(periods[0]>300 && periods[0]<320,"running: period ~312 ticks (5 ms)");
  /* hard stop: no more edges */
  double tstop=now_ms; while(periods[0]!=UINT_MAX-1 && now_ms-tstop<6000) advance(1);
  printf("     stale cleared after %.0f ms\n", now_ms-tstop);
  CHECK(now_ms-tstop>=240 && now_ms-tstop<=270,"stale period cleared ~253 ms after the last edge (20002: ~5060 ms)");
  /* restart after 2 s: first edge must not produce a bogus period */
  advance(2000); edge(); CHECK(periods[0]==UINT_MAX && rpm()==0,"first edge after stale reports 0 RPM (no bogus interval)");
  advance(5); edge(); CHECK(periods[0]>300&&periods[0]<320,"second edge measures again");
  /* slow motion: edge every 200 ms must not be zeroed */
  int zeroed=0; for(int i=0;i<20;i++){ advance(200); edge(); if(periods[0]==UINT_MAX-1) zeroed++; }
  CHECK(zeroed==0,"edges every 200 ms keep a valid period (no false stale)");
  printf("     slow period=%u rpm=%d\n",periods[0],rpm());
  printf(fails?"\n%d FAILURES\n":"\nALL PASS\n",fails); return fails!=0;
}
