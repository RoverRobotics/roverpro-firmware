/* 2.0.9: UART reject paths.  The real F1/F2/F3 parser (link_extracted.c from device_robot_motor.c)
 * + src/fw_params.c on the simulated PIC24 UART of test_link_v2.c: an inter-byte timeout, a
 * FERR byte or an OERR flush between the frames of an armed command or of a 241/242/243
 * parameter write must disarm / cancel it, as a bad-checksum frame always did. */
#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#define XbeeTest
#define True 1
#define XbeeTest_BufferLength 6
#define XbeeTest_StateIdle 0
#define XbeeTest_StateProcessing 1
#define P1_Read_Register 10
#define P1_Fan_Command 20
#define P1_Low_Speed_Set 240
#define P1_Calibration_Flipper 250
#define P1_Restart 230
int XbeeTest_State=XbeeTest_StateIdle; int16_t XbeeTest_Buffer[6]; int XbeeTest_BufferArrayPointer=0; int XbeeTest_Temp;
int16_t Xbee_MOTOR_VELOCITY[3]; uint8_t Xbee_Incoming_Cmd[2]; int Xbee_gNewData=0; uint8_t Xbee_StartBit=253;
uint8_t Xbee_SIDE_FAN_SPEED, Xbee_SIDE_FAN_NEW, Xbee_Low_Speed_mode, Xbee_Calibration;
int Xbee_FanSpeedTimerEnabled; long Xbee_FanSpeedTimerCount;
/* --- simulated hardware --- */
struct { unsigned OERR, FERR, PERR, URXDA; } U1STAbits;
struct { unsigned U1RXIF; } IFS0bits;
static uint8_t fifo[4]; static uint8_t ferr[4]; static int fn=0;
static uint16_t ticks=0; uint16_t IC_ticks16(void){ return ticks; }
static int resets=0;
#define HW_RESET() (resets++)
static void upd(void){ U1STAbits.URXDA = fn>0; U1STAbits.FERR = fn>0 ? ferr[0] : 0; }
static int rxreg(void){ int v=fifo[0]; memmove(fifo,fifo+1,3); memmove(ferr,ferr+1,3); fn--; upd(); return v; }
#define U1RXREG rxreg()
#include "fw_params.h"
#include "fwp_host_ee.h"
#include "link_extracted.c"
/* when OERR is cleared the hardware empties the FIFO; emulate by wrapper */
static void hw_push(uint8_t b, int fe){ if(fn==4){ U1STAbits.OERR=1; return;} fifo[fn]=b; ferr[fn]=fe; fn++; upd(); }
static void isr(void){ Motor_U1RXInterrupt(); if(!U1STAbits.OERR && fn==0) upd(); }
static void send(const uint8_t *f, int n){ for(int i=0;i<n;i++){ hw_push(f[i],0); ticks+=1; isr(); } }
static void frame(uint8_t *f, int L,int R,int F,int cmd,int val){ f[0]=253;f[1]=L;f[2]=R;f[3]=F;f[4]=cmd;f[5]=val; f[6]=255-((L+R+F+cmd+val)%255); }
static int fails=0;
#define CHECK(c,msg) do{ if(!(c)){ printf("FAIL: %s (line %d)\n",msg,__LINE__); fails++; } else printf("ok  : %s\n",msg);}while(0)
static void reset_state(void){ link_stray_counted=0; XbeeTest_State=0; XbeeTest_BufferArrayPointer=0; Xbee_gNewData=0; link_frame_reject_count=0; link_uart_error_count=0;
  Xbee_Calibration=0; Xbee_Low_Speed_mode=0; resets=0; link_arm_count=0; link_arm_cmd=0; fn=0; U1STAbits.OERR=0; upd(); memset(Xbee_MOTOR_VELOCITY,0,6); }
static uint16_t reg(uint8_t r){ uint8_t h; uint16_t v=fwp_register(r,&h); return h?v:0x8000u; }
static void pf(int cmd,int val){ uint8_t f[7]; frame(f,125,125,125,cmd,val); send(f,7); }
int main(void){
  uint8_t f[7];
  ee_erase(); fwp_load();
  printf("== UART reject paths disarm armed commands and cancel parameter writes\n");
  reset_state(); pf(240,1); pf(240,1);
  { uint8_t p[3]={253,125,125}; send(p,3); ticks+=60; }
  pf(240,1);
  CHECK(Xbee_Low_Speed_mode==0, "case 1: a 240 does not fire across an inter-byte timeout between its 2nd and 3rd frame (before the fix: fired)");
  reset_state(); pf(240,1); pf(240,1); frame(f,125,125,125,240,1); f[6]^=1; send(f,7); pf(240,1);
  CHECK(Xbee_Low_Speed_mode==0, "case 1b: ... nor across a bad-checksum frame (reference, always so)");
  reset_state(); pf(240,1); pf(240,1); frame(f,125,125,125,10,40); for(int i=0;i<7;i++){ hw_push(f[i], i==3); ticks+=1; isr(); } pf(240,1);
  CHECK(Xbee_Low_Speed_mode==0, "case 1c: ... nor across a frame with a FERR byte (before the fix: fired)");
  reset_state(); pf(240,1); pf(240,1); frame(f,125,125,125,240,1); for(int i=0;i<7;i++){ hw_push(f[i], i==0); ticks+=1; isr(); } pf(240,1);
  CHECK(Xbee_Low_Speed_mode==0, "case 1d: ... nor when the FERR byte was the 0xFD of a frame (the parser was idle)");
  reset_state(); pf(240,1); pf(240,1); for(int i=0;i<5;i++) hw_push(0x55,0); isr(); pf(240,1);
  CHECK(Xbee_Low_Speed_mode==0 && link_uart_error_count>0, "case 1e: ... nor across an OERR flush (before the fix: fired)");
  reset_state(); pf(240,1); pf(240,1); pf(240,1);
  CHECK(Xbee_Low_Speed_mode==1, "case 1f: three clean 240 frames still fire");
  reset_state(); uint16_t before=fwp_val[FWP_KS_R];
  pf(241,FWP_KS_R); pf(242,0x02); frame(f,125,125,125,10,40); for(int i=0;i<7;i++){ hw_push(f[i], i==2); ticks+=1; isr(); } pf(243,0xBC); fwp_service();
  CHECK(fwp_val[FWP_KS_R]==before, "case 2: a FERR-damaged frame between 242 and 243 cancels the parameter write (before the fix: KS_R written)");
  ee_erase(); fwp_load(); reset_state(); uint16_t ksr=fwp_val[FWP_KS_R], ksl=fwp_val[FWP_KS_L];
  pf(241,FWP_KS_R); pf(242,0x03);
  frame(f,125,125,125,241,FWP_KS_L); for(int i=0;i<7;i++){ hw_push(f[i], i==4); ticks+=1; isr(); }
  frame(f,125,125,125,242,0x01); for(int i=0;i<7;i++){ hw_push(f[i], i==4); ticks+=1; isr(); }
  pf(243,0x2C); fwp_service();
  printf("     case 3: host meant KS_L=300; KS_R %u -> %u, KS_L %u -> %u\n",ksr,fwp_val[FWP_KS_R],ksl,fwp_val[FWP_KS_L]);
  CHECK(fwp_val[FWP_KS_R]==ksr && fwp_val[FWP_KS_L]==ksl, "case 3: two FERR-lost frames do not splice two parameter writes (before the fix: KS_R 812)");
  /* a frame whose 0xFD is lost without a UART error leaves 6 bytes in the idle state */
  ee_erase(); fwp_load(); reset_state(); ksr=fwp_val[FWP_KS_R]; ksl=fwp_val[FWP_KS_L];
  pf(241,FWP_KS_R); pf(242,0x03);
  frame(f,125,125,125,241,FWP_KS_L); send(f+1,6);
  frame(f,125,125,125,242,0x01); send(f+1,6);
  pf(243,0x2C); fwp_service();
  printf("     case 5: host meant KS_L=300, B's 241/242 lost their 0xFD; KS_R %u -> %u, KS_L %u -> %u, rejects %u\n",ksr,fwp_val[FWP_KS_R],ksl,fwp_val[FWP_KS_L],link_frame_reject_count);
  CHECK(fwp_val[FWP_KS_R]==ksr && fwp_val[FWP_KS_L]==ksl && link_frame_reject_count>0, "case 5: two frames that lost their 0xFD (no UART error) do not splice a parameter write (before the fix: KS_R 812)");
  reset_state(); pf(240,1); pf(240,1); frame(f,150,150,125,10,40); send(f+1,6); pf(240,1);
  CHECK(Xbee_Low_Speed_mode==0, "case 6: a 240 does not fire across a frame that lost its 0xFD (before the fix: fired)");
  reset_state(); pf(240,1); { uint8_t z=0x00; send(&z,1); } pf(240,1); pf(240,1);
  CHECK(Xbee_Low_Speed_mode==0, "case 7: a stray byte between armed frames disarms (3 fresh frames needed)");
  reset_state(); pf(240,1); pf(240,1); pf(240,1);
  CHECK(Xbee_Low_Speed_mode==1, "case 7b: back-to-back clean frames (as librover pack_command writes them) still fire");
  /* reg 96 counts one reject per incident, not one per stray byte (before: +2..+7 per USB split,
   * +1..+6 at a mid-frame boot); every stray byte still disarms (cases 6/7 above) */
  { int split_ok=1, boot_ok=1, lost_ok=1; unsigned worst_split=0, worst_boot=0;
    for(int p=1;p<=6;p++){
      reset_state(); frame(f,130,120,125,10,40);
      send(f,p); ticks+=60; send(f+p,7-p);              /* a > 10 ms gap inside a frame (USB split) */
      for(int i=0;i<4;i++) pf(10,40);
      if(link_frame_reject_count>worst_split) worst_split=link_frame_reject_count;
      if(link_frame_reject_count!=1 || Xbee_gNewData!=4) split_ok=0;
      reset_state(); frame(f,130,120,125,10,40);
      send(f+p,7-p);                                     /* the board starts listening at byte p of a frame */
      for(int i=0;i<3;i++) pf(10,40);
      if(link_frame_reject_count>worst_boot) worst_boot=link_frame_reject_count;
      if(link_frame_reject_count!=1 || Xbee_gNewData!=3) boot_ok=0;
    }
    reset_state(); pf(10,40); frame(f,130,120,125,10,40); send(f+1,6); pf(10,40); frame(f,131,120,125,10,40); send(f+1,6); pf(10,40);
    if(link_frame_reject_count!=2 || Xbee_gNewData!=3) lost_ok=0;
    printf("     case 8: reg 96 per USB split (gap after byte 1..6): max +%u; per mid-frame start: max +%u; two lost-0xFD frames: +%u\n",worst_split,worst_boot,link_frame_reject_count);
    CHECK(split_ok, "case 8: a USB split inside a frame (> 10 ms gap after any byte) counts one reject (before the fix: +2..+7), the next frames are accepted");
    CHECK(boot_ok, "case 9: listening from the middle of a frame (boot while the host streams) counts one reject (before the fix: +1..+6)");
    CHECK(lost_ok, "case 10: each frame that lost its 0xFD counts once, a good frame in between starts a new incident");
  }
  ee_erase(); fwp_load(); reset_state();
  pf(241,FWP_KS_L); pf(242,0x01); pf(243,0x2C); fwp_service();
  CHECK(fwp_val[FWP_KS_L]==300, "case 4: a clean 241/242/243 write still works (KS_L 300)");
  if (fails) { printf("\n%d FAILURES\n", fails); return 1; }
  printf("\nALL PASS\n");
  return 0;
}
