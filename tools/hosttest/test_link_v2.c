/* 20004: parameter write / save / defaults through the real F1/F2/F3 parser
 * (link_extracted.c from device_robot_motor.c) + src/fw_params.c. */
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
static void reset_state(void){ XbeeTest_State=0; XbeeTest_BufferArrayPointer=0; Xbee_gNewData=0; link_frame_reject_count=0; link_uart_error_count=0;
  Xbee_Calibration=0; Xbee_Low_Speed_mode=0; resets=0; link_arm_count=0; link_arm_cmd=0; fn=0; U1STAbits.OERR=0; upd(); memset(Xbee_MOTOR_VELOCITY,0,6); }
static uint16_t reg(uint8_t r){ uint8_t h; uint16_t v=fwp_register(r,&h); return h?v:0x8000u; }
static void pf(int cmd,int val){ uint8_t f[7]; frame(f,125,125,125,cmd,val); send(f,7); }
int main(void){
  uint8_t f[7];
  ee_erase(); fwp_load(); reset_state();
  /* write KS_R = 0x02BC (700) */
  pf(241,FWP_KS_R); pf(242,0x02); pf(243,0xBC); fwp_service();
  CHECK(fwp_val[FWP_KS_R]==700 && (reg(106)&0xFF)==FWP_W_OK,"frames FD 7D 7D 7D F1 03 cs / F2 02 / F3 BC write KS_R=700");
  /* a cmd 10 poll between hi and lo aborts */
  pf(241,FWP_KS_R); pf(242,0x01); pf(10,40); pf(243,0x00); fwp_service();
  CHECK(fwp_val[FWP_KS_R]==700 && (reg(106)&0xFF)==FWP_W_ABORTED,"poll between hi and lo: aborted");
  /* corrupted frame between hi and lo aborts */
  pf(241,FWP_KS_R); pf(242,0x01); frame(f,125,125,125,243,0x00); f[6]^=1; send(f,7); pf(243,0x00); fwp_service();
  CHECK(fwp_val[FWP_KS_R]==700,"bad-checksum frame inside the sequence: nothing written");
  /* motors not neutral */
  { uint8_t g2[7]; pf(241,FWP_KS_R); frame(g2,130,125,125,242,0x01); send(g2,7); pf(243,0x00); fwp_service();
    CHECK(fwp_val[FWP_KS_R]==700 && (reg(106)&0xFF)==FWP_W_NOT_NEUTRAL,"motor byte 130 in the hi frame: refused"); }
  /* save arming */
  pf(244,0xA5); pf(244,0xA5); fwp_service();
  CHECK(fwp_ee_read(FWP_EE_BASE)==0xFFFFu,"save: 2 frames do nothing");
  pf(244,0xA5); fwp_service();
  CHECK(fwp_ee_read(FWP_EE_BASE)==FWP_LAYOUT_WORD && fwp_ee_read(FWP_EE_BASE+1+FWP_KS_R)==700,"save: 3rd identical frame writes the table");
  { int w=ee_writes; fwp_set(FWP_KP,111); pf(244,0xA5); pf(244,0xA5); pf(244,0xA5); fwp_service();
    CHECK(ee_writes==w,"held save command does not re-fire"); }
  pf(10,40); pf(244,0xA5); pf(244,0xA5); pf(244,0xA5); fwp_service();
  CHECK(fwp_ee_read(FWP_EE_BASE+1+FWP_KP)==111,"re-fires after a different frame");
  fwp_set(FWP_KP,112); pf(244,0x00); pf(244,0x00); pf(244,0x00); fwp_service();
  CHECK(fwp_ee_read(FWP_EE_BASE+1+FWP_KP)==111,"save with wrong key: ignored");
  { uint8_t g3[7]; frame(g3,126,125,125,244,0xA5); send(g3,7); send(g3,7); send(g3,7); fwp_service();
    CHECK(fwp_ee_read(FWP_EE_BASE+1+FWP_KP)==111,"save while a motor byte is not 125: ignored"); }
  /* defaults arming */
  pf(245,0x5A); pf(245,0x5A); fwp_service(); CHECK(fwp_val[FWP_KS_R]==700,"defaults: 2 frames do nothing");
  pf(245,0x5A); fwp_service(); CHECK(fwp_val[FWP_KS_R]==fwp_meta[FWP_KS_R].def,"defaults: 3rd frame restores RAM defaults");
  /* existing armed commands unaffected */
  reset_state(); pf(240,1); pf(240,1); CHECK(Xbee_Low_Speed_mode==0,"240 x2 still ignored"); pf(240,1); CHECK(Xbee_Low_Speed_mode==1,"240 x3 still enters closed loop");
  reset_state(); pf(241,3); pf(242,0); pf(240,1); pf(240,1); pf(240,1); CHECK(Xbee_Low_Speed_mode==1,"param frames do not disturb 240 arming afterwards");
  /* fuzz: random bytes never write a parameter or save */
  { srand(7); ee_erase(); fwp_load(); reset_state(); uint16_t snap[FWP_COUNT]; memcpy(snap,fwp_val,sizeof snap); int changed=0;
    for(long n=0;n<2000000;n++){ hw_push(rand()&0xFF,(rand()%997)==0); ticks+=(rand()%50==0)?60:1; isr(); if((n&63)==0) if(fwp_service()) changed++; }
    fwp_service();
    printf("fuzz: %u frames accepted, writes counted %u, table changes %d, DEE writes %d\n", Xbee_gNewData, reg(108), changed, ee_writes);
    CHECK(memcmp(snap,fwp_val,sizeof snap)==0 && ee_writes==0,"fuzz 2M random bytes: no parameter changed, nothing saved"); }
  printf(fails? "\n%d FAILURES\n":"\nALL PASS\n", fails); return fails!=0;
}
