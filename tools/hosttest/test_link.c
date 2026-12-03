/* Native test of the F1/F2/F3 RX parser extracted verbatim from
 * device_robot_motor.c, with a simulated PIC24 UART (4-deep FIFO + OERR/FERR). */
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
int main(void){
  uint8_t f[7]; int g;
  reset_state(); frame(f,250,0,125,10,40); send(f,7);
  CHECK(Xbee_gNewData==1 && Xbee_MOTOR_VELOCITY[0]==1000 && Xbee_MOTOR_VELOCITY[1]==-1000 && Xbee_MOTOR_VELOCITY[2]==0,"valid driver frame accepted");
  CHECK(Xbee_Incoming_Cmd[0]==10 && Xbee_Incoming_Cmd[1]==40,"read-register request latched");
  /* F2 */
  reset_state(); uint8_t z[7]={253,0,0,0,0,0,0}; send(z,7);
  CHECK(Xbee_gNewData==0 && link_frame_reject_count==1,"all-zero frame rejected");
  reset_state(); frame(f,0,125,125,10,4); f[1]=255; f[6]=255-((255+125+125+10+4)%255); send(f,7);
  CHECK(Xbee_gNewData==0,"L=255 (0x00->0xFF flip) rejected even with valid checksum");
  reset_state(); uint8_t ff[7]={253,255,255,255,255,255,255}; send(ff,7);
  CHECK(Xbee_gNewData==0,"all-0xFF frame rejected");
  reset_state(); frame(f,251,125,125,10,4); send(f,7); CHECK(Xbee_gNewData==0,"L=251 rejected");
  reset_state(); frame(f,0,125,125,10,4); send(f,7); CHECK(Xbee_gNewData==1 && Xbee_MOTOR_VELOCITY[0]==-1000,"L=0 full reverse still accepted (legal)");
  reset_state(); frame(f,125,125,125,10,0); f[6]^=1; send(f,7); CHECK(Xbee_gNewData==0 && link_frame_reject_count==1,"bad checksum rejected");
  /* F1 resync on inner 0xFD: lose byte 1 of a frame, then a good frame */
  reset_state(); frame(f,125,125,125,10,253); /* val = 0xFD inside data */
  { uint8_t bad[6]={253,125,125,10,253,f[6]}; send(bad,6); }
  frame(f,130,120,125,10,2); send(f,7);
  CHECK(Xbee_MOTOR_VELOCITY[0]==40 && Xbee_MOTOR_VELOCITY[1]==-40,"resync after dropped byte (inner 0xFD / start search)");
  /* F1 inter-byte timeout */
  reset_state(); frame(f,130,125,125,10,2); send(f,4); ticks+=50; frame(f,140,125,125,10,2); send(f,7);
  CHECK(Xbee_MOTOR_VELOCITY[0]==120 && link_frame_reject_count==1,"partial frame dropped after >10 ms gap, next frame OK");
  reset_state(); frame(f,130,125,125,10,2); send(f,4); ticks+=30; send(f+4,3);
  CHECK(Xbee_MOTOR_VELOCITY[0]==40,"8 ms gap inside frame still accepted");
  /* F1 overrun */
  reset_state(); frame(f,130,125,125,10,2); for(int i=0;i<7;i++) hw_push(f[i],0); /* 7 bytes, no ISR -> OERR */
  CHECK(U1STAbits.OERR==1,"overrun produced");
  isr(); CHECK(U1STAbits.OERR==0 && link_uart_error_count==1,"OERR cleared by ISR");
  frame(f,140,125,125,10,2); send(f,7); CHECK(Xbee_MOTOR_VELOCITY[0]==120,"link alive after overrun");
  /* F1 drain: 3 bytes queued before one interrupt */
  reset_state(); frame(f,150,125,125,10,2); hw_push(f[0],0);hw_push(f[1],0);hw_push(f[2],0); isr(); for(int i=3;i<7;i++){hw_push(f[i],0); isr();}
  CHECK(Xbee_MOTOR_VELOCITY[0]==200,"multiple queued bytes drained in one ISR");
  /* FERR */
  reset_state(); frame(f,150,125,125,10,2); for(int i=0;i<3;i++){hw_push(f[i],0);isr();} hw_push(f[3],1); isr(); send(f+4,3);
  CHECK(Xbee_gNewData==0 && link_uart_error_count==1,"framing error drops the frame");
  frame(f,160,125,125,10,2); send(f,7); CHECK(Xbee_MOTOR_VELOCITY[0]==280,"next frame after FERR OK");
  /* F3 arming */
  reset_state(); frame(f,125,125,125,250,250); send(f,7); send(f,7);
  CHECK(Xbee_Calibration==0,"calibration not triggered after 2 frames");
  send(f,7); CHECK(Xbee_Calibration==1,"calibration triggered on 3rd identical frame");
  Xbee_Calibration=0; send(f,7); send(f,7); send(f,7); CHECK(Xbee_Calibration==0,"held command does not re-fire");
  frame(f,125,125,125,10,40); send(f,7); frame(f,125,125,125,250,250); send(f,7);send(f,7);send(f,7);
  CHECK(Xbee_Calibration==1,"re-fires after an intervening different frame");
  reset_state(); frame(f,125,125,125,250,250); send(f,7); send(f,7); frame(f,125,125,125,10,40); send(f,7); frame(f,125,125,125,250,250); send(f,7);
  CHECK(Xbee_Calibration==0,"interleaved frame disarms");
  reset_state(); frame(f,126,125,125,250,250); send(f,7);send(f,7);send(f,7); CHECK(Xbee_Calibration==0,"not armed while motors non-neutral");
  reset_state(); frame(f,125,125,125,240,1); send(f,7); CHECK(Xbee_Low_Speed_mode==0,"240 single frame ignored");
  send(f,7); send(f,7); CHECK(Xbee_Low_Speed_mode==1,"240 x3 sets low-speed mode");
  reset_state(); frame(f,125,125,125,230,0); send(f,7); send(f,7); CHECK(resets==0,"230 x2 no reset");
  send(f,7); CHECK(resets==1,"230 x3 resets");
  reset_state(); frame(f,125,125,125,230,0); send(f,7); send(f,7); f[6]^=1; send(f,7); frame(f,125,125,125,230,0); send(f,7);
  CHECK(resets==0,"bad frame in between disarms reset");
  /* fuzz: random bytes must never set motors from an invalid frame */
  srand(1); reset_state(); g=0;
  for(long n=0;n<2000000;n++){ uint8_t b=rand()&0xFF; int before=Xbee_gNewData; hw_push(b,(rand()%997)==0); ticks+=(rand()%50==0)?60:1; isr();
     if(Xbee_gNewData!=before){ g++; uint8_t L=XbeeTest_Buffer[0],R=XbeeTest_Buffer[1],F=XbeeTest_Buffer[2];
        if(L>250||R>250||F>250){ printf("FAIL fuzz accepted >250\n"); fails++; break; } } }
  printf("fuzz: %d random frames accepted, resets=%d, rejects=%u, uart errs=%u\n", g, resets, link_frame_reject_count, link_uart_error_count);
  CHECK(1,"fuzz: no accepted frame had a motor byte > 250");
  printf(fails? "\n%d FAILURES\n":"\nALL PASS\n", fails); return fails!=0;
}
