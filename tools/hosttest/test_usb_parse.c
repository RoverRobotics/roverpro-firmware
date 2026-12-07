/* 2.0.9: the USB OUT-packet register parser of main.c ProcessIO.  The loop is extracted
 * verbatim (extract_usb.py) and run with the real register table (registers.h X-macro) on
 * 255-byte global buffers as in main.c, under ASan.  Before 2.0.9 the parser bounded everything by 0xFFFF and
 * walked to a terminator whatever the host sent: read requests wrote past InPacket, a short
 * packet replayed register writes from stale bytes of an earlier packet. */
#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#define DEVICE_READ 0x8000
#define DEVICE_WRITE 0x0000
#define SYNC 1
#define NO_SYNC 0
#define OUT_PACKET_LENGTH 0xFFFF
#define IN_PACKET_LENGTH 0xFFFF
#define PACKET_TERMINATOR 0xFFFF
#define DEVICE_GENERIC 0
#define DEVICE_CARRIER 0
#define DEVICE_MOTOR 0
#define DEVICE_OCU 0
#define DEVICE_ARM_BASE 0
#define DEVICE_ARM_SHOLDER 0
#define DEVICE_ARM_HAND 0
#define DEVICE_ARM_TURRET 0
#define DEVICE_MOTOR_SHOLDER 0
#define DEVICE_ARM 0
#define DEVICE_OCU_JOYSTICK 0
#define DEVICE_PTZ_BASE 0
#define DEVICE_PTZ_ROTATION 0
#define DEVICE_ARM_LINK2 0
#define DEVICE_HITCH 0
#define DEVICE_BOOM_CAM 0
#define DEVICE_INITIATOR 0
typedef unsigned char BYTE; typedef unsigned short WORD;
struct REGISTER { uint16_t size; int a, b, c; void *ptr; };
#define REGISTER_START()
#define REGISTER( a, b, c, d, e )    e a;
#define REGISTER_END()
#include "registers.h"
#undef REGISTER_START
#undef REGISTER
#undef REGISTER_END
#define REGISTER_START()            struct REGISTER registers[] = {
#define REGISTER( a, b, c, d, e )   {sizeof(e),d,c,b,&a},
#define REGISTER_END()              {0} };
#include "registers.h"
int gRegisterCount = 0, gNewData = 0;
uint8_t OutPacket[0xff];
uint8_t InPacket[0xff];
static uint16_t rx_len;                       /* bytes the USB stack received */
static int USBGenericOutHandle = 1;
#define USBHandleGetLength(h) (rx_len)
static uint16_t in_len;
static void process(void)
{
  uint16_t n = 0, cur_word, reg_index, reg_size, i = 0, out_len = 0;
  (void)out_len;
#include "usb_parse_extracted.c"
crapout5:
  in_len = i;
}
static int fails = 0;
#define CHECK(c, m) do { if (!(c)) { printf("FAIL: %s\n", m); fails++; } else printf("ok  : %s\n", m); } while (0)
static int reg_of(void *p) { for (int r = 0; r < gRegisterCount; r++) if (registers[r].ptr == p) return r; return -1; }
static int put_write(uint8_t *b, int k, int r, const void *d, int sz) { b[k] = r & 0xff; b[k + 1] = r >> 8; memcpy(b + k + 2, d, sz); return k + 2 + sz; }
int main(void)
{
  while (registers[gRegisterCount].ptr) gRegisterCount++;
  int vel = reg_of(&REG_MOTOR_VELOCITY), k;
  printf("== USB OUT-packet parser (main.c ProcessIO), %d registers\n", gRegisterCount);
  /* 1: a well-formed packet: write REG_MOTOR_VELOCITY, terminator */
  int16_t v[3] = {100, -100, 0};
  memset(OutPacket, 0, sizeof OutPacket);
  k = put_write(OutPacket, 0, vel, v, sizeof v); OutPacket[k] = 0xff; OutPacket[k + 1] = 0xff; rx_len = (uint16_t)(k + 2);
  process();
  CHECK(REG_MOTOR_VELOCITY.left == 100 && REG_MOTOR_VELOCITY.right == -100, "a well-formed write packet sets the register");
  /* 2: an earlier packet left a velocity write in the buffer; a new 2-byte packet without a
   * terminator must not replay it */
  int16_t w[3] = {900, 900, 0};
  memset(OutPacket, 0, sizeof OutPacket);
  k = put_write(OutPacket, 0, vel, v, sizeof v);
  k = put_write(OutPacket, k, vel, w, sizeof w); OutPacket[k] = 0xff; OutPacket[k + 1] = 0xff;
  REG_MOTOR_VELOCITY.left = REG_MOTOR_VELOCITY.right = 0;
  rx_len = 8;                                   /* this packet: only the first write */
  process();
  printf("     short packet, stale bytes behind it: velocity %d %d\n", REG_MOTOR_VELOCITY.left, REG_MOTOR_VELOCITY.right);
  CHECK(REG_MOTOR_VELOCITY.left == 100 && REG_MOTOR_VELOCITY.right == -100,
        "a packet is parsed up to its received length only: stale register writes behind it are not replayed (before: 900/900)");
  /* 3: read requests whose answers exceed the 255-byte IN buffer (before: ASan write overflow) */
  int big = 0; for (int r = 0; r < gRegisterCount; r++) if (registers[r].size > registers[big].size) big = r;
  for (k = 0; k + 1 < (int)sizeof OutPacket; k += 2) { uint16_t q = DEVICE_READ | big; OutPacket[k] = q & 0xff; OutPacket[k + 1] = q >> 8; }
  rx_len = sizeof OutPacket;
  process();
  CHECK(in_len <= sizeof InPacket, "read requests: the answer stays within InPacket (before: wrote past it, ASan)");
  /* 4: no terminator, full buffer of writes to register 0: never reads past OutPacket */
  memset(OutPacket, 0, sizeof OutPacket); rx_len = 0xFFFF;   /* a bogus length is clamped */
  process();
  CHECK(1, "a full packet without a terminator and a bogus length: no read past OutPacket (before: ASan read overflow)");
  if (fails) { printf("\n%d FAILURES\n", fails); return 1; }
  printf("\nALL PASS\n");
  return 0;
}
