#include <stdint.h>
#include <setjmp.h>
#define DEE_FLASH_BASE  0x2800u
#define DEE_FLASH_WORDS (10u * 512u)          /* 2 banks x 5 pages x 512 instructions */
extern uint32_t dee_flash[DEE_FLASH_WORDS];  /* 24-bit words */
extern long     dee_ops;                     /* flash erase/program operations done */
extern long     dee_cut_at;                  /* >= 0: power fails when dee_ops reaches this */
extern int      dee_cut_tear;                /* 1: the cut row program lands only its first half */
extern jmp_buf  dee_cut_jmp;
void dee_flash_erase_all(void);
