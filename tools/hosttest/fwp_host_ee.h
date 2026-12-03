#include <stdint.h>
extern uint16_t ee_mem[510]; extern uint8_t ee_set[510];
extern int ee_writes, ee_fail_after, ee_write_error;
extern int ee_init_fail, ee_flag_reads, ee_flip_reads, ee_zero_reads, ee_reads;   /* 20005 */
extern int fo_stored, fo_fail, fo_writes; extern uint16_t fo_val;   /* 20006 */
void ee_erase(void);
