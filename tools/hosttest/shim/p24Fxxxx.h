/* Host stand-in for the PIC24F device header, only what "DEE Emulation
 * 16-bit.c" touches.  Program memory is modelled in dee_flash_sim.c. */
#ifndef HOST_P24FXXXX_H
#define HOST_P24FXXXX_H
extern unsigned int TBLPAG;
extern unsigned int NVMCON;
#define Nop() do{}while(0)
#define SET_AND_SAVE_CPU_IPL(save, ipl) do{ (save) = 0; (void)(ipl); }while(0)
#define RESTORE_CPU_IPL(save) do{ (void)(save); }while(0)
#define __builtin_tbladdress(p) 0x2800UL       /* emulationPages, as in the 20004/20005 maps */
#endif
