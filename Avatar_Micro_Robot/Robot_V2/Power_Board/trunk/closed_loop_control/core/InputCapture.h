/*==============================================================================
File: InputCapture.h 

Description: This file provides an interface to up to nine (9) input capture 
 hardware modules on the PIC24FJ256GB106 to facilitate the capturing of 
 external pulse events.
 
Notes:
  - do NOT compete with PWM pins
  - uses hardware Timer3 as its time base
  - uses hardware Timer4 to determine timeouts
  - can measure signals up to about 60kHz (TODO: confirm this)
  - assumes the standard configuration bits and a 20MHz external resonator
	
Responsible Engineer: Stellios Leventis (sleventis@robotex.com)
==============================================================================*/
#ifndef INPUT_CAPTURE_H
#define INPUT_CAPTURE_H
/*---------------------------Dependencies-------------------------------------*/
#include "p24FJ256GB106.h"
#include "stdhdr.h"
#include "InputCapture.h"

/*---------------------------Type Definitions---------------------------------*/
// input capture hardware module options
typedef enum {
	kIC01 = 0,
	kIC02,
	kIC03,
	kIC04,
	kIC05,
	kIC06,
	kIC07,
	kIC08,
	kIC09,
} kICModule;

/*---------------------------Public Function Prototypes-----------------------*/
/*******************************************************************************
Function: IC_Init
Parameters:
  const kICModule module,   the input capture hardware module to use
  const uint8_t RPn,        the remappable pin number to monitor
  const uint8_t timeout,    the dead time in milliseconds after which the 
                            periods is reset to zero (0)
Notes:
  - BUG ALERT: ensure you do NOT overflow whatever stores the number of events
    for your chosen   
*******************************************************************************/
void IC_Init(const kICModule module, 
             const uint8_t RPn, 
             const uint16_t timeout);


/*******************************************************************************
Function: IC_UpdatePeriods
Description: Run this function in the main loop to reset any periods if they
  have timed out.
*******************************************************************************/
void IC_UpdatePeriods(void);
/* 20009: direction-filter diagnostics and the one-edge DIRO glitch rule */
uint16_t IC_dir_changes(const kICModule module);
uint16_t IC_dir_glitches(const kICModule module);
void IC_set_dir_glitch_tol(uint8_t on);
void IC_set_sp_diro(const kICModule module, uint8_t diro);   // 20009
uint32_t IC_edge_age_t4(const kICModule module);   /* Timer4 ticks since any edge; not reset by the stale timeout */
uint16_t IC_pos(const kICModule module);           /* 20009: net hall steps (+ DIRO 0, - DIRO 1), wraps */


/*******************************************************************************
Function: IC_period
Parameters:
  const kICModule module,   the input capture hardware module to use
Description: Returns the last-computed period in units of 16-microseconds.  
  Returns zero (0) if no rising edges have been detected for more than the 
  chosen timeout time.
*******************************************************************************/
unsigned int IC_period(const kICModule module);
uint16_t IC_ticks16(void);  // F1: Timer4 tick counter, low 16 bits (~3.95 kHz)
int MotorDirection(int Channel);
void IC_SetTimeout(const kICModule module, const uint16_t timeout);  // 20004
uint32_t IC_since_edge_t4(const kICModule module);                    // 20004
#include "../speed_ctrl.h"
void IC_edges(const kICModule module, sc_edges_t *e);                 // 20008


/*******************************************************************************
Function: IC_Deinit
Description: Deinitializes this module, restoring any resources and/or pins 
  that were allocated during initialization.
*******************************************************************************/
void IC_Deinit(void);

#endif

#define MAX_NUM_IC_PINS           9

static volatile uint16_t periods[MAX_NUM_IC_PINS];
static volatile int measuredMotorDirection[2];
