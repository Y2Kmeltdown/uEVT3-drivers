/********************************** (C) COPYRIGHT *******************************
* File Name          : ch32h417_it.c
* Author             : WCH
* Version            : V1.0.0
* Date               : 2025/03/01
* Description        : Main Interrupt Service Routines.
*********************************************************************************
* Copyright (c) 2025 Nanjing Qinheng Microelectronics Co., Ltd.
* Attention: This software (modified or not) and binary are used for 
* microcontroller manufactured by Nanjing Qinheng Microelectronics.
*******************************************************************************/
#include "ch32h417_it.h"
#include "shared_ring.h"

void NMI_Handler(void) __attribute__((interrupt("WCH-Interrupt-fast")));
void HardFault_Handler(void) __attribute__((interrupt("WCH-Interrupt-fast")));

/*********************************************************************
 * @fn      NMI_Handler
 *
 * @brief   This function handles NMI exception.
 *
 * @return  none
 */
void NMI_Handler(void)
{
  while (1)
  {
  }
}

/*********************************************************************
 * @fn      HardFault_Handler
 *
 * @brief   This function handles Hard Fault exception.
 *
 * @return  none
 */
void HardFault_Handler(void)
{
  uint32_t cause, epc, tval;
  __asm__ volatile ("csrr %0, 0x342" : "=r"(cause));
  __asm__ volatile ("csrr %0, 0x341" : "=r"(epc));
  __asm__ volatile ("csrr %0, 0x343" : "=r"(tval));
  SR_CRASH[1] = cause; SR_CRASH[2] = epc; SR_CRASH[3] = tval;
  SR_CRASH[0] = SR_CRASH_MAGIC;
  NVIC_SystemReset();
  while (1)
  {
  }
}


