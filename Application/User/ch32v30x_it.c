/**
 * @file    ch32v30x_it.c
 * @brief   中断服务函数（WCH 模板裁剪而来）。
 *
 * 相对 WCH 原模板只保留本工程真正需要的异常处理；目标调试、USB、串口的中断
 * 分别在 App/、CherryUSB、Peripheral 里注册。
 *
 * @note  HardFault_Handler 在本工程里**不是死循环**，而是调用
 *        NVIC_SystemReset() 复位自己 —— 探针挂在目标前面时，死等比重启更糟。
 *
 * 原始文件信息（WCH）：
 *   File Name          : ch32v30x_it.c
 *   Author             : WCH
 *   Version            : V1.0.0
 *   Date               : 2024/03/06
 *
 * Copyright (c) 2021 Nanjing Qinheng Microelectronics Co., Ltd.
 * Attention: This software (modified or not) and binary are used for
 * microcontroller manufactured by Nanjing Qinheng Microelectronics.
 */
#include "ch32v30x_it.h"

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
  NVIC_SystemReset();
  while (1)
  {
  }
}


