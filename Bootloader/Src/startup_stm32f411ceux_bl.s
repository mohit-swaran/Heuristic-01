/*
 * Minimal Cortex-M4 startup for Heuristic-01 Sector 0 Bootloader (STM32F411CEUx)
 */
  .syntax unified
  .cpu cortex-m4
  .fpu softvfp
  .thumb

.global g_pfnVectors
.global Default_Handler
.global Reset_Handler

.word _sidata
.word _sdata
.word _edata
.word _sbss
.word _ebss

  .section .text.Reset_Handler
  .weak Reset_Handler
  .type Reset_Handler, %function
Reset_Handler:
  ldr   sp, =_estack

  /* Copy .data from Flash to SRAM */
  ldr   r0, =_sdata
  ldr   r1, =_edata
  ldr   r2, =_sidata
  b     CopyDataCheck
CopyDataLoop:
  ldr   r3, [r2], #4
  str   r3, [r0], #4
CopyDataCheck:
  cmp   r0, r1
  bcc   CopyDataLoop

  /* Zero .bss */
  ldr   r0, =_sbss
  ldr   r1, =_ebss
  movs  r2, #0
  b     ZeroBssCheck
ZeroBssLoop:
  str   r2, [r0], #4
ZeroBssCheck:
  cmp   r0, r1
  bcc   ZeroBssLoop

  bl    main
HangLoop:
  b     HangLoop
  .size Reset_Handler, .-Reset_Handler

  .section .text.Default_Handler,"ax",%progbits
Default_Handler:
Infinite_Loop:
  b     Infinite_Loop
  .size Default_Handler, .-Default_Handler

  .section .isr_vector,"a",%progbits
  .type g_pfnVectors, %object
g_pfnVectors:
  .word _estack
  .word Reset_Handler
  .word Default_Handler    /* NMI */
  .word Default_Handler    /* HardFault */
  .word Default_Handler    /* MemManage */
  .word Default_Handler    /* BusFault */
  .word Default_Handler    /* UsageFault */
  .word 0
  .word 0
  .word 0
  .word 0
  .word Default_Handler    /* SVCall */
  .word Default_Handler    /* DebugMonitor */
  .word 0
  .word Default_Handler    /* PendSV */
  .word SysTick_Handler    /* SysTick */
  .size g_pfnVectors, .-g_pfnVectors

  .weak SysTick_Handler
  .thumb_set SysTick_Handler, Default_Handler
