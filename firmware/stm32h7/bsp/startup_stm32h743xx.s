.syntax unified
.cpu cortex-m7
.fpu fpv5-d16
.thumb

.global g_pfnVectors
.global Reset_Handler

.section .isr_vector,"a",%progbits
.type g_pfnVectors, %object
g_pfnVectors:
  .word _estack
  .word Reset_Handler
  .word Default_Handler       /* NMI */
  .word Default_Handler       /* HardFault */
  .word Default_Handler       /* MemManage */
  .word Default_Handler       /* BusFault */
  .word Default_Handler       /* UsageFault */
  .word 0
  .word 0
  .word 0
  .word 0
  .word Default_Handler       /* SVCall */
  .word Default_Handler       /* DebugMonitor */
  .word 0
  .word Default_Handler       /* PendSV */
  .word SysTick_Handler       /* SysTick */

.section .text.Reset_Handler
.type Reset_Handler, %function
Reset_Handler:
  /* Enable FPU (CP10 and CP11 full access) */
  ldr r0, =0xE000ED88
  ldr r1, [r0]
  orr r1, r1, #(0xF << 20)
  str r1, [r0]
  dsb
  isb

  /* Copy .data from Flash to RAM_D1 */
  ldr r0, =_sdata
  ldr r1, =_edata
  ldr r2, =_sidata
1:
  cmp r0, r1
  bge 2f
  ldr r3, [r2], #4
  str r3, [r0], #4
  b 1b

  /* Zero .bss */
2:
  ldr r0, =_sbss
  ldr r1, =_ebss
  movs r2, #0
3:
  cmp r0, r1
  bge 4f
  str r2, [r0], #4
  b 3b

4:
  bl main
5:
  b 5b

.size Reset_Handler, .-Reset_Handler

.section .text.Default_Handler,"ax",%progbits
Default_Handler:
  b Default_Handler

.weak SysTick_Handler
.thumb_set SysTick_Handler, Default_Handler
