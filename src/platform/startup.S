.syntax unified
.cpu cortex-m4
.thumb

/* SRAM1 (32K @ 0x20000000) + SRAM2 (32K @ 0x20008000) = 64K */
_estack = 0x20010000;

.section .isr_vector, "a", %progbits
.balign 128
.global g_pfnVectors
.type g_pfnVectors, %object
g_pfnVectors:
    .word _estack               /* initial MSP */
    .word Reset_Handler
    .word NMI_Handler
    .word HardFault_Handler
    .word MemManage_Handler
    .word BusFault_Handler
    .word UsageFault_Handler
    .word 0, 0, 0, 0            /* reserved */
    .word SVC_Handler
    .word DebugMon_Handler
    .word 0                     /* reserved */
    .word PendSV_Handler
    .word SysTick_Handler
    .rept 36                    /* IRQ 0..35 */
    .word Default_Handler
    .endr
    .word USART1_IRQHandler     /* IRQ 36 */
    .word USART2_IRQHandler     /* IRQ 37 */
    .word LPUART1_IRQHandler    /* IRQ 38 */
    .rept 23                    /* IRQ 39..61 */
    .word Default_Handler
    .endr
.size g_pfnVectors, . - g_pfnVectors

.section .text.Reset_Handler, "ax", %progbits
.global Reset_Handler
.type Reset_Handler, %function
.thumb_func
Reset_Handler:
    ldr   r0, =_estack
    mov   sp, r0

    /* Copy .data initializers from FLASH to SRAM */
    ldr   r0, =_sidata
    ldr   r1, =_sdata
    ldr   r2, =_edata
1:  cmp   r1, r2
    bhs   2f
    ldr   r3, [r0], #4
    str   r3, [r1], #4
    b     1b
2:
    /* Zero .bss */
    ldr   r1, =_sbss
    ldr   r2, =_ebss
    movs  r3, #0
3:  cmp   r1, r2
    bhs   4f
    str   r3, [r1], #4
    b     3b
4:
    /* Run global C++ constructors (.init_array) */
    ldr   r4, =__init_array_start
    ldr   r5, =__init_array_end
6:  cmp   r4, r5
    bhs   7f
    ldr   r3, [r4], #4
    blx   r3
    b     6b
7:
    bl    main
5:  b     5b                    /* trap if main ever returns */
.size Reset_Handler, . - Reset_Handler

.section .text.Default_Handler, "ax", %progbits
.thumb_func
Default_Handler:
    b     Default_Handler
.size Default_Handler, . - Default_Handler

.weak NMI_Handler
.thumb_set NMI_Handler, Default_Handler
.weak HardFault_Handler
.thumb_set HardFault_Handler, Default_Handler
.weak MemManage_Handler
.thumb_set MemManage_Handler, Default_Handler
.weak BusFault_Handler
.thumb_set BusFault_Handler, Default_Handler
.weak UsageFault_Handler
.thumb_set UsageFault_Handler, Default_Handler
.weak SVC_Handler
.thumb_set SVC_Handler, Default_Handler
.weak DebugMon_Handler
.thumb_set DebugMon_Handler, Default_Handler
.weak PendSV_Handler
.thumb_set PendSV_Handler, Default_Handler
.weak SysTick_Handler
.thumb_set SysTick_Handler, Default_Handler

.weak USART1_IRQHandler
.thumb_set USART1_IRQHandler, Default_Handler
.weak USART2_IRQHandler
.thumb_set USART2_IRQHandler, Default_Handler
.weak LPUART1_IRQHandler
.thumb_set LPUART1_IRQHandler, Default_Handler
