/* The way into the tester from the FNIRSI application, for the image that
 * goes in through the FNIRSI USB update (tools/make_update.py).
 *
 * The FNIRSI Reset_Handler checks EOPB0, takes its stack, runs its
 * SystemInit (which leaves the clock on HSI, PLL off, CFGR cleared, VTOR at
 * 0x08000000) and then jumps to __main through a literal (at 0x0800735C in
 * the DSO-510 V2.2.1, rebuilt: docs/copiere_v221.md; 0x0800733C in the
 * DST-210 V0.1.0, where this file comes from). make_update.py points that
 * literal here, and writes the address it held into t232_fnirsi_main below,
 * found through the record t232_link.
 *
 * RUN (PC9 on the DSO-510, active low) is read with the pin's pull-up on,
 * and everything touched to read it is put back. Not held: on to the FNIRSI
 * __main, registers and stack as the FNIRSI start-up left them. Held: PD3
 * (the power hold) high, SysTick stopped and every interrupt line off and cleared (the
 * bootloader may have left some on, and the tester has no handler for them),
 * then the tester's own stack and Reset_Handler, from its vector table.
 *
 * Built with BOOT_TEST it returns instead, 0 for FNIRSI and 1 for the tester,
 * so that the key reading can be tried from RAM (src/boottest). */

    .syntax unified
    .cpu cortex-m3
    .thumb

    .section .text.t232_boot,"ax",%progbits
    .global t232_boot
    .type t232_boot, %function
t232_boot:
#ifdef BOOT_TEST
    push  {r4-r7, lr}
#endif
    ldr   r0, =0x40021018       /* RCC_APB2ENR */
    ldr   r4, [r0]
    orr   r1, r4, #0x10         /* IOPC clock */
    str   r1, [r0]
    ldr   r2, =0x40011000       /* GPIOC */
    ldr   r5, [r2, #0x04]       /* CRH */
    ldr   r6, [r2, #0x0C]       /* ODR */
    bic   r1, r5, #0xF0
    orr   r1, r1, #0x80         /* PC9: input with pull-up/down */
    str   r1, [r2, #0x04]
    mov   r1, #0x200
    str   r1, [r2, #0x10]       /* BSRR: the pull is up */
    movw  r3, #2000             /* ~1 ms on HSI, for the pull-up to settle */
1:  subs  r3, r3, #1
    bne   1b
    ldr   r7, [r2, #0x08]       /* IDR */
    str   r5, [r2, #0x04]       /* all three back as they were */
    str   r6, [r2, #0x0C]
    str   r4, [r0]
    tst   r7, #0x200
    bne   fnirsi                /* high: RUN not held */

#ifdef BOOT_TEST
    movs  r0, #1
    pop   {r4-r7, pc}
fnirsi:
    movs  r0, #0
    pop   {r4-r7, pc}
#else
    /* PD3, the power hold, high at once: a start that goes wrong in the
     * tester then leaves the unit on, to be looked at, instead of off as
     * soon as the power key is let go. */
    ldr   r0, =0x40021018       /* RCC_APB2ENR: IOPD */
    ldr   r1, [r0]
    orr   r1, r1, #0x20
    str   r1, [r0]
    ldr   r0, =0x40011400       /* GPIOD */
    movs  r1, #0x8
    str   r1, [r0, #0x10]       /* BSRR: PD3 high */
    ldr   r1, [r0, #0x00]       /* CRL: PD3 push-pull output */
    bic   r1, r1, #0xF000
    orr   r1, r1, #0x3000
    str   r1, [r0, #0x00]
    ldr   r0, =0xE000E010       /* SysTick CTRL: off */
    movs  r1, #0
    str   r1, [r0]
    ldr   r0, =0xE000E180       /* NVIC ICER0..7, then ICPR0..7 */
    mvn   r1, #0
    movs  r3, #8
2:  str   r1, [r0, #0x100]      /* ICPR */
    str   r1, [r0], #4          /* ICER */
    subs  r3, r3, #1
    bne   2b
    /* The stack at the top of the 224 kB (EOPB0 0xFE, set by FNIRSI), not at
       the vectors' _estack (0x20010000, the end of the 64 kB the build is
       given): with the Logger and the game the variables reach 0x2000F928
       and left the stack 1.7 kB. Up there it has 10 kB of its own, above the
       picture of the screen (Link.cpp, 0x20010000..0x20035800) and above the
       Spectrum's 192 kB. The framework's Reset_Handler does not set it again. */
    ldr   r0, =g_pfnVectors
    ldr   r1, =0x20038000
    msr   msp, r1
    ldr   r1, [r0, #4]
    bx    r1
fnirsi:
    ldr   r0, t232_fnirsi_main
    bx    r0
#endif

/* For make_update.py, which finds it in the binary by its first eight
 * bytes: where the record itself was linked (and so where the tester is),
 * the way in, and the FNIRSI __main, 0xFFFFFFFF until make_update.py writes
 * it. After "IMG1", the length of the tester's image and its CRC-32 (zlib),
 * also 0xFFFFFFFF until then and taken as 0xFFFFFFFF in the CRC, with the
 * __main word: the tester checks at start that the update wrote all of it
 * (main.cpp), the half beyond 512 kB in the second bank too. */
    .balign 4
t232_link:
    .ascii "T232BOOT"
    .word t232_link
    .word t232_boot
    .global t232_fnirsi_main
t232_fnirsi_main:
    .word 0xFFFFFFFF
    .ascii "IMG1"
    .global t232_image
t232_image:
    .word 0xFFFFFFFF
    .word 0xFFFFFFFF
    .size t232_boot, . - t232_boot
