/* SPDX-License-Identifier: MIT */
/*
 * Minimal bare-metal ARM Cortex-R5F startup for TI J721E mcu2_0 (5c00000.r5f).
 *
 * Lives in ATCM (0x00000000): enables MPU regions (making DDR 0xA2200000
 * executable, 0xA2000000 SHM Normal Non-Cacheable, and VPAC/NAVSS MMIO
 * Strongly-Ordered), enables I-cache, zeroes .bss, sets stack, jumps to main().
 */
	.syntax unified
	.cpu cortex-r5
	.arm

	.section .boot_start, "ax", %progbits
	.global _boot_vectors
_boot_vectors:
	b	_reset_atcm
	b	_halt
	b	_halt
	b	_halt
	b	_halt
	b	_halt
	b	_halt
	b	_halt

_reset_atcm:
	cpsid	aif

	/* Disable MPU, I-cache, D-cache before configuring MPU */
	mrc	p15, 0, r0, c1, c0, 0
	bic	r0, r0, #(1 << 0)	/* M = 0 */
	bic	r0, r0, #(1 << 2)	/* C = 0 */
	bic	r0, r0, #(1 << 12)	/* I = 0 */
	dsb
	mcr	p15, 0, r0, c1, c0, 0
	isb

	/* Invalidate I-cache */
	mov	r0, #0
	mcr	p15, 0, r0, c7, c5, 0
	isb

	/* Region 0: 0x00000000, 32 KB (ATCM), Normal NC, RW, Exec */
	mov	r0, #0
	mcr	p15, 0, r0, c6, c2, 0	/* RGNR = 0 */
	mov	r0, #0x00000000
	mcr	p15, 0, r0, c6, c1, 0	/* DRBAR */
	ldr	r0, =0x00000308		/* AP=RW(3), TEX=1, C=0, B=0, XN=0 */
	mcr	p15, 0, r0, c6, c1, 4	/* DRACR */
	mov	r0, #((14 << 1) | 1)	/* 2^(14+1) = 32 KB, EN=1 */
	mcr	p15, 0, r0, c6, c1, 2	/* DRSR */

	/* Region 1: 0xA2000000, 1 MB (SHM + UDMA rings), Normal NC Shared, RW, XN */
	mov	r0, #1
	mcr	p15, 0, r0, c6, c2, 0
	ldr	r0, =0xA2000000
	mcr	p15, 0, r0, c6, c1, 0
	ldr	r0, =0x0000130C		/* XN=1, AP=RW(3), TEX=1, S=1, C=0, B=0 */
	mcr	p15, 0, r0, c6, c1, 4
	mov	r0, #((19 << 1) | 1)	/* 2^20 = 1 MB, EN=1 */
	mcr	p15, 0, r0, c6, c1, 2

	/* Region 2: 0xA2200000, 2 MB (Firmware DDR), Normal WBWA, RW, Exec */
	mov	r0, #2
	mcr	p15, 0, r0, c6, c2, 0
	ldr	r0, =0xA2200000
	mcr	p15, 0, r0, c6, c1, 0
	ldr	r0, =0x0000030B		/* XN=0, AP=RW(3), TEX=1, C=1, B=1 */
	mcr	p15, 0, r0, c6, c1, 4
	mov	r0, #((20 << 1) | 1)	/* 2^21 = 2 MB, EN=1 */
	mcr	p15, 0, r0, c6, c1, 2

	/* Region 3: 0x0F000000, 16 MB (VPAC0 HTS/VISS/DRU1), Strongly-Ordered, RW, XN */
	mov	r0, #3
	mcr	p15, 0, r0, c6, c2, 0
	ldr	r0, =0x0F000000
	mcr	p15, 0, r0, c6, c1, 0
	ldr	r0, =0x00001300		/* XN=1, AP=RW(3), TEX=0, C=0, B=0 */
	mcr	p15, 0, r0, c6, c1, 4
	mov	r0, #((23 << 1) | 1)	/* 2^24 = 16 MB, EN=1 */
	mcr	p15, 0, r0, c6, c1, 2

	/* Region 4: 0x30000000, 256 MB (NAVSS SProxy/UDMAP/RingAcc), Strongly-Ordered, RW, XN */
	mov	r0, #4
	mcr	p15, 0, r0, c6, c2, 0
	ldr	r0, =0x30000000
	mcr	p15, 0, r0, c6, c1, 0
	ldr	r0, =0x00001300
	mcr	p15, 0, r0, c6, c1, 4
	mov	r0, #((27 << 1) | 1)	/* 2^28 = 256 MB, EN=1 */
	mcr	p15, 0, r0, c6, c1, 2

	/* Enable MPU (M=1), Background Region (BR=1), I-cache (I=1); keep D-cache off */
	mrc	p15, 0, r0, c1, c0, 0
	orr	r0, r0, #(1 << 0)	/* M */
	orr	r0, r0, #(1 << 12)	/* I */
	orr	r0, r0, #(1 << 17)	/* BR */
	dsb
	mcr	p15, 0, r0, c1, c0, 0
	isb

	/* Jump into DDR entry */
	ldr	pc, =_start_ddr

_halt:
	wfi
	b	_halt

	.section .text.startup, "ax", %progbits
	.global _start_ddr
_start_ddr:
	ldr	sp, =__stack_top

	/* Zero .bss */
	ldr	r0, =__bss_start
	ldr	r1, =__bss_end
	mov	r2, #0
1:
	cmp	r0, r1
	strlo	r2, [r0], #4
	blo	1b

	/* Enable PMU cycle counter (1000 MHz -> 1000 cycles/us) */
	mov	r0, #0x7		/* PMCR: E | P | C */
	mcr	p15, 0, r0, c9, c12, 0
	mov	r0, #(1 << 31)		/* PMCNTENSET: C */
	mcr	p15, 0, r0, c9, c12, 1

	bl	main

2:
	wfi
	b	2b
