#ifndef FYPILOT_COMPILER_H
#define FYPILOT_COMPILER_H

/*
 * DTCM fast data.
 *
 * .fastram_bss is placed in DTCM (0x20000000, 128 KB) by link.lds and is
 * cleared by Reset_Handler in startup_stm32h743xx.s.
 *
 * Only use this for zero-initialised objects. Non-zero initialisers belong
 * in .data and are not copied into this NOLOAD section.
 */
#ifndef FAST_DATA_ZERO_INIT
#define FAST_DATA_ZERO_INIT __attribute__((section(".fastram_bss"), aligned(4)))
#endif

#endif /* FYPILOT_COMPILER_H */
