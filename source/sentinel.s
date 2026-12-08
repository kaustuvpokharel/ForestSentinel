/*
 * sentinel.s  -  Forest Sentinel: detection engine and external LED driver
 *
 * SEH500 Fall 2026 - Group 12
 * Author: Kaustuv Pokharel (100045228)
 * Co-author: Husein Nedal Zahwa (144049236)
 *
 * This file is the assembly functional block of the project. It contains:
 *   1. hits_push        - stores the time of each tree hit in a buffer
 *   2. classify_pattern - decides QUIET / SUSPICIOUS / AXE / CHAINSAW
 *                         from the timing of the hits
 *      count_recent     - (helper) counts hits inside a time window
 *      interval_stats   - (helper) min, max and sum of the gaps between hits
 *   3. ext_leds_init    - sets up PTC2, PTC3, PTC4 as outputs (register level)
 *      ext_leds_show    - shows a threat level on the 3 external LEDs
 *      ext_leds_toggle_red - toggles the red LED (used for blinking)
 *
 * Calling convention: AAPCS (arguments in r0-r3, result in r0,
 * r4-r11 saved by the callee). The two helpers are internal and return
 * extra values in r1/r2 as documented above each one.
 *
 * Register-level LED setup follows the method taught in SEH500 Lab 7
 * (SIM_SCGC5 clock gate, PORTx_PCRn mux, GPIOx_PDDR direction) [Lab Manual].
 * Register addresses: NXP K64 Sub-Family Reference Manual (K64P144M120SF5RM).
 *
 * GenAI declaration: Claude (Anthropic) was used to help design the
 * classification rules and to draft and review this file. All code was
 * tested on the FRDM-K64F and is explained in the project report.
 */

    .syntax unified
    .cpu cortex-m4
    .thumb

/* ---------------- Constants ---------------- */

    .equ HIT_MAX,        16          @ size of the hit-time buffer (words)

    .equ LEVEL_QUIET,     0
    .equ LEVEL_SUSPECT,   1
    .equ LEVEL_AXE,       2
    .equ LEVEL_CHAINSAW,  3
    .equ LEVEL_OFF,       4          @ LEDs off (system disarmed)

    .equ QUIET_GAP,      3000        @ ms: no hit for this long -> quiet
    .equ CHAIN_WINDOW,   2000        @ ms: window for continuous activity
    .equ CHAIN_HITS,     6           @ hits in CHAIN_WINDOW -> chainsaw
    .equ PATTERN_WINDOW, 8000        @ ms: window used for rhythm analysis
    .equ MIN_HITS,       4           @ hits needed before judging rhythm
    .equ AXE_MIN_GAP,    400         @ ms: shortest gap for an axe swing
    .equ AXE_MAX_GAP,    2500        @ ms: longest gap for an axe swing

    .equ SIM_SCGC5,      0x40048038  @ clock gate register for PORTA-E
    .equ PORTC_CLK_BIT,  (1 << 11)
    .equ PORTC_PCR2,     0x4004B008  @ pin control PTC2 (PCR3/PCR4 follow)
    .equ PCR_GPIO,       0x00000100  @ MUX = 001 (GPIO)
    .equ GPIOC_PSOR,     0x400FF084  @ set output
    .equ GPIOC_PCOR,     0x400FF088  @ clear output
    .equ GPIOC_PTOR,     0x400FF08C  @ toggle output
    .equ GPIOC_PDDR,     0x400FF094  @ direction (1 = output)
    .equ LED_GREEN_BIT,  (1 << 2)    @ D6 / PTC2
    .equ LED_YELLOW_BIT, (1 << 3)    @ D7 / PTC3
    .equ LED_RED_BIT,    (1 << 4)    @ D9 / PTC4
    .equ LED_MASK,       (LED_GREEN_BIT | LED_YELLOW_BIT | LED_RED_BIT)

    .text

/* ------------------------------------------------------------------
 * void hits_push(uint32_t *buf, volatile uint32_t *count, uint32_t t)
 * Adds time t (ms) to the end of buf. When the buffer is full the
 * oldest entry is dropped by shifting every entry one place left.
 * Called from the sensor GPIO interrupt.
 * ------------------------------------------------------------------ */
    .global hits_push
    .type   hits_push, %function
hits_push:
    push    {r4, r5, lr}
    ldr     r3, [r1]                @ r3 = current count
    cmp     r3, #HIT_MAX
    blo     hp_store                @ space left -> store at end

    movs    r4, #1                  @ buffer full: shift left by one
hp_shift:
    cmp     r4, #HIT_MAX
    bhs     hp_shift_done
    ldr     r5, [r0, r4, lsl #2]    @ r5 = buf[i]
    sub     r12, r4, #1
    str     r5, [r0, r12, lsl #2]   @ buf[i-1] = buf[i]
    adds    r4, r4, #1
    b       hp_shift
hp_shift_done:
    movs    r3, #(HIT_MAX - 1)      @ new entry goes in the last slot

hp_store:
    str     r2, [r0, r3, lsl #2]    @ buf[count] = t
    adds    r3, r3, #1
    str     r3, [r1]                @ count = count + 1
    pop     {r4, r5, pc}
    .size   hits_push, . - hits_push

/* ------------------------------------------------------------------
 * uint32_t classify_pattern(const uint32_t *buf, uint32_t count,
 *                           uint32_t now)
 * Returns the threat level from the timing of the stored hits:
 *   CHAINSAW : CHAIN_HITS or more hits in the last CHAIN_WINDOW ms
 *   AXE      : MIN_HITS+ recent hits, every gap between AXE_MIN_GAP
 *              and AXE_MAX_GAP, and (max gap - min gap) <= mean gap / 2
 *   SUSPECT  : MIN_HITS+ recent hits that are not a steady rhythm
 *   QUIET    : anything else, or no hit for QUIET_GAP ms
 * ------------------------------------------------------------------ */
    .global classify_pattern
    .type   classify_pattern, %function
classify_pattern:
    push    {r4-r8, lr}
    mov     r4, r0                  @ r4 = buf
    mov     r5, r1                  @ r5 = count
    mov     r6, r2                  @ r6 = now

    cmp     r5, #0
    beq     cp_quiet                @ no hits stored

    sub     r3, r5, #1              @ age of the newest hit
    ldr     r0, [r4, r3, lsl #2]
    sub     r0, r6, r0
    movw    r1, #QUIET_GAP
    cmp     r0, r1
    bhi     cp_quiet                @ activity has stopped

    mov     r0, r4                  @ 1) continuous activity?
    mov     r1, r5
    mov     r2, r6
    movw    r3, #CHAIN_WINDOW
    bl      count_recent
    cmp     r0, #CHAIN_HITS
    bhs     cp_chainsaw

    mov     r0, r4                  @ 2) enough hits to judge a rhythm?
    mov     r1, r5
    mov     r2, r6
    movw    r3, #PATTERN_WINDOW
    bl      count_recent
    mov     r7, r0                  @ r7 = k = recent hits
    cmp     r7, #MIN_HITS
    blo     cp_quiet

    mov     r0, r4                  @ 3) measure the gaps between them
    mov     r1, r5
    mov     r2, r7
    bl      interval_stats          @ r0 = min, r1 = max, r2 = sum
    sub     r3, r7, #1              @ number of gaps = k - 1
    udiv    r8, r2, r3              @ r8 = mean gap

    movw    r3, #AXE_MIN_GAP        @ every gap long enough?
    cmp     r0, r3
    blo     cp_suspect
    movw    r3, #AXE_MAX_GAP        @ every gap short enough?
    cmp     r1, r3
    bhi     cp_suspect
    sub     r2, r1, r0              @ spread = max - min
    lsr     r3, r8, #1              @ allowed spread = mean / 2
    cmp     r2, r3
    bhi     cp_suspect              @ too uneven -> not an axe rhythm

    movs    r0, #LEVEL_AXE
    b       cp_done
cp_chainsaw:
    movs    r0, #LEVEL_CHAINSAW
    b       cp_done
cp_suspect:
    movs    r0, #LEVEL_SUSPECT
    b       cp_done
cp_quiet:
    movs    r0, #LEVEL_QUIET
cp_done:
    pop     {r4-r8, pc}
    .size   classify_pattern, . - classify_pattern

/* ------------------------------------------------------------------
 * count_recent (internal)
 * in : r0 = buf, r1 = count, r2 = now, r3 = window (ms)
 * out: r0 = number of hits, newest first, with (now - t) <= window
 * ------------------------------------------------------------------ */
    .type   count_recent, %function
count_recent:
    push    {r4, r5, lr}
    movs    r4, #0                  @ r4 = hits found
    subs    r1, r1, #1              @ r1 = index of newest hit
cr_loop:
    bmi     cr_done                 @ index < 0 -> checked every hit
    ldr     r5, [r0, r1, lsl #2]
    sub     r5, r2, r5              @ age = now - buf[i]
    cmp     r5, r3
    bhi     cr_done                 @ older than the window -> stop
    adds    r4, r4, #1
    subs    r1, r1, #1
    b       cr_loop
cr_done:
    mov     r0, r4
    pop     {r4, r5, pc}
    .size   count_recent, . - count_recent

/* ------------------------------------------------------------------
 * interval_stats (internal)
 * in : r0 = buf, r1 = count, r2 = k (use the newest k hits, k >= 2)
 * out: r0 = smallest gap, r1 = largest gap, r2 = sum of the k-1 gaps
 * ------------------------------------------------------------------ */
    .type   interval_stats, %function
interval_stats:
    push    {r4-r7, lr}
    sub     r3, r1, r2              @ first index used = count - k
    adds    r3, r3, #1              @ j starts one after it
    mvn     r4, #0                  @ r4 = min gap (start at 0xFFFFFFFF)
    movs    r5, #0                  @ r5 = max gap
    movs    r6, #0                  @ r6 = sum of gaps
is_loop:
    cmp     r3, r1
    bhs     is_done                 @ j == count -> finished
    ldr     r7, [r0, r3, lsl #2]    @ buf[j]
    sub     r12, r3, #1
    ldr     r12, [r0, r12, lsl #2]  @ buf[j-1]
    sub     r7, r7, r12             @ gap = buf[j] - buf[j-1]
    cmp     r7, r4
    it      lo
    movlo   r4, r7                  @ new minimum
    cmp     r7, r5
    it      hi
    movhi   r5, r7                  @ new maximum
    add     r6, r6, r7              @ sum += gap
    adds    r3, r3, #1
    b       is_loop
is_done:
    mov     r0, r4
    mov     r1, r5
    mov     r2, r6
    pop     {r4-r7, pc}
    .size   interval_stats, . - interval_stats

/* ------------------------------------------------------------------
 * void ext_leds_init(void)
 * Enables the PORTC clock, puts PTC2/PTC3/PTC4 in GPIO mode, makes
 * them outputs and turns all three LEDs off.
 * ------------------------------------------------------------------ */
    .global ext_leds_init
    .type   ext_leds_init, %function
ext_leds_init:
    ldr     r0, =SIM_SCGC5          @ 1) clock gate for PORTC
    ldr     r1, [r0]
    orr     r1, r1, #PORTC_CLK_BIT
    str     r1, [r0]

    ldr     r0, =PORTC_PCR2         @ 2) pin mux = GPIO
    mov     r1, #PCR_GPIO
    str     r1, [r0]                @ PTC2
    str     r1, [r0, #4]            @ PTC3
    str     r1, [r0, #8]            @ PTC4

    ldr     r0, =GPIOC_PDDR         @ 3) direction = output
    ldr     r1, [r0]
    orr     r1, r1, #LED_MASK
    str     r1, [r0]

    ldr     r0, =GPIOC_PCOR         @ 4) all LEDs off
    mov     r1, #LED_MASK
    str     r1, [r0]
    bx      lr
    .size   ext_leds_init, . - ext_leds_init

/* ------------------------------------------------------------------
 * void ext_leds_show(uint32_t level)
 * Looks up the LED pattern for a threat level and shows it:
 *   0 quiet = green, 1 suspicious = yellow, 2 axe = red,
 *   3 chainsaw = red + yellow, 4 = all off. Levels above 4 -> off.
 * ------------------------------------------------------------------ */
    .global ext_leds_show
    .type   ext_leds_show, %function
ext_leds_show:
    cmp     r0, #LEVEL_OFF
    it      hi
    movhi   r0, #LEVEL_OFF          @ clamp bad values
    ldr     r1, =led_table
    ldrb    r2, [r1, r0]            @ r2 = pattern for this level
    ldr     r3, =GPIOC_PCOR
    mov     r1, #LED_MASK
    str     r1, [r3]                @ all three off first
    ldr     r3, =GPIOC_PSOR
    str     r2, [r3]                @ then switch on the pattern
    bx      lr
    .size   ext_leds_show, . - ext_leds_show

/* ------------------------------------------------------------------
 * void ext_leds_toggle_red(void)
 * Toggles the red LED; called every 250 ms to blink during an alarm.
 * ------------------------------------------------------------------ */
    .global ext_leds_toggle_red
    .type   ext_leds_toggle_red, %function
ext_leds_toggle_red:
    ldr     r0, =GPIOC_PTOR
    mov     r1, #LED_RED_BIT
    str     r1, [r0]
    bx      lr
    .size   ext_leds_toggle_red, . - ext_leds_toggle_red

    .ltorg                          @ literal pool for the ldr =constants

/* LED pattern for each threat level (index = level) */
    .section .rodata
led_table:
    .byte   LED_GREEN_BIT                   @ 0 quiet
    .byte   LED_YELLOW_BIT                  @ 1 suspicious
    .byte   LED_RED_BIT                     @ 2 axe
    .byte   (LED_RED_BIT | LED_YELLOW_BIT)  @ 3 chainsaw
    .byte   0                               @ 4 off

    .end
