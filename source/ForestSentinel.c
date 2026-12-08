/*
 * main.c  -  Forest Sentinel: low-cost illegal-logging alarm node
 *
 * SEH500 Fall 2026 - Group 12
 * Author: Kaustuv Pokharel (100045228)
 * Co-author: Husein Nedal Zahwa (144049236)
 *
 * What it does
 *   A push button on the "tree" stands in for a digital vibration sensor:
 *   every press is one hit on the tree. Every hit is timestamped by a GPIO
 *   interrupt. Every 100 ms the assembly function
 *   classify_pattern() (sentinel.s) looks at the timing of the hits:
 *     - a few random taps        -> QUIET      (animal, falling branch)
 *     - steady rhythm of hits    -> AXE        (alarm)
 *     - very fast hits, or the button held down (continuous
 *       vibration)               -> CHAINSAW   (alarm)
 *     - many uneven hits         -> SUSPICIOUS (warning)
 *   Alarms are sent to the ranger station (PC serial terminal), shown on
 *   the onboard RGB LED and on 3 external LEDs, and stored in an event log.
 *
 * Peripherals used
 *   - Serial (UART0 via OpenSDA, 115200 baud): alerts out, commands in
 *   - Onboard RGB LED (PTB22 red, PTE26 green, PTB21 blue)
 *   - Onboard buttons: SW2 (PTC6) = acknowledge alarm, SW3 (PTA4) = arm/disarm
 *   - External GPIO: push button (tree sensor) on D2 (PTB9),
 *     LEDs on D6/D7/D9 (PTC2/3/4)
 *
 * Interrupts used
 *   - PIT channel 0, every 1 ms: system clock in milliseconds
 *   - PORTA / PORTB / PORTC pin interrupts: SW3, tree sensor button, SW2
 *
 * References
 *   - Project created from the MCUXpresso SDK "new project" template for
 *     FRDM-K64F (NXP). SDK drivers used: fsl_gpio, fsl_port, fsl_pit,
 *     fsl_uart, fsl_debug_console (NXP, BSD-3-Clause).
 *   - PIT and GPIO interrupt use follows SEH500 Labs 6 and 7.
 *
 * GenAI declaration: Claude (Anthropic) was used to help structure this file,
 * the serial command handling, the interrupt setup code, the button
 * debounce logic (press/release tracking) and the 't' wiring test. The code
 * was reviewed, tested on the board and is explained in the project report.
 */

#include <string.h>
#include "board.h"
#include "peripherals.h"
#include "pin_mux.h"
#include "clock_config.h"
#include "fsl_debug_console.h"
#include "fsl_gpio.h"
#include "fsl_port.h"
#include "fsl_pit.h"
#include "fsl_uart.h"

/* ---------------- Settings (tune during testing) ---------------- */
#define DEBOUNCE_MS      150U   /* minimum time between two hits          */
#define RELEASE_MS       40U    /* button must be released this long
                                   before a new press counts (bounce)    */
#define HOLD_MS          1500U  /* sensor held this long = continuous
                                   vibration = chainsaw                  */
#define BUTTON_DEBOUNCE  200U   /* SW2 / SW3 debounce                      */
#define EVAL_PERIOD_MS   100U   /* how often the pattern is classified     */
#define BLINK_PERIOD_MS  250U   /* red LED blink speed during an alarm     */
#define HIT_MAX          16U    /* must match HIT_MAX in sentinel.s        */
#define LOG_MAX          20U    /* events kept in the log                  */

/* Threat levels returned by classify_pattern() (same values as sentinel.s) */
enum { LEVEL_QUIET = 0, LEVEL_SUSPECT, LEVEL_AXE, LEVEL_CHAINSAW, LEVEL_OFF };
static const char *level_name[] = { "QUIET", "SUSPICIOUS", "AXE CHOPPING", "CHAINSAW", "OFF" };

/* ---------------- Pins ---------------- */
#define SENSOR_PORT   PORTB      /* tree sensor button on Arduino D2 = PTB9 */
#define SENSOR_GPIO   GPIOB
#define SENSOR_PIN    9U
#define SW2_PORT      PORTC
#define SW2_GPIO      GPIOC
#define SW2_PIN       6U
#define SW3_PORT      PORTA
#define SW3_GPIO      GPIOA
#define SW3_PIN       4U
#define RGB_RED_GPIO  GPIOB
#define RGB_RED_PIN   22U
#define RGB_BLUE_GPIO GPIOB
#define RGB_BLUE_PIN  21U
#define RGB_GRN_GPIO  GPIOE
#define RGB_GRN_PIN   26U

/* ---------------- Assembly functions (sentinel.s) ---------------- */
extern void     hits_push(uint32_t *buf, volatile uint32_t *count, uint32_t t);
extern uint32_t classify_pattern(const uint32_t *buf, uint32_t count, uint32_t now);
extern void     ext_leds_init(void);
extern void     ext_leds_show(uint32_t level);
extern void     ext_leds_toggle_red(void);

/* ---------------- Shared with interrupts ---------------- */
static volatile uint32_t g_ms;                 /* ms since start (PIT)  */
static volatile uint32_t g_hits[HIT_MAX];      /* hit times in ms       */
static volatile uint32_t g_hit_count;
static volatile uint32_t g_last_hit_ms;
static volatile uint32_t g_release_ms;         /* last time button went up */
static volatile uint8_t  g_pressed;            /* current press counted    */
static volatile uint32_t g_total_hits;
static volatile uint8_t  g_sw2_pressed;        /* acknowledge request   */
static volatile uint8_t  g_sw3_pressed;        /* arm/disarm request    */

/* ---------------- Main-loop state ---------------- */
typedef struct {
    uint32_t time_ms;     /* when the alarm was raised            */
    uint32_t level;       /* LEVEL_AXE or LEVEL_CHAINSAW          */
    uint32_t hits;        /* hits in the buffer at that moment    */
    uint32_t latency_ms;  /* last hit -> alarm delay              */
} event_t;

static event_t  s_log[LOG_MAX];
static uint32_t s_log_count;
static uint8_t  s_armed = 1;
static uint32_t s_alarm = LEVEL_QUIET;  /* latched alarm, cleared by SW2/'k' */
static uint32_t s_live  = LEVEL_QUIET;  /* latest classification             */

/* =================================================================
 * Interrupt handlers
 * ================================================================= */

/* PIT channel 0: 1 ms tick */
void PIT0_IRQHandler(void)
{
    PIT_ClearStatusFlags(PIT, kPIT_Chnl_0, kPIT_TimerFlag);
    g_ms++;
    __DSB();
}

/* PORTB: tree sensor changed (both edges).
 * A hit is counted once per real press: the pin must read 0 (pressed),
 * the button must have been up for RELEASE_MS (so contact bounce on
 * release is ignored) and this press must not be counted yet. */
void PORTB_IRQHandler(void)
{
    uint32_t flags = GPIO_PortGetInterruptFlags(SENSOR_GPIO);
    GPIO_PortClearInterruptFlags(SENSOR_GPIO, flags);

    if (flags & (1U << SENSOR_PIN)) {
        uint32_t now = g_ms;

        if (GPIO_PinRead(SENSOR_GPIO, SENSOR_PIN) == 0U) {          /* pressed  */
            if (!g_pressed &&
                (now - g_release_ms) >= RELEASE_MS &&
                (now - g_last_hit_ms) >= DEBOUNCE_MS) {
                g_pressed = 1;
                g_last_hit_ms = now;
                g_total_hits++;
                hits_push((uint32_t *)g_hits, &g_hit_count, now);   /* assembly */
            }
        } else {                                                     /* released */
            g_pressed = 0;
            g_release_ms = now;
        }
    }
    __DSB();
}

/* PORTC: SW2 -> acknowledge alarm */
void PORTC_IRQHandler(void)
{
    static uint32_t last;
    uint32_t flags = GPIO_PortGetInterruptFlags(SW2_GPIO);
    GPIO_PortClearInterruptFlags(SW2_GPIO, flags);

    if ((flags & (1U << SW2_PIN)) && (g_ms - last) >= BUTTON_DEBOUNCE) {
        last = g_ms;
        g_sw2_pressed = 1;
    }
    __DSB();
}

/* PORTA: SW3 -> arm / disarm */
void PORTA_IRQHandler(void)
{
    static uint32_t last;
    uint32_t flags = GPIO_PortGetInterruptFlags(SW3_GPIO);
    GPIO_PortClearInterruptFlags(SW3_GPIO, flags);

    if ((flags & (1U << SW3_PIN)) && (g_ms - last) >= BUTTON_DEBOUNCE) {
        last = g_ms;
        g_sw3_pressed = 1;
    }
    __DSB();
}

/* =================================================================
 * Setup
 * ================================================================= */

/* Input pin with internal pull-up and a pin interrupt */
static void input_pin_init(PORT_Type *port, GPIO_Type *gpio, uint32_t pin,
                           port_interrupt_t edge)
{
    gpio_pin_config_t in = { kGPIO_DigitalInput, 0 };

    PORT_SetPinMux(port, pin, kPORT_MuxAsGpio);
    port->PCR[pin] |= PORT_PCR_PE_MASK | PORT_PCR_PS_MASK;   /* pull-up on */
    GPIO_PinInit(gpio, pin, &in);
    PORT_SetPinInterruptConfig(port, pin, edge);
}

static void pins_init(void)
{
    gpio_pin_config_t out_off = { kGPIO_DigitalOutput, 1 };  /* RGB is active-low */

    CLOCK_EnableClock(kCLOCK_PortA);
    CLOCK_EnableClock(kCLOCK_PortB);
    CLOCK_EnableClock(kCLOCK_PortC);
    CLOCK_EnableClock(kCLOCK_PortE);

    /* Tree sensor button: both edges, so press and release are both seen
     * (pull-up, button to GND: 0 = pressed, 1 = released) */
    input_pin_init(SENSOR_PORT, SENSOR_GPIO, SENSOR_PIN, kPORT_InterruptEitherEdge);
    input_pin_init(SW2_PORT, SW2_GPIO, SW2_PIN, kPORT_InterruptFallingEdge);
    input_pin_init(SW3_PORT, SW3_GPIO, SW3_PIN, kPORT_InterruptFallingEdge);

    /* Onboard RGB LED */
    PORT_SetPinMux(PORTB, RGB_RED_PIN, kPORT_MuxAsGpio);
    PORT_SetPinMux(PORTB, RGB_BLUE_PIN, kPORT_MuxAsGpio);
    PORT_SetPinMux(PORTE, RGB_GRN_PIN, kPORT_MuxAsGpio);
    GPIO_PinInit(RGB_RED_GPIO, RGB_RED_PIN, &out_off);
    GPIO_PinInit(RGB_BLUE_GPIO, RGB_BLUE_PIN, &out_off);
    GPIO_PinInit(RGB_GRN_GPIO, RGB_GRN_PIN, &out_off);

    EnableIRQ(PORTA_IRQn);
    EnableIRQ(PORTB_IRQn);
    EnableIRQ(PORTC_IRQn);
}

/* PIT channel 0 at 1 ms */
static void timer_init(void)
{
    pit_config_t cfg;

    PIT_GetDefaultConfig(&cfg);
    PIT_Init(PIT, &cfg);
    PIT_SetTimerPeriod(PIT, kPIT_Chnl_0, USEC_TO_COUNT(1000U, CLOCK_GetFreq(kCLOCK_BusClk)));
    PIT_EnableInterrupts(PIT, kPIT_Chnl_0, kPIT_TimerInterruptEnable);
    EnableIRQ(PIT0_IRQn);
    PIT_StartTimer(PIT, kPIT_Chnl_0);
}

/* =================================================================
 * Outputs
 * ================================================================= */

/* Onboard RGB LED (0 = on, 1 = off) */
static void rgb_set(uint8_t r, uint8_t g, uint8_t b)
{
    GPIO_PinWrite(RGB_RED_GPIO, RGB_RED_PIN, r ? 0U : 1U);
    GPIO_PinWrite(RGB_GRN_GPIO, RGB_GRN_PIN, g ? 0U : 1U);
    GPIO_PinWrite(RGB_BLUE_GPIO, RGB_BLUE_PIN, b ? 0U : 1U);
}

/* Show the current state on the onboard and external LEDs.
 * The LEDs are only rewritten when the level changes, so the red blink
 * during an alarm is not overwritten every 100 ms. */
static uint32_t s_shown = 0xFFU;     /* level currently on the LEDs */

static void show_state(void)
{
    uint32_t shown = s_shown;
    uint32_t level = s_armed ? ((s_alarm != LEVEL_QUIET) ? s_alarm : s_live) : LEVEL_OFF;

    if (level == shown) {
        return;
    }
    s_shown = level;

    ext_leds_show(level);                                   /* assembly */
    switch (level) {
    case LEVEL_QUIET:    rgb_set(0, 1, 0); break;           /* green  */
    case LEVEL_SUSPECT:  rgb_set(1, 1, 0); break;           /* yellow */
    case LEVEL_AXE:
    case LEVEL_CHAINSAW: rgb_set(1, 0, 0); break;           /* red    */
    default:             rgb_set(0, 0, 1); break;           /* blue = disarmed */
    }
}

static void print_time(uint32_t ms)
{
    PRINTF("%u.%03us", (unsigned)(ms / 1000U), (unsigned)(ms % 1000U));
}

static void print_help(void)
{
    PRINTF("\r\nCommands: s=status  l=event log  c=clear log  a=arm/disarm  k=acknowledge  t=wiring test  h=help\r\n");
}

static void print_status(void)
{
    PRINTF("\r\n[STATUS] up ");
    print_time(g_ms);
    PRINTF("  armed=%s  live=%s  alarm=%s  hits=%u  events=%u\r\n",
           s_armed ? "YES" : "NO", level_name[s_live], level_name[s_alarm],
           (unsigned)g_total_hits, (unsigned)s_log_count);
    PRINTF("         sensor D2 now: %s\r\n",
           GPIO_PinRead(SENSOR_GPIO, SENSOR_PIN) ? "released (1)" : "PRESSED (0)");
}

static void acknowledge(void);

/* Wiring test: lights each external LED for 1 s and shows the live
 * state of the sensor button, to check the breadboard connections */
static void wiring_test(void)
{
    static const char *led_names[] = { "GREEN (D6)", "YELLOW (D7)", "RED (D9)" };
    uint32_t start_hits = g_total_hits;

    PRINTF("\r\n[TEST] External LEDs, one at a time:\r\n");
    for (uint32_t i = 0; i < 3U; i++) {
        uint32_t t0 = g_ms;
        PRINTF("  %s should be ON now\r\n", led_names[i]);
        ext_leds_show(i == 0U ? LEVEL_QUIET : (i == 1U ? LEVEL_SUSPECT : LEVEL_AXE));
        while ((g_ms - t0) < 1000U) {
        }
    }
    ext_leds_show(LEVEL_OFF);

    PRINTF("[TEST] Press the breadboard button a few times in the next 5 s...\r\n");
    uint32_t t0 = g_ms;
    uint32_t last = GPIO_PinRead(SENSOR_GPIO, SENSOR_PIN);
    PRINTF("  D2 = %s\r\n", last ? "released (1)" : "PRESSED (0)");
    while ((g_ms - t0) < 5000U) {
        uint32_t now = GPIO_PinRead(SENSOR_GPIO, SENSOR_PIN);
        if (now != last) {
            last = now;
            PRINTF("  D2 = %s\r\n", now ? "released (1)" : "PRESSED (0)");
        }
    }
    PRINTF("[TEST] Hits counted by the interrupt: %u\r\n",
           (unsigned)(g_total_hits - start_hits));
    acknowledge();          /* forget test presses */
    s_shown = 0xFFU;        /* force LEDs to be redrawn */
}

static void print_log(void)
{
    uint32_t n = (s_log_count < LOG_MAX) ? s_log_count : LOG_MAX;

    PRINTF("\r\n[LOG] %u event(s)\r\n", (unsigned)n);
    for (uint32_t i = 0; i < n; i++) {
        PRINTF("  #%u  at ", (unsigned)(i + 1));
        print_time(s_log[i].time_ms);
        PRINTF("  %-12s  hits=%u  detect delay=%u ms\r\n", level_name[s_log[i].level],
               (unsigned)s_log[i].hits, (unsigned)s_log[i].latency_ms);
    }
}

/* Forget stored hits so an old pattern cannot re-trigger */
static void clear_hits(void)
{
    __disable_irq();
    g_hit_count = 0;
    __enable_irq();
}

static void acknowledge(void)
{
    if (s_alarm != LEVEL_QUIET) {
        PRINTF("\r\n[ACK] %s alarm acknowledged by ranger\r\n", level_name[s_alarm]);
    }
    s_alarm = LEVEL_QUIET;
    s_live  = LEVEL_QUIET;
    clear_hits();
}

static void toggle_arm(void)
{
    s_armed = !s_armed;
    acknowledge();
    PRINTF("\r\n[SYSTEM] Sentinel %s\r\n", s_armed ? "ARMED" : "DISARMED");
}

/* =================================================================
 * Pattern evaluation (every EVAL_PERIOD_MS)
 * ================================================================= */
static void evaluate(void)
{
    uint32_t snap[HIT_MAX];
    uint32_t n, now, level;

    /* Copy the hit buffer with interrupts off so it cannot change mid-copy */
    __disable_irq();
    n = g_hit_count;
    for (uint32_t i = 0; i < n; i++) {
        snap[i] = g_hits[i];
    }
    now = g_ms;
    __enable_irq();

    if (!s_armed) {
        return;
    }

    level = classify_pattern(snap, n, now);                 /* assembly */

    /* Sensor held down (still reads 0) since the last hit = continuous
     * vibration, treated like a running chainsaw */
    if (n > 0 && GPIO_PinRead(SENSOR_GPIO, SENSOR_PIN) == 0U &&
        (now - snap[n - 1]) >= HOLD_MS) {
        level = LEVEL_CHAINSAW;
    }

    /* New alarm (axe or chainsaw) -> latch it until acknowledged */
    if (level >= LEVEL_AXE && s_alarm == LEVEL_QUIET) {
        s_alarm = level;
        if (s_log_count < LOG_MAX) {
            event_t *e = &s_log[s_log_count];
            e->time_ms    = now;
            e->level      = level;
            e->hits       = n;
            e->latency_ms = now - snap[n - 1];
        }
        s_log_count++;
        PRINTF("\r\n*** ALERT: %s detected at ", level_name[level]);
        print_time(now);
        PRINTF(" (%u hits, %u ms after last hit). Press SW2 or 'k' to acknowledge ***\r\n",
               (unsigned)n, (unsigned)(now - snap[n - 1]));
    }
    /* Warning only when it changes, so the terminal is not flooded */
    else if (level == LEVEL_SUSPECT && s_live != LEVEL_SUSPECT && s_alarm == LEVEL_QUIET) {
        PRINTF("\r\n[WARN] Suspicious activity near the tree\r\n");
    }
    s_live = level;
}

/* Read one character from the serial port without blocking (-1 = none) */
static int serial_read(void)
{
    uint32_t flags = UART_GetStatusFlags(UART0);

    if (flags & kUART_RxOverrunFlag) {
        (void)UART_ClearStatusFlags(UART0, kUART_RxOverrunFlag);
    }
    if (flags & kUART_RxDataRegFullFlag) {
        return (int)UART_ReadByte(UART0);
    }
    return -1;
}

static void handle_command(int ch)
{
    switch (ch) {
    case 's': case 'S': print_status(); break;
    case 'l': case 'L': print_log(); break;
    case 'c': case 'C': s_log_count = 0; PRINTF("\r\n[LOG] cleared\r\n"); break;
    case 'a': case 'A': toggle_arm(); break;
    case 'k': case 'K': acknowledge(); break;
    case 't': case 'T': wiring_test(); break;
    case 'h': case 'H': case '?': print_help(); break;
    case '\r': case '\n': break;
    default: PRINTF("\r\nUnknown command '%c'", ch); print_help(); break;
    }
}

/* =================================================================
 * main
 * ================================================================= */
int main(void)
{
    uint32_t last_eval = 0, last_blink = 0;

    BOARD_InitBootPins();
    BOARD_InitBootClocks();
    BOARD_InitBootPeripherals();
#ifndef BOARD_INIT_DEBUG_CONSOLE_PERIPHERAL
    BOARD_InitDebugConsole();
#endif

    pins_init();
    ext_leds_init();                                        /* assembly */
    timer_init();

    PRINTF("\r\n=== Forest Sentinel - illegal logging alarm node ===\r\n");
    PRINTF("Tap the sensor in a steady rhythm = axe, hold it = chainsaw.\r\n");
    print_help();
    show_state();

    for (;;) {
        uint32_t now = g_ms;
        int ch;

        if ((now - last_eval) >= EVAL_PERIOD_MS) {
            last_eval = now;
            evaluate();
            show_state();
        }

        /* Blink the external red LED while an alarm is active */
        if (s_alarm != LEVEL_QUIET && (now - last_blink) >= BLINK_PERIOD_MS) {
            last_blink = now;
            ext_leds_toggle_red();                          /* assembly */
        }

        if (g_sw2_pressed) {
            g_sw2_pressed = 0;
            acknowledge();
        }
        if (g_sw3_pressed) {
            g_sw3_pressed = 0;
            toggle_arm();
        }

        ch = serial_read();
        if (ch >= 0) {
            handle_command(ch);
        }
    }
}
