/*
 * hello.c — DotBot v3 bring-up image: proves the build, the over-the-air
 * flash and the sandbox, with nothing of Tapestry yet.
 *
 * Blinks the status LED at 1 Hz and feeds the SwarmIT watchdog from the
 * main loop (thread context, as swarmit.h requires) every 100 ms. If it
 * stays "Running" in `dotbot swarm status`, the image is good.
 */

#include <nrf.h>
#include <stdbool.h>
#include <stdint.h>

#include "board_config.h"   /* DotBot-libs: DB_LED1_* */
#include "gpio.h"
#include "swarmit.h"
#include "timer.h"

#define TIMER_DEV 0
#define TICK_MS   100u

static const gpio_t led1 = { .port = DB_LED1_PORT, .pin = DB_LED1_PIN };
static volatile uint32_t ticks;

static void on_tick(void)
{
    ticks++;
}

int main(void)
{
    db_gpio_init(&led1, DB_GPIO_OUT);
    db_timer_init(TIMER_DEV);
    db_timer_set_periodic_ms(TIMER_DEV, 0, TICK_MS, &on_tick);

    uint32_t served = 0;
    while (true) {
        __WFE();
        if (ticks == served) {
            continue;
        }
        served = ticks;
        swarmit_keep_alive();
        if (served % (500u / TICK_MS) == 0u) {
            db_gpio_toggle(&led1);
        }
    }
}

/* The bootloader routes LH2 capture interrupts here. */
void SPIM4_IRQHandler(void)
{
    swarmit_localization_handle_isr();
}
