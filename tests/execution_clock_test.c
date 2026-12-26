/* m33mu -- an ARMv8-M Emulator
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */

#include <stdio.h>
#include <string.h>

#include "m33mu/execution_clock.h"
#include "m33mu/gpio.h"
#include "m33mu/signal.h"

static mm_u64 timer_cycles;
static mm_u64 adc_cycles;
static int adc_calls;

static void timer_tick(mm_u64 cycles)
{
    timer_cycles += cycles;
}

static void adc_tick(mm_u64 cycles)
{
    adc_cycles += cycles;
    adc_calls++;
}

static int edge_count;
static mm_u64 edge_at[2];
static mm_u64 edge_late[2];

static mm_bool record_edge(void *opaque, int bank, int pin, mm_bool level, mm_u64 late_cycles)
{
    (void)opaque;
    (void)bank;
    (void)pin;
    (void)level;
    if (edge_count < 2) {
        edge_at[edge_count] = timer_cycles;
        edge_late[edge_count] = late_cycles;
    }
    edge_count++;
    return MM_TRUE;
}

static void put_le(FILE *f, mm_u32 v, int bytes)
{
    int i;
    for (i = 0; i < bytes; ++i) {
        fputc((int)((v >> (8 * i)) & 0xFFu), f);
    }
}

/* One trace, "pin": 0, 3300, 0, 0 mV at 1000 ns per sample. */
static mm_bool write_pulse(const char *path)
{
    static const mm_u32 mv[4] = { 0u, 3300u, 0u, 0u };
    char name[32] = "pin";
    FILE *f = fopen(path, "wb");
    int i;

    if (f == 0) return MM_FALSE;
    fwrite("SIGC", 1, 4, f);
    put_le(f, 1u, 4); /* version */
    put_le(f, 1u, 4); /* timebases */
    put_le(f, 1u, 4); /* traces */
    put_le(f, 1u, 4); /* timebase id */
    put_le(f, 4u, 4); /* samples */
    put_le(f, 1000u, 4);
    put_le(f, 1u, 4); /* trace id */
    fwrite(name, 1, sizeof(name), f);
    put_le(f, 1u, 4); /* timebase */
    put_le(f, 3300u, 4);
    for (i = 0; i < 4; ++i) put_le(f, mv[i], 2);
    return fclose(f) == 0;
}

/* A batch that spans scheduled pin edges is split, so each edge arrives on its
 * own cycle and the timers have not run past it. */
static int test_batch_split_at_signal_events(struct mm_scs *scs, struct mm_target_cfg *cfg)
{
    static const char *path = "/tmp/execution_clock_test.sigc";
    mm_bool loaded;

    mm_signal_reset();
    mm_signal_set_cpu_hz(250000000ull); /* 1000 ns = 250 cycles */
    mm_signal_set_vdd_mv(3300);
    mm_gpio_set_external_input_writer(record_edge, 0);
    loaded = write_pulse(path) && mm_signal_load(path);
    remove(path);
    if (!loaded || mm_signal_bind("pin", 0, 0, MM_SIGNAL_ROLE_GPIO) < 0) return 1;
    mm_signal_set_trigger(0x1000u);
    /* Apply the initial pin level before the trigger. */
    mm_execution_advance_cycles(scs, cfg, 1u, MM_FALSE, 0u, 0, 0, 0);

    edge_count = 0;
    timer_cycles = 0u;
    mm_execution_advance_cycles(scs, cfg, 1000u, MM_TRUE, 0x1000u, 0, 0, 0);
    mm_gpio_set_external_input_writer(0, 0);
    mm_signal_reset();

    if (timer_cycles != 1000u || edge_count != 2) return 1;
    if (edge_at[0] != 250u || edge_late[0] != 0u) return 1;
    if (edge_at[1] != 500u || edge_late[1] != 0u) return 1;
    return 0;
}

int main(void)
{
    struct mm_scs scs;
    struct mm_target_cfg cfg;
    struct mm_execution_clock clock;
    mm_u64 total = 7u;
    mm_u64 virtual_cycles = 11u;
    mm_u64 since_poll = 3u;

    memset(&cfg, 0, sizeof(cfg));
    cfg.timer_tick = timer_tick;
    cfg.adc_tick = adc_tick;
    mm_scs_init(&scs, 0u);
    timer_cycles = 0u;
    adc_cycles = 0u;
    adc_calls = 0;

    mm_execution_advance_cycles(&scs, &cfg, 0u, MM_FALSE, 0u,
                                &total, &virtual_cycles, &since_poll);
    if (total != 7u || virtual_cycles != 11u || since_poll != 3u || timer_cycles != 0u ||
        adc_calls != 0) {
        printf("execution_clock_test: zero-cycle advance changed state\n");
        return 1;
    }

    mm_execution_advance_cycles(&scs, &cfg, 13u, MM_FALSE, 0u,
                                &total, &virtual_cycles, &since_poll);
    if (total != 20u || virtual_cycles != 24u || since_poll != 16u || timer_cycles != 13u) {
        printf("execution_clock_test: cycle accounting mismatch\n");
        return 1;
    }

    mm_execution_advance_cycles(&scs, &cfg, 5u, MM_FALSE, 0u, 0, 0, 0);
    if (timer_cycles != 18u) {
        printf("execution_clock_test: optional counters blocked peripheral time\n");
        return 1;
    }

    memset(&clock, 0xA5, sizeof(clock));
    mm_execution_clock_reset(&clock);
    if (clock.cycle_total != 0u || clock.virtual_cycles != 0u ||
        clock.vcycles_last_sync != 0u || clock.cycles_since_poll != 0u) {
        printf("execution_clock_test: scheduler clock reset mismatch\n");
        return 1;
    }
    mm_execution_clock_advance(&scs, &cfg, 9u, MM_FALSE, 0u, &clock);
    if (clock.cycle_total != 9u || clock.virtual_cycles != 9u ||
        clock.cycles_since_poll != 9u || timer_cycles != 27u) {
        printf("execution_clock_test: owned scheduler clock advance mismatch\n");
        return 1;
    }
    if (adc_cycles != timer_cycles || adc_calls != 3) {
        printf("execution_clock_test: ADC not ticked with the timers\n");
        return 1;
    }

    cfg.timer_tick = 0;
    mm_execution_advance_cycles(&scs, &cfg, 4u, MM_FALSE, 0u, 0, 0, 0);
    if (adc_cycles != 31u || timer_cycles != 27u) {
        printf("execution_clock_test: ADC tick depends on the timer hook\n");
        return 1;
    }

    cfg.timer_tick = timer_tick;
    if (test_batch_split_at_signal_events(&scs, &cfg) != 0) {
        printf("execution_clock_test: batch not split at signal events\n");
        return 1;
    }

    printf("execution_clock_test: counters and timer advance\n");
    return 0;
}
