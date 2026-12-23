/* m33mu -- an ARMv8-M Emulator
 *
 * Copyright (C) 2025  Daniele Lacamera <root@danielinux.net>
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU Affero General Public License as published
 * by the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU Affero General Public License
 * along with this program.  If not, see <https://www.gnu.org/licenses/>.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 *
 */

#include <string.h>
#include "stm32_gpio.h"
#include "m33mu/gpio.h"

static mm_u32 gpio_mask_to_2bit(mm_u32 mask)
{
    mm_u32 out = 0;
    int i;
    for (i = 0; i < 16; ++i) {
        if ((mask & (1u << i)) != 0u) {
            out |= (3u << (i * 2));
        }
    }
    return out;
}

static mm_u32 gpio_mask_to_4bit(mm_u32 mask)
{
    mm_u32 out = 0;
    int i;
    for (i = 0; i < 8; ++i) {
        if ((mask & (1u << i)) != 0u) {
            out |= (0xFu << (i * 4));
        }
    }
    return out;
}

/* Bits of the register at off that a Non-secure access can reach. */
static mm_u32 gpio_ns_mask(const struct stm32_gpio_state *g, mm_u32 off)
{
    mm_u32 sec = g->regs[STM32_GPIO_SECCFGR_OFFSET / 4] & 0xFFFFu;

    switch (off) {
    case STM32_GPIO_MODER_OFFSET:
    case STM32_GPIO_OSPEEDR_OFFSET:
    case STM32_GPIO_PUPDR_OFFSET:
        return ~gpio_mask_to_2bit(sec);
    case STM32_GPIO_AFRL_OFFSET:
        return ~gpio_mask_to_4bit(sec);
    case STM32_GPIO_AFRH_OFFSET:
        return ~gpio_mask_to_4bit(sec >> 8);
    case STM32_GPIO_BSRR_OFFSET:
        return ~(sec | (sec << 16));
    case STM32_GPIO_OTYPER_OFFSET:
    case STM32_GPIO_IDR_OFFSET:
    case STM32_GPIO_ODR_OFFSET:
    case STM32_GPIO_LCKR_OFFSET:
    case STM32_GPIO_BRR_OFFSET:
    case STM32_GPIO_HSLVR_OFFSET:
        return ~sec;
    case STM32_GPIO_SECCFGR_OFFSET:
        return 0u;
    default:
        return 0xFFFFFFFFu;
    }
}

static mm_bool gpio_nonsecure(const struct stm32_gpio_ctx *ctx)
{
    return ctx->nonsecure_access != 0 ? ctx->nonsecure_access() : !ctx->is_secure_alias;
}

void stm32_gpio_update_pin_af(struct stm32_gpio_state *g)
{
    mm_u32 afrl = g->regs[STM32_GPIO_AFRL_OFFSET / 4];
    mm_u32 afrh = g->regs[STM32_GPIO_AFRH_OFFSET / 4];
    int i;
    for (i = 0; i < 8; ++i) {
        g->pin_af[i] = (mm_u8)((afrl >> (i * 4)) & 0xFu);
        g->pin_af[i + 8] = (mm_u8)((afrh >> (i * 4)) & 0xFu);
    }
}

mm_u8 stm32_gpio_get_pin_mode(const struct stm32_gpio_state *g, int pin)
{
    mm_u32 moder = g->regs[STM32_GPIO_MODER_OFFSET / 4];
    return (mm_u8)((moder >> (pin * 2)) & 0x3u);
}

#define GPIO_MODE_INPUT  0u
#define GPIO_MODE_OUTPUT 1u
#define GPIO_MODE_AF     2u
#define GPIO_MODE_ANALOG 3u

/* Packs the even bits of a 32-bit word into the low 16 bits. */
static mm_u32 gpio_compress_even_bits(mm_u32 x)
{
    x &= 0x55555555u;
    x = (x | (x >> 1)) & 0x33333333u;
    x = (x | (x >> 2)) & 0x0F0F0F0Fu;
    x = (x | (x >> 4)) & 0x00FF00FFu;
    x = (x | (x >> 8)) & 0x0000FFFFu;
    return x;
}

/* Pins whose 2-bit field in reg equals field. */
static mm_u32 gpio_fields_equal(mm_u32 reg, mm_u32 field)
{
    mm_u32 diff = reg ^ ((field & 0x3u) * 0x55555555u);
    return gpio_compress_even_bits(~(diff | (diff >> 1)));
}

static mm_u32 gpio_mode_pins_mask(const struct stm32_gpio_state *g, mm_u32 mode)
{
    return gpio_fields_equal(g->regs[STM32_GPIO_MODER_OFFSET / 4], mode);
}

static mm_u32 gpio_analog_pins_mask(const struct stm32_gpio_state *g)
{
    return gpio_mode_pins_mask(g, GPIO_MODE_ANALOG);
}

static mm_u32 gpio_pull_up_pins_mask(const struct stm32_gpio_state *g)
{
    return gpio_fields_equal(g->regs[STM32_GPIO_PUPDR_OFFSET / 4], 0x1u);
}

/* AF pins whose selected alternate function is a peripheral output now. */
static mm_u32 gpio_af_driven_pins(const struct stm32_gpio_state *g)
{
    mm_u32 mask = g->af_out_mask & gpio_mode_pins_mask(g, GPIO_MODE_AF);
    mm_u32 out = 0u;
    int pin;
    for (pin = 0; mask != 0u && pin < 16; ++pin) {
        mm_u32 bit = 1u << (mm_u32)pin;
        if ((mask & bit) != 0u && g->pin_af[pin] == g->af_out_af[pin]) {
            out |= bit;
        }
    }
    return out;
}

/* Pins whose IDR follows the pad: Input, AF and released open-drain outputs. */
static mm_u32 gpio_pad_visible_pins(const struct stm32_gpio_state *g)
{
    return gpio_mode_pins_mask(g, GPIO_MODE_INPUT) | gpio_mode_pins_mask(g, GPIO_MODE_AF) |
           (gpio_mode_pins_mask(g, GPIO_MODE_OUTPUT) & g->regs[STM32_GPIO_OTYPER_OFFSET / 4] &
            g->regs[STM32_GPIO_ODR_OFFSET / 4]);
}

/* An undriven Input pad sits at its pull; AF and released open-drain pads read ODR. */
static mm_u32 gpio_pad_idr(const struct stm32_gpio_state *g)
{
    mm_u32 af_driven = gpio_af_driven_pins(g);
    mm_u32 odr = (g->regs[STM32_GPIO_ODR_OFFSET / 4] & ~af_driven) | (g->af_out_level & af_driven);
    mm_u32 otyper = g->regs[STM32_GPIO_OTYPER_OFFSET / 4];
    mm_u32 output = gpio_mode_pins_mask(g, GPIO_MODE_OUTPUT);
    mm_u32 odr_follow = gpio_mode_pins_mask(g, GPIO_MODE_AF) | (output & otyper);
    mm_u32 undriven = (odr_follow & odr) | (~odr_follow & gpio_pull_up_pins_mask(g));
    mm_u32 pad = (g->ext_driven & g->ext_level) | (~g->ext_driven & undriven);
    mm_u32 push_pull = output & ~otyper;
    return (gpio_pad_visible_pins(g) & pad) | (push_pull & odr);
}

static void gpio_set_idr(struct stm32_gpio_ctx *ctx, mm_u32 new_idr)
{
    mm_u32 old_idr = ctx->gpio->regs[STM32_GPIO_IDR_OFFSET / 4];
    if (new_idr != old_idr) {
        ctx->gpio->regs[STM32_GPIO_IDR_OFFSET / 4] = new_idr;
        if (ctx->exti_update) {
            ctx->exti_update(ctx->bank_index, old_idr, new_idr);
        }
    }
}

static void gpio_refresh_pad_inputs(struct stm32_gpio_ctx *ctx)
{
    gpio_set_idr(ctx, gpio_pad_idr(ctx->gpio));
}

/* Reports mode, output type and pull changes. Analog mode disconnects the
 * pull resistors, so it reports no pull whatever PUPDR holds. */
static void gpio_notify_pad_config(struct stm32_gpio_state *g, int bank, mm_bool all)
{
    mm_u32 moder = g->regs[STM32_GPIO_MODER_OFFSET / 4];
    mm_u32 otyper = g->regs[STM32_GPIO_OTYPER_OFFSET / 4] & 0xFFFFu;
    mm_u32 pupdr = g->regs[STM32_GPIO_PUPDR_OFFSET / 4];
    mm_u32 afrl = g->regs[STM32_GPIO_AFRL_OFFSET / 4];
    mm_u32 afrh = g->regs[STM32_GPIO_AFRH_OFFSET / 4];
    int pin;

    if (!mm_gpio_pad_config_listener_present()) {
        return;
    }
    if (!all && moder == g->pad_moder && otyper == g->pad_otyper && pupdr == g->pad_pupdr &&
        afrl == g->pad_afr[0] && afrh == g->pad_afr[1]) {
        return;
    }
    for (pin = 0; pin < 16; ++pin) {
        mm_u32 shift = (mm_u32)pin * 2u;
        mm_u32 bit = 1u << (mm_u32)pin;
        struct mm_gpio_pad_config config;
        mm_u32 pull;
        mm_u32 afr = pin < 8 ? afrl : afrh;
        mm_u32 afr_old = pin < 8 ? g->pad_afr[0] : g->pad_afr[1];
        mm_u32 afshift = (mm_u32)(pin & 7) * 4u;
        if (!all && ((moder ^ g->pad_moder) >> shift & 3u) == 0u &&
            ((otyper ^ g->pad_otyper) & bit) == 0u &&
            ((pupdr ^ g->pad_pupdr) >> shift & 3u) == 0u &&
            ((afr ^ afr_old) >> afshift & 0xFu) == 0u) {
            continue;
        }
        config.af = (mm_u8)((afr >> afshift) & 0xFu);
        config.mode = (mm_u8)((moder >> shift) & 3u);
        config.open_drain = (otyper & bit) != 0u ? 1u : 0u;
        pull = (pupdr >> shift) & 3u;
        config.pull = (config.mode == MM_GPIO_MODE_ANALOG || pull == 3u) ?
                      (mm_u8)MM_GPIO_PULL_NONE : (mm_u8)pull;
        mm_gpio_notify_pad_config(bank, pin, &config);
    }
    g->pad_moder = moder;
    g->pad_otyper = otyper;
    g->pad_pupdr = pupdr;
    g->pad_afr[0] = afrl;
    g->pad_afr[1] = afrh;
}

/* Output pins drive ODR onto the pad, AF pins their peripheral's output,
 * except open-drain pins at 1. */
static void gpio_notify_pad_outputs_ahead(struct stm32_gpio_state *g, int bank, mm_bool all,
                                          mm_u64 cycles_ahead)
{
    mm_u32 odr;
    mm_u32 af_driven;
    mm_u32 driven;
    mm_u32 level;
    mm_u32 changed;
    int pin;

    gpio_notify_pad_config(g, bank, all);
    if (!mm_gpio_pad_listener_present()) {
        return;
    }
    af_driven = gpio_af_driven_pins(g);
    odr = ((g->regs[STM32_GPIO_ODR_OFFSET / 4] & ~af_driven) | (g->af_out_level & af_driven)) & 0xFFFFu;
    driven = (gpio_mode_pins_mask(g, GPIO_MODE_OUTPUT) | af_driven) &
             ~(g->regs[STM32_GPIO_OTYPER_OFFSET / 4] & odr);
    level = odr & driven;
    changed = all ? 0xFFFFu : ((driven ^ g->pad_driven) | (level ^ g->pad_level));
    g->pad_driven = driven;
    g->pad_level = level;
    for (pin = 0; pin < 16; ++pin) {
        mm_u32 bit = 1u << (mm_u32)pin;
        if ((changed & bit) != 0u) {
            mm_gpio_notify_pad_ahead(bank, pin, ((driven & bit) == 0u) ? (mm_u8)MM_GPIO_LEVEL_Z :
                                     (((level & bit) != 0u) ? 1u : 0u), cycles_ahead);
        }
    }
}

static void gpio_notify_pad_outputs(struct stm32_gpio_state *g, int bank, mm_bool all)
{
    gpio_notify_pad_outputs_ahead(g, bank, all, 0u);
}

void stm32_gpio_drive_af(struct stm32_gpio_ctx *ctx, int pin, mm_u8 af, mm_u8 level,
                         mm_u64 cycles_ahead)
{
    struct stm32_gpio_state *g;
    mm_u32 bit;
    if (ctx == 0 || ctx->gpio == 0 || pin < 0 || pin >= 16) {
        return;
    }
    g = ctx->gpio;
    bit = 1u << (mm_u32)pin;
    if (level == MM_GPIO_LEVEL_Z) {
        if ((g->af_out_mask & bit) == 0u || g->af_out_af[pin] != af) {
            return;
        }
        g->af_out_mask &= ~bit;
    } else {
        g->af_out_mask |= bit;
        g->af_out_af[pin] = af;
        if (level != 0u) g->af_out_level |= bit; else g->af_out_level &= ~bit;
    }
    gpio_refresh_pad_inputs(ctx);
    gpio_notify_pad_outputs_ahead(g, ctx->bank_index, MM_FALSE, cycles_ahead);
}

mm_u8 stm32_gpio_get_pin_af(const struct stm32_gpio_state *g, int pin)
{
    if (pin < 0 || pin >= 16) {
        return 0;
    }
    return g->pin_af[pin];
}

void stm32_gpio_reset(struct stm32_gpio_state *gpio, int bank)
{
    memset(gpio, 0, sizeof(*gpio));
    /* Default MODER: analog mode for all pins (0xFFFFFFFF) */
    gpio->regs[STM32_GPIO_MODER_OFFSET / 4] = 0xFFFFFFFFu;
    /* GPIOA: PA13=AF0(JTMS) pull-up, PA14=AF0(JTCK) pull-down, PA15=AF0(JTDI) pull-up */
    if (bank == 0) {
        gpio->regs[STM32_GPIO_MODER_OFFSET / 4] = 0xABFFFFFFu;
        gpio->regs[STM32_GPIO_PUPDR_OFFSET / 4] = 0x64000000u;
    }
    /* GPIOB: PB3=AF0(JTDO), PB4=AF0(NJTRST) pull-up */
    if (bank == 1) {
        gpio->regs[STM32_GPIO_MODER_OFFSET / 4] = 0xFFFFFEBFu;
        gpio->regs[STM32_GPIO_PUPDR_OFFSET / 4] = 0x00000100u;
    }
    gpio->locked = MM_FALSE;
    gpio_notify_pad_outputs(gpio, bank, MM_TRUE);
}

static void gpio_apply_brr(struct stm32_gpio_state *g, mm_u32 bits, mm_u32 mask)
{
    g->regs[STM32_GPIO_ODR_OFFSET / 4] &= ~(bits & mask);
}

static void gpio_apply_bsrr(struct stm32_gpio_state *g, mm_u32 val, mm_u32 mask)
{
    mm_u32 set = val & 0xFFFFu;
    mm_u32 reset = (val >> 16) & 0xFFFFu;
    mm_u32 odr = g->regs[STM32_GPIO_ODR_OFFSET / 4];
    odr |= (set & mask);
    odr &= ~(reset & mask);
    g->regs[STM32_GPIO_ODR_OFFSET / 4] = odr;
}

mm_bool stm32_gpio_set_external_input(struct stm32_gpio_ctx *ctx, int pin, mm_bool level)
{
    struct stm32_gpio_state *g = ctx->gpio;
    mm_u32 bit;

    if (pin < 0 || pin >= 16) {
        return MM_FALSE;
    }
    bit = 1u << (mm_u32)pin;
    g->ext_driven |= bit;
    g->ext_level = level ? (g->ext_level | bit) : (g->ext_level & ~bit);
    gpio_refresh_pad_inputs(ctx);
    return ((gpio_pad_visible_pins(g) & bit) != 0u) ? MM_TRUE : MM_FALSE;
}

mm_bool stm32_gpio_read(void *opaque, mm_u32 offset, mm_u32 size_bytes,
                        mm_u32 *value_out)
{
    struct stm32_gpio_ctx *ctx = (struct stm32_gpio_ctx *)opaque;
    struct stm32_gpio_state *g = ctx->gpio;
    mm_u32 v = 0;

    if (value_out == 0 || size_bytes == 0 || size_bytes > 4) return MM_FALSE;
    if (offset >= STM32_GPIO_REG_SIZE) return MM_FALSE;

    /* On STM32, GPIO registers remain readable even when the clock is gated. */

    if (offset < sizeof(g->regs)) {
        memcpy(&v, (mm_u8 *)g->regs + offset, size_bytes);
    }

    if (offset == STM32_GPIO_IDR_OFFSET) {
        /* Analog mode disables the input Schmitt trigger: IDR reads 0. */
        v &= ~gpio_analog_pins_mask(g);
    }

    if (gpio_nonsecure(ctx)) {
        mm_u32 byte = offset & 3u;
        v &= (byte + size_bytes > 4u) ? 0u : gpio_ns_mask(g, offset - byte) >> (byte * 8u);
    }

    *value_out = v;
    return MM_TRUE;
}

static mm_bool gpio_write_regs(struct stm32_gpio_ctx *ctx, mm_u32 offset, mm_u32 size_bytes,
                               mm_u32 value)
{
    struct stm32_gpio_state *g = ctx->gpio;
    static mm_u32 lock_seq = 0;

    if (size_bytes == 0 || size_bytes > 4) return MM_FALSE;
    if (offset >= STM32_GPIO_REG_SIZE) return MM_FALSE;

    if (ctx->clock_enabled && !ctx->clock_enabled(ctx->bank_index)) {
        return MM_TRUE; /* WI if disabled */
    }

    /* Reduce a Non-secure access to a word write that keeps the other bits. */
    if (gpio_nonsecure(ctx)) {
        mm_u32 byte = offset & 3u;
        mm_u32 lanes = (size_bytes == 4u) ? 0xFFFFFFFFu : ((1u << (size_bytes * 8u)) - 1u);
        mm_u32 allowed;

        offset -= byte;
        if (byte + size_bytes > 4u || offset == STM32_GPIO_SECCFGR_OFFSET ||
            (offset == STM32_GPIO_LCKR_OFFSET && size_bytes != 4u)) {
            return MM_TRUE;
        }
        allowed = (lanes << (byte * 8u)) & gpio_ns_mask(g, offset);
        value = (value << (byte * 8u)) & allowed;
        if (offset != STM32_GPIO_BSRR_OFFSET && offset != STM32_GPIO_BRR_OFFSET) {
            value |= g->regs[offset / 4] & ~allowed;
        }
    }

    if (offset == STM32_GPIO_BSRR_OFFSET) {
        gpio_apply_bsrr(g, value, 0xFFFFu);
        gpio_refresh_pad_inputs(ctx);
        return MM_TRUE;
    }
    if (offset == STM32_GPIO_BRR_OFFSET) {
        gpio_apply_brr(g, value & 0xFFFFu, 0xFFFFu);
        gpio_refresh_pad_inputs(ctx);
        return MM_TRUE;
    }
    if (offset == STM32_GPIO_ODR_OFFSET) {
        g->regs[offset / 4] = value;
        gpio_refresh_pad_inputs(ctx);
        return MM_TRUE;
    }
    if (offset == STM32_GPIO_IDR_OFFSET) {
        return MM_TRUE;
    }
    if (offset == STM32_GPIO_AFRL_OFFSET || offset == STM32_GPIO_AFRH_OFFSET) {
        g->regs[offset / 4] = value;
        stm32_gpio_update_pin_af(g);
        return MM_TRUE;
    }
    if (offset == STM32_GPIO_MODER_OFFSET || offset == STM32_GPIO_PUPDR_OFFSET ||
        offset == STM32_GPIO_OTYPER_OFFSET) {
        g->regs[offset / 4] = value;
        gpio_refresh_pad_inputs(ctx);
        return MM_TRUE;
    }
    if (offset == STM32_GPIO_LCKR_OFFSET) {
        mm_u32 lckk = (value >> 16) & 1u;
        if (g->locked) {
            return MM_TRUE; /* Already locked, ignore writes */
        }
        if (lock_seq == 0 && lckk == 1u) {
            lock_seq = 1;
        } else if (lock_seq == 1 && lckk == 0u) {
            lock_seq = 2;
        } else if (lock_seq == 2 && lckk == 1u) {
            lock_seq = 3;
            g->locked = MM_TRUE;
            g->regs[STM32_GPIO_LCKR_OFFSET / 4] = value | (1u << 16);
            return MM_TRUE;
        } else {
            lock_seq = 0;
        }
        g->regs[STM32_GPIO_LCKR_OFFSET / 4] = value;
        return MM_TRUE;
    }

    if (offset < sizeof(g->regs)) {
        g->regs[offset / 4] = value;
    }
    return MM_TRUE;
}

mm_bool stm32_gpio_write(void *opaque, mm_u32 offset, mm_u32 size_bytes,
                         mm_u32 value)
{
    struct stm32_gpio_ctx *ctx = (struct stm32_gpio_ctx *)opaque;
    mm_bool ok = gpio_write_regs(ctx, offset, size_bytes, value);
    gpio_notify_pad_outputs(ctx->gpio, ctx->bank_index, MM_FALSE);
    return ok;
}
