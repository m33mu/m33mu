# RTC and backup domain on STM32H5

Targets: `stm32h5f4`, `stm32h563` and `stm32h533`. Other parts are unchanged and
only gain one `0` in the CPU table.

m33mu had no RTC on H5: every access to it faulted. The TAMP backup registers and
`RCC_BDCR` were plain storage that each system reset cleared, `PWR_DBPCR` protected
nothing, and the backup SRAM was ordinary RAM, missing on H563. Firmware could not
keep time or find its data after a reset or a power loss. This change adds the RTC
(`cpu/stm32_rtc.c`), the TAMP registers (`cpu/stm32_tamp.c`), the backup domain that
ties them to `BDCR`, `DBP` and the backup SRAM (`cpu/stm32h5_backup.c`), and the
options `--rtc:start` and `--backup:file`.

Sources, with the short names used below (page numbers are PDF pages):

| Name | Document |
|---|---|
| A | RM0481 Rev 5 (H563/H533): chapter 51 RTC, 52 TAMP, 10 PWR, 11 RCC, 5 GTZC |
| C | RM0517 Rev 1 (H5F4): chapter 57 RTC, 58 TAMP, 10 PWR, 11 RCC, 5 GTZC |
| E | Errata ES0565 Rev 9 (H563), ES0621 Rev 3 (H533), ES0639 Rev 1 (H5F4) |
| HAL | STM32CubeH5 HAL and LL drivers V1.7.0, commit d38485c5 (line numbers of the copy read on 2026-12-22) |

A word diff of the two RTC chapters shows the same registers, reset values and
procedures, so only the A page is given for the RTC. "Choice" marks model behaviour
that no source states.

## Goals and non-goals

Goals:
- A calendar with sub-seconds that keeps exact time over hours, at any CPU clock and
  across clock changes.
- Alarm A and B and the wake-up timer, with their interrupts, as HAL and LL use them.
- One backup domain that survives a system reset, is cleared by `VSWRST`, is
  write-protected by `DBP`, and can be kept in a file between two runs.
- The Secure and Non-secure rules of RTC, TAMP and backup SRAM.
- Hours of idle time in a short run with `--no-realtime`.

Non-goals: tamper detection, timestamps, binary and mixed counter modes, RTC outputs,
privilege checks, GTZC illegal-access events, Stop, Standby and VBAT modes other than
"power off, then on again", `RCC_RSR`, LSE failure and accuracy. See "Known
limitations".

## Terms

| Term | Meaning |
|---|---|
| Backup domain | RTC, TAMP, `RCC_BDCR`, `PWR_BDCR` and the backup SRAM |
| System reset | SYSRESETREQ, watchdog, `monitor reset`, image reload. Keeps the backup domain |
| Backup-domain reset | `BDCR.VSWRST` = 1, or power-on after VDD and VBAT were both off |
| Power cycle | VDD off and on with VBAT kept: a new run with the same backup file, or `monitor power-cycle` |
| RTCCLK | The clock chosen by `BDCR.RTCSEL` and gated by `RTCEN` |
| ck_apre, ck_spre | RTCCLK after the asynchronous prescaler, and after both (1 Hz by default) |
| Flush | Bringing the RTC state up to the current virtual time |
| Non-secure access | The CPU is Non-secure, or the SAU attributes the address as Non-secure. For DMA, the security of the channel side |

## Per-target facts

| | H563 | H533 | H5F4 | Source |
|---|---|---|---|---|
| RTC (NS / S) | 0x44007800 / 0x54007800 | same | same | CMSIS |
| TAMP (NS / S) | 0x44007C00 / 0x54007C00 | same | same | CMSIS |
| Backup SRAM (NS / S) | 0x40036400 / 0x50036400, 4 KB | 2 KB | 4 KB | A p136, p141; C p147 |
| IRQ | RTC 2, RTC_S 3, TAMP 4 | same | same | A p759, p764; C p878 |
| `RCC_BDCR` after a backup-domain reset | 0 | 0 | 0x00000088 | A p590, C p594 |
| `BDCR` bits that `DBP` does not protect | 27:24, 16 | 27:24, 16 | 27:26 | A p590, C p594 |
| Backup registers | 32 | 32 | 32 | A p2306, C p2578 |
| `VSWRST` also erases SRAM2 | yes | yes | no | ES0565 2.2.14, ES0621 2.2.6; not in ES0639 |

Same on all three:

| Register | Offset | Bits |
|---|---|---|
| `RCC_BDCR` | 0xF0 | 0 LSEON, 1 LSERDY, 2 LSEBYP, 4:3 LSEDRV, 5 LSECSSON, 6 LSECSSD, 7 LSEEXT, 9:8 RTCSEL, 15 RTCEN, 16 VSWRST, 24 LSCOEN, 25 LSCOSEL, 26 LSION, 27 LSIRDY (A p590) |
| `RCC_APB3ENR` | 0xA8 | 21 `RTCAPBEN`, resets to 0; also clocks TAMP (A p561, p2262; C p569) |
| `RCC_AHB1ENR` | 0x88 | 28 `BKPRAMEN`; the register resets to 0xD0000100, so it is on (A p549, C p557) |
| `RCC_CFGR1` | 0x1C | 13:8 `RTCPRE` (A p517, C p527) |
| `RCC_SECCFGR` | 0x110 | 3 `LSISEC`, 4 `LSESEC` (A p506, C p516) |
| `PWR_BDCR` | 0x20 | 0 BREN, 1 MONEN, 8 VBE, 9 VBRS (A p468, C p475) |
| `PWR_DBPCR` | 0x24 | 0 DBP (A p469, C p476) |
| `PWR_BDSR` | 0x28 | 16 BRRDY (A p470, C p477) |
| `PWR_SECCFGR` | 0x100 | 14 VBSEC (A p477, C p484) |
| `TZSC_MPCWM4ACFGR`, `MPCWM4AR` | 0x70, 0x74 | backup SRAM watermark, 32-byte units (A p195, p221; C p200, p227) |

## Decisions

| Decision | Reason |
|---|---|
| RTC time follows virtual time | Runs are repeatable; same rule as every other peripheral |
| Without options the domain starts at its reset values, so `INITS` = 0 | Firmware sees a clock that was never set |
| No LSE scale factor and no ppm error | WFI fast-forward covers hours; see "Cost" |
| LSE = 32768 Hz, LSI = 32000 Hz, HSE = 8 MHz | LSI and HSE as already used by the IWDG and RCC models |
| The RTC accumulates cycles and is flushed only on a register access, a clock change or a due interrupt | The tick is on the per-instruction path; it must cost one comparison |
| Smooth calibration changes the rate exactly; the position of each masked pulse is not modelled | The formula needs only one more integer accumulator |
| `BIN` ≠ 00 is stored, warns once, and counts as BCD mode | HAL and LL default to BCD. Binary mode would double the counter and alarm rules |
| `RTCEN` = 0 or no running source freezes the RTC: `INITF`, `RSF`, `WUTWF`, `SHPF`, `RECALPF` stop too | Choice; the RM does not say. HAL then times out, which shows the missing clock |
| `WPR` protects only the bits listed in A p2215-2216, not all of `CR` and `ICSR` | The register headers say more, but HAL programs alarms and the wake-up timer with `WPR` locked (`hal_rtc.c` 1751-1786) |
| The `WPR` state survives a system reset | Choice; the RM only gives the state after a backup-domain reset |
| `VSWRST` needs `DBP` = 1 on all parts | A p482 and C p490 ask for it; the A p590 note says otherwise. HAL sets `DBP` first |
| `VSWRST` counts as Secure when the RTC or TAMP is | A p2210, p2265 and C p2538 secure "the reset and clock control" in the RCC, and `VSWRST` is the only reset control there (inference; the A p505 note does not name it) |
| Writing `RTCSEL` = 00 does not use up the single write | HAL always writes 00, then the source (`hal_rcc.h` 5156) |
| `BDCR` bits 27:24 survive a system reset | Choice; A p481 spares the backup-domain registers, the p590 note is unclear |
| A write blocked by `DBP`, a key, a state gate or security is ignored without a fault; a blocked read gives 0 | The RM says so for security; choice for `DBP` |
| With the bus clock off, accesses read 0, are ignored and warn once | The RM says "not supported"; same as the ADC model |
| RTC and TAMP writes narrower than 32 bits are ignored and warn once. Narrow reads return their lanes | A p2226, p2277 allow words only |
| The backup SRAM is an MMIO region on both aliases | RAM has no hook for `DBP`, the clock and MPCWM4, and `main` fills it with random bytes |
| The security of an access is Non-secure if the CPU state or the bus attribute is | Secure code using the 0x4... alias through a Non-secure SAU region is Non-secure on the bus. With `--no-tz` the SAU is off, so the CPU state decides |
| Privilege bits are stored, not enforced | MMIO handlers do not know the privilege of an access |
| The file is written at the end of a run and at each system reset | `--timeout` ends in a signal handler with `_exit`, and a kill gives no chance |
| A rejected file ends the run and is never overwritten | It may be the wrong path |

## Modules

| File | Contents |
|---|---|
| `cpu/stm32_rtc.c`, `.h` | RTC registers, time, alarms, wake-up timer, interrupts. Knows nothing about H5 |
| `cpu/stm32_tamp.c`, `.h` | TAMP registers, backup registers, monotonic counter |
| `cpu/stm32h5_backup.c`, `.h` | The domain: owns the RTC and TAMP state, `BDCR`, `PWR_BDCR` and the SRAM. Resets, gates, file payload, ops |
| `cpu/stm32h5_mmio.c` | Forwards the `BDCR` and PWR words, loses its `tamp` block |
| `src/m33mu/backup_file.c`, `include/m33mu/backup.h` | Option parsers and the file container |
| `include/m33mu/target.h`, `src/timer.c` | The ops pointer and its dispatch |

### Interface: `cpu/stm32_rtc.h`

```c
#define STM32_RTC_NO_EVENT ((mm_u64)-1)

struct stm32_rtc_soc {
    const char *name;                       /* snapshot region and message prefix */
    mm_u32 base;                            /* non-secure; the secure alias is + 0x10000000 */
    int irq_ns;
    int irq_s;
    mm_u64 (*cpu_hz)(void);
    mm_bool (*clock_enabled)(void);         /* bus clock */
    mm_bool (*write_enabled)(void);         /* DBP, and the domain not held in reset */
    enum mm_sec_state (*access_sec)(mm_u32 addr);
};

struct stm32_rtc_state;

struct stm32_rtc_alias {
    struct stm32_rtc_state *s;
    mm_u32 base;
};

struct stm32_rtc_state {
    const struct stm32_rtc_soc *soc;
    struct mm_nvic *nvic;
    struct stm32_rtc_alias alias[2];

    /* Saved in snapshots and in the backup file. */
    mm_u32 tr;
    mm_u32 dr;
    mm_u32 ss;
    mm_u32 apre;                /* pulses since the last ck_apre edge */
    mm_u32 cal_acc;             /* fraction of a calibrated pulse, in 1/2^20 */
    mm_u32 icsr;                /* INIT, INITF, RSF, BIN, BCDU */
    mm_u32 prer;
    mm_u32 wutr;
    mm_u32 cr;
    mm_u32 privcfgr;
    mm_u32 seccfgr;
    mm_u32 calr;
    mm_u32 shiftr;              /* pending shift */
    mm_u32 alrmr[2];
    mm_u32 alrmssr[2];          /* SSCLR and MASKSS only */
    mm_u32 alrbinr[2];
    mm_u32 sr;
    mm_u32 or_reg;
    mm_u32 wut_count;           /* ck_wut periods left */
    mm_u32 wut_div;             /* RTCCLK pulses left in the current ck_wut period */
    mm_u32 hour_adj;            /* pending ADD1H or SUB1H, at CR positions */
    mm_u32 wait_init;           /* RTCCLK pulses left, 0 = idle; the same for each wait_ */
    mm_u32 wait_restart;
    mm_u32 wait_rsf;
    mm_u32 wait_wutwf;
    mm_u32 wait_shift;
    mm_u32 wait_recal;
    mm_u32 wpr_step[2];         /* 0: initialisation group, 1: calibration group */
    mm_u32 wpr_open[2];
    mm_u32 shadow_tr;
    mm_u32 shadow_dr;
    mm_u32 shadow_lock;         /* bit 0: TR locked, bit 1: DR locked */
    mm_u32 shadow_reset;        /* 1 from a system reset until RSF */
    mm_u32 rtc_hz;              /* 0 = stopped */

    /* Not saved. */
    mm_u64 cpu_hz;
    mm_u64 acc;                 /* fraction of an RTCCLK pulse, in 1/cpu_hz */
    mm_u64 pending;             /* CPU cycles not flushed yet */
    mm_u64 due;                 /* cycles from the last flush to the next event */
    mm_bool irq_held[2];
    mm_u32 warned;
};

/* Clears the whole state, sets soc and does a backup-domain reset. Comes before any
 * other call; nvic stays 0 until init. */
void stm32_rtc_power_on(struct stm32_rtc_state *s, const struct stm32_rtc_soc *soc);
/* Registers both aliases. Keeps the saved state. */
mm_bool stm32_rtc_init(struct stm32_rtc_state *s, const struct stm32_rtc_soc *soc,
                       struct mmio_bus *bus, struct mm_nvic *nvic);
/* VSWRST: resets the saved fields only. */
void stm32_rtc_backup_reset(struct stm32_rtc_state *s);
void stm32_rtc_system_reset(struct stm32_rtc_state *s);
/* Frequency of RTCCLK, 0 = stopped. Flushes at the old rate first. */
void stm32_rtc_set_clock(struct stm32_rtc_state *s, mm_u32 rtc_hz);
void stm32_rtc_tick(struct stm32_rtc_state *s, mm_u64 cycles);
mm_u64 stm32_rtc_cycles_until_event(const struct stm32_rtc_state *s);
/* Lets the clock run for a power-off time. */
void stm32_rtc_advance_seconds(struct stm32_rtc_state *s, mm_u64 seconds);
void stm32_rtc_set_time(struct stm32_rtc_state *s, const struct mm_rtc_time *t);
mm_bool stm32_rtc_any_secure(const struct stm32_rtc_state *s);
mm_bool stm32_rtc_save(struct stm32_rtc_state *s, struct mm_snapshot_writer *w);
/* Checks everything before it changes the state. */
mm_bool stm32_rtc_load(struct stm32_rtc_state *s, struct mm_snapshot_reader *r);
```

### Interface: `cpu/stm32_tamp.h`

```c
#define STM32_TAMP_BKP_COUNT 32u

struct stm32_tamp_soc {
    const char *name;
    mm_u32 base;
    mm_bool (*clock_enabled)(void);
    mm_bool (*write_enabled)(void);
    enum mm_sec_state (*access_sec)(mm_u32 addr);
    mm_bool (*trustzone)(void);             /* TZEN */
    void (*erase_sram)(void);               /* BKERASE with RPCFG0 = 1 */
    mm_bool bkp_priv_secure_only;           /* PRIVCFGR 30:29: MM_TRUE on H563 and H533 */
};

struct stm32_tamp_state;

struct stm32_tamp_alias {
    struct stm32_tamp_state *s;
    mm_u32 base;
};

struct stm32_tamp_state {
    const struct stm32_tamp_soc *soc;
    struct stm32_tamp_alias alias[2];
    mm_u32 regs[0x58u / 4u];                /* 0x00 to 0x54 */
    mm_u32 bkp[STM32_TAMP_BKP_COUNT];
    mm_u32 warned;
};

mm_bool stm32_tamp_init(struct stm32_tamp_state *s, const struct stm32_tamp_soc *soc,
                        struct mmio_bus *bus);
void stm32_tamp_backup_reset(struct stm32_tamp_state *s);
/* From SECCFGR alone; the caller checks TrustZone. */
mm_bool stm32_tamp_any_secure(const struct stm32_tamp_state *s);
/* BKBLOCK = 1 and RPCFG0 = 1. */
mm_bool stm32_tamp_sram_blocked(const struct stm32_tamp_state *s);
mm_bool stm32_tamp_save(struct stm32_tamp_state *s, struct mm_snapshot_writer *w);
mm_bool stm32_tamp_load(struct stm32_tamp_state *s, struct mm_snapshot_reader *r);
```

TAMP never raises IRQ 4: nothing sets its flags. It has no system-reset function,
because no modelled register changes (A p2277-2305).

### Interface: `cpu/stm32h5_backup.h`

```c
extern const struct mm_target_backup_ops stm32h5_backup_h563;
extern const struct mm_target_backup_ops stm32h5_backup_h533;
extern const struct mm_target_backup_ops stm32h5_backup_h5f4;

/* Word at RCC offset 0xF0, for both RCC aliases. addr is the bus address of the
 * access. lanes has 0xFF in each byte the access writes. */
mm_u32 stm32h5_backup_bdcr_read(mm_u32 addr);
void stm32h5_backup_bdcr_write(mm_u32 addr, mm_u32 value, mm_u32 lanes);
/* Words at PWR offsets 0x20, 0x24 and 0x28. */
mm_u32 stm32h5_backup_pwr_read(mm_u32 addr, mm_u32 offset);
void stm32h5_backup_pwr_write(mm_u32 addr, mm_u32 offset, mm_u32 value, mm_u32 lanes);
/* Bits of an RCC word that only Secure accesses see, because RTC or TAMP is secure.
 * 0 with TrustZone off. */
mm_u32 stm32h5_backup_rcc_secure_bits(mm_u32 offset);
/* After a write to RCC_CR or RCC_CFGR1: HSE as RTC clock. */
void stm32h5_backup_clock_changed(void);
```

New in `cpu/stm32h5_mmio.h`:

```c
/* Cycles until a watchdog interrupt or reset, (mm_u64)-1 if none runs. */
mm_u64 stm32h5_watchdog_cycles_until_event(void);
/* MM_TRUE once firmware opened an SRAM block to Non-secure. */
mm_bool stm32h5_mpcbb_any_nonsecure(void);
enum mm_sec_state stm32h5_access_sec(mm_u32 addr);
mm_bool stm32h5_iwdg_running(void);
/* TZEN: MM_FALSE with --no-tz or a Non-secure image. */
mm_bool stm32h5_trustzone_enabled(void);
/* For VBSEC. */
mm_u32 *stm32h5_pwr_regs(void);
```

`stm32h5_mpcbb_any_nonsecure` has the same name and body as on the OCTOSPI branch, so
a merge keeps one copy. `stm32h5_access_sec` is `MM_NONSECURE` when `mmio_active_sec()`
or `mm_memmap_bus_sec(addr)` is. `stm32h5_trustzone_enabled` is `MM_FALSE` when
`mm_target_current_cfg()` exists and its `mpcbb_block_secure` is 0: `src/main.c` clears
that field in both cases. `tz_attr_for_addr` does not work here, H533 never has it.

New in `cpu/stm32_timers.h`, with a wrapper `mm_<soc>_timers_cycles_until_event` per
part:

```c
/* Cycles until a running timer with an enabled interrupt, DMA request or output
 * channel has an update or compare event, (mm_u64)-1 if none. */
mm_u64 stm32_timers_cycles_until_event(const struct stm32_timers_state *state);
```

### Interface: `include/m33mu/target.h`

A trailing field `const struct mm_target_backup_ops *backup;` in `struct mm_target_cfg`,
and:

```c
/* Optional RTC and backup domain, driven with the timers (m33mu/timer.h). */
struct mm_target_backup_ops {
    /* VDD and VBAT were off. Once per process or web session, before the first reset. */
    void (*power_on)(void);
    /* VDD off and on with VBAT kept, after off_seconds. */
    void (*power_cycle)(mm_u64 off_seconds);
    void (*set_time)(const struct mm_rtc_time *t);
    void (*reset)(void);                                /* system reset */
    void (*init)(struct mmio_bus *bus, struct mm_nvic *nvic);
    void (*tick)(mm_u64 cycles);
    mm_u64 (*cycles_until_event)(void);
    mm_bool (*save)(struct mm_snapshot_writer *w);
    mm_bool (*load)(struct mm_snapshot_reader *r);      /* no change on failure */
};
```

`src/cpu_db.c` lists all fields by position, and `-Wextra -Werror` rejects a short
initialiser, so each other entry gets a trailing `0`. The H5 entries use a
`<SOC>_BACKUP` macro from their `cpu_config.h`. If `init` runs without `power_on`, as
in existing host tests, it does the power-on itself; `reset` before that does nothing.

### Interface: `include/m33mu/backup.h`

```c
#define MM_BACKUP_PAYLOAD_MAX 8192u

struct mm_rtc_time {
    mm_u32 year;            /* 2001 to 2099 */
    mm_u32 month;
    mm_u32 day;
    mm_u32 hour;
    mm_u32 minute;
    mm_u32 second;
};

struct mm_backup_cfg {
    char path[1024];
    mm_u64 off_seconds;
};

enum mm_backup_read_result {
    MM_BACKUP_READ_OK = 0,
    MM_BACKUP_READ_MISSING,         /* the file does not exist */
    MM_BACKUP_READ_REJECTED
};

/* text is what follows "--rtc:start=". On failure *err names the reason. */
mm_bool mm_rtc_parse_time(const char *text, struct mm_rtc_time *out, const char **err);
/* spec is what follows "--backup:". */
mm_bool mm_backup_parse_spec(const char *spec, struct mm_backup_cfg *out, const char **err);
/* 1 = Monday to 7 = Sunday. */
mm_u32 mm_rtc_weekday(const struct mm_rtc_time *t);

enum mm_backup_read_result mm_backup_file_read(const char *path, const char *cpu,
                                               void *payload, mm_u32 capacity,
                                               mm_u32 *len_out, const char **err);
mm_bool mm_backup_file_write(const char *path, const char *cpu,
                             const void *payload, mm_u32 len);
```

New in `include/m33mu/memmap.h`, with the same body as on the OCTOSPI branch:

```c
/* Security attribute of the bus transaction being served. */
enum mm_sec_state mm_memmap_bus_sec(mm_u32 addr);
```

`mm_memmap_read8` and `mm_memmap_write8` do not call `mmio_set_active_sec` today, so a
handler sees the state of the previous access. They get that call. This is a separate
fix that the RTC gates depend on.

## RTC registers

"BD" is the value after a backup-domain reset. Bits outside the mask read 0. Unlisted
offsets read 0 and ignore writes. (A p2226-2258)

| Offset | Name | BD | Mask | Writes need |
|---|---|---|---|---|
| 0x00 | TR | 0 | 0x007F7F7F | key I, INITF = 1 |
| 0x04 | DR | 0x2101 | 0x00FFFF3F | key I, INITF = 1 |
| 0x08 | SSR | 0 | 0xFFFFFFFF | read only |
| 0x0C | ICSR | 0x7 | see below | per bit |
| 0x10 | PRER | 0x007F00FF | 0x007F7FFF | key I, INITF = 1 |
| 0x14 | WUTR | 0xFFFF | 0xFFFFFFFF | WUT open |
| 0x18 | CR | 0 | 0xFFFCFFFF | per bit |
| 0x1C | PRIVCFGR | 0 | 0xE00F | see "Security" |
| 0x20 | SECCFGR | 0 | 0xE00F | see "Security" |
| 0x24 | WPR | reads 0 | 0xFF | - |
| 0x28 | CALR | 0 | 0xF1FF | key C, RECALPF = 0 (HAL_RTC_DeInit writes it in initialisation mode) |
| 0x2C | SHIFTR | reads 0 | 0x80007FFF | key C, SHPF = 0, REFCKON = 0 |
| 0x30, 0x34, 0x38 | TSTR, TSDR, TSSSR | 0 | - | read only, always 0 |
| 0x40, 0x48 | ALRMAR, ALRMBR | 0 | 0xFFFFFFFF | ALRxE = 0 |
| 0x44, 0x4C | ALRMASSR, ALRMBSSR | 0 | 0xBF007FFF | ALRxE = 0 |
| 0x50 | SR | 0 | 0x7F | read only |
| 0x54, 0x58 | MISR, SMISR | 0 | 0x7F | read only |
| 0x5C | SCR | reads 0 | 0x7F | write 1 to clear `SR` |
| 0x60 | OR | 0 | 0x1 | - |
| 0x70, 0x74 | ALRABINR, ALRBBINR | 0 | 0xFFFFFFFF | ALRxE = 0 |

Every write also needs the bus clock, `DBP` = 1 and the security rules. "Key I" and
"key C" are the initialisation and calibration groups of `WPR`. All state gates use
the value before the write.

`SS[14:0]` of `ALRMxSSR` and `ALRxBINR` is one storage. HAL writes one and reads the
other (`hal_rtc.c` 1909).

**ICSR**

| Bits | Read | Write |
|---|---|---|
| 1:0 | 1 (choice: reserved, but set in the reset value) | - |
| 2 `WUTWF` | WUTE = 0 and `wait_wutwf` = 0 | - |
| 3 `SHPF` | a shift is pending | - |
| 4 `INITS` | the year field is not 0, so a clock set to 2000 reads as never set (A p2217, p2230) | - |
| 5 `RSF` | see "Shadow registers" | writing 0 clears it. No key needed (choice: HAL_RTC_WaitForSynchro may run locked) |
| 6 `INITF` | initialisation mode is active | - |
| 7 `INIT` | stored | key I |
| 9:8 `BIN`, 12:10 `BCDU` | stored | key I, INITF = 1. LL_RTC_ClearFlag_RS writes ones here outside initialisation mode |
| 16 `RECALPF` | a new `CALR` is pending | - |

**CR**

| Bits | Mask | Rule |
|---|---|---|
| FMT | 0x00000040 | key I, INITF = 1 |
| REFCKON | 0x00000010 | key C, INITF = 1; stored only |
| ADD1H, SUB1H | 0x00030000 | key C, INITF = 0; read 0 |
| WUCKSEL | 0x00000007 | WUT open |
| all others | 0xFFFCFFA8 | no key |

"WUT open" is WUTE = 0 and (`WUTWF` = 1 or `INITF` = 1). HAL skips the `WUTWF` poll in
initialisation mode and then writes both (`hal_rtc_ex.c` 592-628).

A blocked bit keeps its value while the rest of the same write takes effect.

**WPR**: 0xCA then 0x53 opens a group, any other value closes it. Each group accepts
the key only from the security that `SEC` and `INITSEC` or `CALSEC` ask for; a key
write with the wrong one is ignored (A p2215-2216). With the default bits both groups
move together. Both are closed after a backup-domain reset.

## Time

### From cycles to calendar

```
tick(cycles):
    hz = soc->cpu_hz(), or the last value if that is 0
    if hz != cpu_hz:
        flush
        if cpu_hz != 0: acc = acc * hz / cpu_hz
        cpu_hz = hz; compute due
    pending += cycles
    if pending >= due or irq_held: flush, compute due, evaluate the interrupts

flush:
    if cpu_hz == 0 or rtc_hz == 0: pending = 0; return
    sec = pending / cpu_hz; rem = pending % cpu_hz
    n = sec * rtc_hz + (rem * rtc_hz + acc) / cpu_hz
    acc = (rem * rtc_hz + acc) % cpu_hz
    pending = 0
    advance(n)
```

- No time is lost between calls: the remainder stays in `acc`. A clock change scales
  `acc` with a rounding error below one CPU cycle, so there is no drift.
- `rem * rtc_hz` stays below 250e6 × 8e6 = 2e15, so 64 bits are enough for any
  `cycles`.
- A translation block is ticked after it ran, at the clock it ended with. The block
  that changes the clock is wrong by at most 64 instructions.
- A register access and `stm32_rtc_set_clock` flush first. The cycles of the current
  block are not counted yet, as for the ADC.
- `cpu_hz` is 0 from `power_on` to the first tick with a known clock; `due` is then
  "none". `load`, `set_clock`, `advance_seconds`, `set_time` and `system_reset` work in
  that state, and evaluate no interrupt while `nvic` is 0. `advance_seconds` calls
  `advance(seconds * rtc_hz)` directly.

`advance(n)` works in closed form, never pulse by pulse:

1. Split `n` at the end of each running `wait_` and at the next second if `hour_adj` is
   set. There are at most a few such points.
2. The wake-up timer with `WUCKSEL[2]` = 0 counts raw RTCCLK pulses.
3. Calibrated pulses: `t` = `n` × 2^20 + `cal_acc`, `D` = 2^20 + CALM - 512 × CALP,
   pulses = `t` / `D`, `cal_acc` = `t` % `D`. This is the FCAL formula of A p2221. CALP
   counts as 0 when PREDIV_A < 3, and CALW8 and CALW16 clear the low bits of CALM.
4. `apre` counts to PREDIV_A + 1 and gives `m` ck_apre pulses.
5. If `m` ≤ `ss`: `ss` -= `m`. Else `m` -= `ss` + 1, seconds = 1 + `m` / (PREDIV_S + 1),
   `ss` = PREDIV_S - `m` % (PREDIV_S + 1). This also covers `ss` > PREDIV_S after a
   shift.
6. Add the seconds to `TR` and `DR` through a day number.

`n` × 2^20 fits 64 bits up to 10 years of LSE, which is the limit of `off=`.

### Calendar

- Years 2000 to 2099, every fourth is a leap year (A p2227). The week day is counted
  separately from the value that firmware wrote.
- At 31 December 99, 23:59:59 the calendar stops (A p2227).
- FMT = 1 uses hours 1 to 12 with `PM`. Changing `FMT` does not convert `TR`.
- Invalid BCD digits are kept until the first carry, which then starts from their
  decimal value cut to the range of the field (choice; the RM leaves this to software).
- ADD1H and SUB1H act at the next second (A p2236). SUB1H does nothing at hour 0, and
  ADD1H is ignored if both are set. ADD1H at 23 h moves the date (choice).

### Synchronisation delays

In RTCCLK pulses, whatever `LPCAL` is:

| Event | Delay | Source |
|---|---|---|
| INIT = 1 to INITF = 1 | 2 | A p2216 |
| INIT = 0 to counting, and to RSF = 1 | 4. INITF falls at the write | A p2216; HAL needs the immediate fall |
| RSF cleared to RSF = 1 | 1 | A p2218 |
| WUTE = 0 to WUTWF = 1 | WUCKSEL 000 to 011: 17, 9, 5, 3. WUCKSEL 1xx: PREDIV_A + 2, the upper limit | A p2217 |
| WUTE = 1 to WUTWF = 0 | 0 | choice |
| `SHIFTR` write to SHPF = 0 and the shift done | 2 | choice, the RM gives no value |
| `CALR` write to RECALPF = 0 | 3 × (PREDIV_A + 1). The new rate applies at the write (choice; the RM says within this time) | A p2222, p2229 |

### Initialisation mode

- INITF = 1 stops the prescalers and the calendar. The wake-up timer keeps running from
  RTCCLK, but not from ck_spre.
- `TR` and `DR` reads return the stored values, so a read-modify-write works, and they
  take no lock (choice).
- INIT = 0 sets `ss` = PREDIV_S and `apre` = 0. A field that was not written keeps its
  value: HAL sets time and date in two sessions.
- A system reset during initialisation clears INIT and restarts the calendar.

### Shadow registers

With BYPSHAD = 0 (A p2218-2219, p2230):

- A read of `SSR` locks `TR` and `DR`, a read of `TR` locks `DR`. A lock keeps the first
  value until `DR` is read. `SSR` is always live.
- A lock also ends when RSF is cleared, in initialisation mode, with BYPSHAD = 1 and at
  a system reset (choice, so that LL code cannot read an old date).
- RSF is cleared by software, initialisation mode, a pending shift, BYPSHAD = 1 and a
  system reset. It is set again even while a lock is held.
- From a system reset until RSF = 1, `TR`, `DR` and `SSR` read 0, 0x2101 and 0.

With BYPSHAD = 1 reads are live, take no lock, and RSF is 0. The lock is shared by all
readers, Secure or not (choice).

### Shift

After the delay, ADD1S adds one second and SUBFS is added to `ss` (A p2241-2242). `SHIFTR`
reads 0. The added second counts as one that begins: an alarm with MASKSS = 0 that matches
it sets its flag (choice).

## Alarms and wake-up timer

**Alarm x** sets `ALRxF` when a second begins, or at a ck_apre pulse if MASKSS ≠ 0, and
all unmasked fields match (A p2214, p2244-2248):

- MSK4 with WDSEL chooses date or week day. PM takes part in the hour.
- MASKSS = 0 compares no sub-seconds. Otherwise the low min(MASKSS, 15) bits of `SS`
  are compared.
- Enabling an alarm in a second that already matches does not set the flag (choice).
- The flag is set without `ALRxIE` too. With `ALRxFCLR` = 1 it clears after one ck_apre.

The next match is computed, not searched second by second: the next time of day that
fits the three time masks, then at most 62 days until the date or week day fits. A date
that never comes, such as 32, gives no event.

**Wake-up timer** (A p2214, p2232):

| WUCKSEL | Clock | Period |
|---|---|---|
| 000, 001, 010, 011 | RTCCLK / 16, 8, 4, 2 | WUT + 1 |
| 10x | ck_spre | WUT + 1 |
| 11x | ck_spre | WUT + 0x10001 |

- WUTE = 1 loads the counter. The first flag comes after one period, inside the range
  of the RM (WUT to WUT + 2 clocks).
- `WUTOCLR` ≠ 0 clears the flag when the down-counter reaches it (A p2232). The reload
  takes one clock, so that is R - WUTOCLR + 1 clocks after the flag was set, where R is
  WUT, or WUT + 0x10000 for WUCKSEL 11x (inference). `wut_count` is then WUTOCLR. If
  WUTOCLR > R, which A p2215 forbids, only software clears the flag.
- The counter keeps running over a system reset.

**Long flushes.** A flag that is already 1 and has no automatic clear does not change,
so one computation per source is enough. For a source with automatic clear only its
last event before the end matters. So a flush of 10 years costs the same as one of a
second.

### Interrupts

For each source, secure = `SEC` or its own bit (A p2225):

| Flag | Enable | Security bit |
|---|---|---|
| ALRAF, SSRUF | ALRAIE, SSRUIE | ALRASEC |
| ALRBF | ALRBIE | ALRBSEC |
| WUTF | WUTIE | WUTSEC |
| TSF, TSOVF, ITSF | TSIE | TSSEC |

`MISR` = `SR` & enables & not secure, and drives IRQ 2. `SMISR` = `SR` & enables &
secure, and drives IRQ 3. The timestamp flags and `SSRUF` are never set.

Each line is a level: pend while it is 1 and the handler is not active. `irq_held` keeps
the evaluation in each tick while the level is 1, so a handler that leaves its flag set is
entered again. The line is evaluated after each flush and each register write. An `SCR`
write clears the flag at once, because HAL handlers do not read it back.

An event that raises the line from 0 pends it even while the handler is active, as the
NVIC does with a new pulse, and even if the flag is cleared again in the same flush. So an
event with automatic clear is not lost during a long handler. As on hardware, a handler
that clears such a new flag itself is entered once more with no flag set.

A Secure HAL build that leaves the alarm Non-secure gets IRQ 2 while its handler reads
`SMISR`. The model reproduces this endless interrupt, as on hardware.

`mm_nvic_init` runs after the devices are initialised and drops a pending line. So
`init` sets `irq_held` for both lines, and the first tick evaluates them again.

EXTI lines 17 and 18 are direct events, unmasked after reset (A p777, p816). They are
not needed to end a WFI and are not modelled.

### Next event and WFI

`due` is the number of cycles until the next time an enabled interrupt sets its flag. A
source whose flag is already 1 counts only if it has automatic clear: firmware need not
touch the RTC between two of its events. The distance is cut to one hour in RTCCLK pulses
(`rtc_hz` × 3600) before calibration and `cpu_hz` are applied, or 64 bits would overflow.
`stm32_rtc_cycles_until_event` returns `due` - `pending`, at least 1, or
`STM32_RTC_NO_EVENT` when no source counts or a clock is stopped. The conversion back to
cycles rounds up at each step, so the wake-up is never early. A longer wait takes several
jumps.

`mm_timer_adc_cycles_until_event` returns the minimum of the ADC and backup bounds, so
`mm_execution_state_cycles_until_wake` does not change.

A far RTC event creates two problems, both new with this change:

1. TIM2 to TIM5 and the watchdogs do not bound a WFI today. Without any bound the core
   steps 200 µs at a time, so they are nearly on time. With an alarm one hour away the
   core would jump over them. So while the RTC has an event,
   `stm32h5_backup` returns the minimum of the RTC, timer and watchdog bounds. Without
   an RTC event it returns "none", and nothing changes for existing firmware. Timer
   output channels count too, because their pin can raise an EXTI interrupt.
2. In realtime mode `host_sync_if_needed` sleeps the whole jump at once, which would
   freeze GDB, the TUI and the UARTs. `src/main.c` cuts a jump to 10 ms
   (`cpu_hz / 100`) unless `--no-realtime` is set.

With `--no-realtime`, host input that arrives during a jump is seen after it. That is
already so for SysTick, but now the jump can last an hour of virtual time.

### Cost

| Case | Loop passes for 8 h |
|---|---|
| WFI with only an hourly alarm or wake-up | 8 |
| The same with a watchdog refreshed each 10 s | about 2900 |
| WFI with a 1 kHz SysTick | 28.8 million, plus the handler code |
| WFI with a 1 kHz PWM output on TIM2 to TIM5 | up to 57.6 million |

These are counts, not measured times. The SysTick case is limited by the firmware's own
tick and does not depend on the RTC. In the normal path the RTC adds a call and a
comparison per tick.

## Backup domain

### Ownership

`stm32h5_backup.c` keeps the domain in its own statics, outside the blocks that
`stm32h5_mmio_reset_impl` and `stm32h5_register_mmio_impl` clear. There is one `BDCR`
behind both RCC aliases on every part, whatever `rcc_secure_is_alias` says.

| State | System reset | VSWRST | Power cycle | Power-on |
|---|---|---|---|---|
| RTC | kept; shadows, INIT, INITF, RSF reset | reset | kept, runs only on LSE | reset |
| TAMP, backup registers | kept | reset | kept | reset |
| `BDCR` 15, 9:0 | kept | reset | kept | reset |
| `BDCR` 27:24 | kept | kept | 0 | 0 |
| `BDCR` 16 `VSWRST` | 0 (choice; A p590 only says that it is not reset with the domain) | reads 1 until software clears it | 0 | 0 |
| `PWR_BDCR` BREN, MONEN, VBRS | kept | 0 | kept | 0 |
| `PWR_BDCR` VBE | kept | kept (A p468, bit note) | kept | 0 |
| Backup SRAM | kept | erased to 0 | kept if BREN = 1, else pattern | pattern |
| SRAM2 on H563 and H533 | - | erased to 0, with a message (E) | - | - |
| `DBP` | 0 | kept (HAL relies on it) | 0 | 0 |
| `RTCAPBEN`, `BKPRAMEN`, RCC, PWR and GTZC security | reset values | kept | reset values | reset values |

(A p436, p468-469, p481-482, p502-503; C p446-447, p474-476, p489-490, p512-514)

"Pattern" is a fixed pseudo-random fill: the same in each run, but never a valid-looking
0. A power cycle that loses the SRAM prints
`[BACKUP] backup SRAM lost: PWR_BDCR.BREN was 0`.

When the clock is not LSE with LSEON = 1 and RTCEN = 1, the RTC does not advance during
the power-off time. A non-zero time then prints a warning.

### `RCC_BDCR`

`rcc_read` and `rcc_write` forward the word at 0xF0, with byte lanes. A write goes
through these steps:

1. Drop the bits that the access may not change (see "Security").
2. With `DBP` = 0 keep only bits 27:24 on H563 and H533, or 27:26 on H5F4.
3. `VSWRST` 0 → 1: reset the domain, keep bits 27:24 from the write, read back 1. While
   it is 1, only bits 27:24 and `VSWRST` itself accept writes, and RTC, TAMP and backup
   SRAM writes are ignored.
4. `VSWRST` 1 → 0: the other bits of the same write are accepted.
5. LSEBYP, LSEEXT and LSEDRV change only if LSEON was 0 before the write. HAL restores
   them in the same write as LSEON (`hal_rcc_ex.c` 1755).
6. RTCSEL changes only if it was 00.
7. LSECSSON can be set, not cleared. LSECSSD reads 0.
8. The RTC clock is updated.

LSERDY = LSEON. LSIRDY = 1 if LSION = 1, if RTCSEL selects LSI with RTCEN = 1, or if the
IWDG runs (A p494, p590; C p595). Both follow at once and are computed at each read.

RTCCLK, with RTCEN = 1: LSE when LSERDY = 1; LSI always; HSE / RTCPRE when
`RCC_CR.HSEON` = 1 and RTCPRE ≥ 2; else 0. RTCPRE is taken from the Secure RCC bank, or
from the other one if that is 0.

Two LSE bypass set-ups work in m33mu and warn once. On H5F4, LSEBYP = 1 with LSEEXT = 0
is not supported (C p500, p596). On H563 and H533 the sources disagree about the RTC clock:
A p493-494 asks for the analog bypass, while ES0565 2.2.25 and ES0621 2.2.11 say that it may
not work and ask for the digital one. The warning for the digital bypass names both.

### PWR

- `DBP` reads back at once. It blocks writes, never reads.
- `PWR_BDCR` bits 0 and 1 need `DBP` = 1. Bits 8 and 9 do not (A p468 names only the
  first two). `VSWRST` = 1 does not block bits 0 and 1.
- An RCC or PWR access that crosses a word boundary reads 0 and is ignored.
- `BRRDY` = `BREN`.
- With `VBSEC` = 1 a Non-secure access to `PWR_BDCR` and `PWR_DBPCR` reads 0 and is
  ignored.

### TAMP

Offsets and masks from A p2306-2307 and C p2578-2579. `ATCR1` resets to 0x00070000,
everything else to 0.

| Offset | Name | Behaviour |
|---|---|---|
| 0x00, 0x2C | CR1, IER | storage, mask 0x5DFF00FF |
| 0x04 | CR2 | mask 0xFFC700FF; bit 23 `BKERASE` reads 0 and clears the backup registers and `BHKLOCK`; bit 22 `BKBLOCK` makes them read 0 and ignore writes. Both apply to the backup SRAM only if `RPCFGR` bit 0 = 1 |
| 0x08 | CR3 | storage, mask 0x5DFF |
| 0x0C | FLTCR | storage, mask 0xFF |
| 0x10 | ATCR1 | storage, mask 0xC70FFFFF |
| 0x1C | ATCR2 | storage, mask 0xFFFFFF00 |
| 0x14, 0x3C | ATSEEDR, SCR | read 0 |
| 0x18, 0x30, 0x34, 0x38 | ATOR, SR, MISR, SMISR | read 0 |
| 0x20 | SECCFGR | mask 0xC0FF80FF; bit 30 `BHKLOCK` is set-only |
| 0x24 | PRIVCFGR | mask 0xE0008000 |
| 0x40 | COUNT1R | each write adds 1, stops at 0xFFFFFFFF |
| 0x50 | OR | storage, mask 0x70E |
| 0x54 | RPCFGR | mask 0x1 |
| 0x100-0x17C | BKP0R-BKP31R | storage. `BHKLOCK` = 1 makes 0 to 7 read 0 and ignore writes |

Zones (A p2291-2293), for register `n`, with TrustZone on:

| Zone | Registers | Non-secure read | Non-secure write |
|---|---|---|---|
| 1 | `n` < BKPRWSEC | 0 | ignored |
| 2 | BKPRWSEC ≤ `n` < BKPWSEC | yes | ignored |
| 3 | the rest | yes | yes |

Chapter 3 of the RM numbers the zones the other way round (A p164); the TAMP chapter is
followed. Zone fields above 32 count as 32.

### Backup SRAM

An MMIO region of 4 or 2 KB on both aliases. The entry leaves `ram_regions` on H5F4 and
H533. Accesses of 1, 2 and 4 bytes work at any alignment, and DMA works through
`mm_memmap_dma_read/write`. An access is checked in this order:

1. `BKPRAMEN` in either RCC bank, else read 0, ignore, warn once. `AHB1ENR` gets its
   reset value 0xD0000100 in the reset and in the registration path, in both banks.
2. Security, below.
3. `stm32_tamp_sram_blocked`: read 0, ignore.
4. Writes: `DBP` = 1 and `VSWRST` = 0.

MPCWM4 subregion A opens the range START × 32 to (START + LENGTH) × 32 when SREN = 1 and
SEC = 0 (A p216-217). A Non-secure access outside it reads 0, is ignored and warns once
per reset. As for the OCTOSPI windows, this applies only with TrustZone on and when some
MPCBB block is Non-secure, which shows that the firmware uses TrustZone. A Secure access
to an open range is illegal on hardware (A p197); it works here with a warning. The SAU
check comes before all this and can fault, as for any address.

## Security

| Register | Non-secure access |
|---|---|
| RTC, `SEC` = 1 | reads `SECCFGR`, `PRIVCFGR`, `MISR`, `TR`, `DR`, `SSR`, `PRER`, `CALR`; the rest reads 0; no write (A p2209) |
| RTC, `SEC` = 0 | per feature, below |
| RTC `SECCFGR` | never writable, also when it is 0 |
| RTC `PRIVCFGR` | a bit is writable only if the matching `SECCFGR` bit is 0 |
| TAMP, `TAMPSEC` = 1 | reads `SECCFGR`, `PRIVCFGR`, `MISR`; the rest reads 0; no write (A p2265) |
| TAMP `SECCFGR` | never writable with TrustZone on |
| TAMP `PRIVCFGR` | bit 15 only if CNT1SEC = 0, 31 only if TAMPSEC = 0. H563, H533: 30 and 29 never (A p2293). H5F4: 30 only if BKPWSEC = 0, 29 only if BKPWSEC and BKPRWSEC are 0 (C p2538) |
| `COUNT1R`, backup registers | follow CNT1SEC and the zones, not `TAMPSEC` |
| `BDCR` LSI bits 27:24 | read 0, ignored if `LSISEC` = 1 |
| `BDCR` LSE bits 7:0, 25:24 | read 0, ignored if `LSESEC` = 1 |
| `BDCR` RTCEN, RTCSEL, VSWRST; `CFGR1.RTCPRE`; `APB3ENR.RTCAPBEN`; `APB3LPENR.RTCAPBLPEN` (0xD0, bit 21) | read 0, ignored once any RTC or TAMP feature is secure (A p505, C p515) |

"Any TAMP feature" is TAMPSEC, CNT1SEC, BKPRWSEC ≠ 0 or BKPWSEC ≠ 0.

RTC feature bits with `SEC` = 0 (A p2209-2210):

| Bit | Non-secure cannot write | Non-secure reads 0 and cannot write |
|---|---|---|
| INITSEC | `TR`, `DR`, `PRER`; `ICSR` 0x1F80; `CR` 0x00000040 | - |
| CALSEC | `SHIFTR`, `CALR`; `CR` 0x00030010 | - |
| ALRASEC | - | `ALRMAR`, `ALRMASSR`, `ALRABINR`; `CR` 0x08001180; `SR`, `SMISR`, `SCR` 0x41 |
| ALRBSEC | - | `ALRMBR`, `ALRMBSSR`, `ALRBBINR`; `CR` 0x10002200; `SR`, `SMISR`, `SCR` 0x02 |
| WUTSEC | - | `WUTR`; `CR` 0x00004407; `SR`, `SMISR`, `SCR` 0x04 |
| TSSEC | - | `TSTR`, `TSDR`, `TSSSR`; `CR` 0x03008808; `SR`, `SMISR`, `SCR` 0x38 |

The other `CR` bits (0xE4FC0020), `ICSR.RSF` and `OR` follow only `SEC`.

- A `PRIVCFGR` write leaves the bits it may not change at their old value.
- Non-secure writes to `RCC_SECCFGR` and `PWR_SECCFGR` are ignored (A p457, p505; C p468, p515).
- `SECCFGR` survives a system reset, while `RCC_SECCFGR`, `PWR_SECCFGR` and MPCWM4 do
  not. Firmware must set them again.
- With `--no-tz`, or a Non-secure image, TrustZone is off (TZEN = 0) and every access is
  Non-secure. `RTC_SECCFGR` stays 0 and all interrupts use IRQ 2.
- With TrustZone off, `TAMP_SECCFGR` accepts writes to 0x40FF00FF (BHKLOCK, BKPWSEC,
  BKPRWSEC), but not to TAMPSEC and CNT1SEC (A p2291, C p2563). No other TAMP rule of the
  table applies: the zones are open, all `PRIVCFGR` bits are writable, and no RCC bit
  becomes Secure. `BHKLOCK` still locks its registers.
- On H563 and H5F4 the two RCC aliases are separate banks in m33mu. A clock enable is the
  OR of both, so Non-secure code cannot switch off a clock that Secure code enabled.
- The TZSC has no bit for RTC or TAMP (A p129, C p139).

## Options

```
--rtc:start=<time>
--backup:file=<path>[:off=<seconds>]
```

**`--rtc:start`** sets the calendar at the start of the run, as if an earlier run had set
it. `INITS` reads 1.

- Format `YYYY-MM-DDThh:mm:ss`, with an optional final `Z`. The value is everything after
  `start=`, colons included.
- The digits go into the calendar as they are. An RTC has no time zone, so an offset such
  as `+02:00` is rejected instead of being converted.
- Years 2001 to 2099: year 2000 would read as "never set". The date must exist. The week
  day is computed.
- Only the calendar is set, never `BDCR`. In a new domain the time therefore stands still
  until firmware starts the RTC clock. A preset source would be worse: HAL resets the
  domain, and so erases the time, when it selects another one (`hal_rcc_ex.c` 1743-1755).
- Without the option and without a file the calendar has its reset value.

**`--backup:file`** keeps the domain in a file.

- A missing file is a first power-on. The file is created at the first save.
- An existing file is loaded, then the domain goes through a power cycle of `off`
  seconds, 0 by default. So the clock stands still between two runs unless `off=` is
  given.
- `off` is decimal, 0 to 315360000 (10 years). Only a last `:off=` with no `/` after it is taken from
  the path, so a path may contain colons.
- Alarms and wake-ups that fall into the power-off time have set their flags at start.

**Both options.** The order is: load, power cycle, `--rtc:start`. So `--rtc:start` always
gives the time at the start of the run and replaces the calendar of the file. It does
not clear flags or change alarms, but it restarts the sub-seconds and drops a pending
shift, ADD1H or SUB1H. To set the clock only once, give it only in the first
run.

A system reset during the run applies neither option again.

Errors go to stderr with exit code 1:

| Case | Message |
|---|---|
| bad time | `invalid --rtc:start time: <text> (<reason>)` |
| bad spec | `invalid --backup option: <text> (<reason>)` |
| option given twice | `--rtc:start given twice`, `--backup:file given twice` |
| no model | `--rtc:start: CPU <name> has no RTC model`, `--backup:file: CPU <name> has no backup domain model` |
| rejected file | `--backup:file: <path>: <reason>` |

Reasons: `expected YYYY-MM-DDThh:mm:ss`, `time zone offsets are not supported`,
`year must be 2001 to 2099`, `no such date`, `no such time`, `unknown key`,
`empty path`, `path too long`, `bad off value`; for a file `cannot be read`,
`not a backup file`, `unsupported version`, `made for CPU <name>`, `truncated`,
`checksum mismatch`, `invalid contents`. A file longer than its header says gives
`invalid contents`. A last `:off=` that is not followed by digits only is a `bad off value`.

At start m33mu prints `[BACKUP] new file <path>` or `[BACKUP] loaded <path>, off <n> s`.

### File format

All numbers are little-endian, written byte by byte.

| Offset | Size | Field |
|---|---|---|
| 0 | 8 | `M33MUBKP` |
| 8 | 4 | version, 1 |
| 12 | 16 | CPU name, padded with 0 |
| 28 | 4 | payload length |
| 32 | 4 | CRC-32 (IEEE 802.3) of bytes 0 to 31 and the payload |
| 36 | - | payload |

Payload: `BDCR`, `PWR_BDCR`, the saved fields of `stm32_rtc_state` in the order of the
structure, `regs` and `bkp` of `stm32_tamp_state`, the SRAM size, the SRAM.

- `stm32_rtc_save` and `stm32_tamp_save` write both the file and the snapshots, so there
  is one encoding. Any change of it raises the version. Old versions are refused, not
  converted.
- Loading checks magic, version, CPU name, exact length and CRC. Then it checks each
  value: no bit outside its mask, `apre` ≤ PREDIV_A, `cal_acc` below its divisor,
  counters in range. Only then does it change the state.
- `BREN` is applied at the load, so the file always holds the SRAM.
- The fraction `acc`, less than one RTCCLK pulse, is not saved.

### Saving

- At `cleanup:` in `src/main.c`, whatever the exit code, `--flash-cut` included, and
  each time a system reset is taken.
- Only once the main loop has started for the first time. A run that fails in the start-up,
  a rejected file included, leaves the file as it was.
- Atomic: write `<path>.tmp` in the same directory, `fsync`, `rename`. On an error the old
  file stays, `[BACKUP] cannot write <path>: <error>` is printed, and the exit code becomes
  1 at `cleanup:`.
- `--timeout`, SIGINT, SIGTERM and SIGKILL do not save. The file keeps the state of the
  last system reset, or of the previous run.

## Integration

**Start.** `src/main.c` calls `power_on` after the images are loaded and before it waits for
GDB and enters the reset loop, then applies the options. The errors above are checked before the images run.

**Reset.** Each pass of the loop runs `mm_execution_state_reset_soc`, whose
`mm_timer_reset` calls `ops->reset`, then the MMIO registration, then `mm_timer_init`,
which calls `ops->init`. `reset` flushes the RTC at the old CPU clock before anything
else. `init` registers the regions again, reads the clocks and keeps the domain. A
failed registration prints an error.

**Time.** `src/timer.c` calls the backup ops last in init, reset and tick. All execution
paths reach it through `mm_execution_advance_cycles` (`src/execution_clock.c`).

**MMIO.** TAMP moves out of `stm32h5_mmio.c`; the RTC and the SRAM add four regions. H5F4
then uses about 155 of 256. No new `mm_prot` entry is needed, as the peripheral range
already allows reads and writes for both worlds.

**GDB.** `monitor reset` is a system reset. `monitor power-cycle` calls `power_cycle(0)`,
the same as ending the run and starting it again with the file. `docs/gdb-monitor.md`
says so.

**Web/WASM.** `mm_web_create` and `mm_web_load_elf` call `power_on`: a new device.
`mm_web_reset` keeps the domain. The options are not offered there.

**Snapshots.** Regions `RTC`, `TAMP` and `BKPSRAM` (first alias only, version 1).
`BKPSRAM` also holds `BDCR` and `PWR_BDCR`. `load` checks everything first. After a load
the RTC computes `due` again and evaluates its lines at the next tick.

**Peek.** All three regions implement `peek`. The RTC flushes a copy of its state, so a
peek takes no lock and changes nothing. A peek ignores the security gates and reads 0
with the bus clock off, as for the ADC. The real binary never enables peek, so there a
GDB or TUI read of `TR` is a real read and can take the shadow lock.

**Record and undo.** No `begin_step`/`end_step`. Before each store `--record` reads the
old value, which can take or release the shadow lock. Reverse stepping writes bytes
back: that restores the backup SRAM while `DBP` = 1, and does nothing to RTC and TAMP,
which ignore byte writes. Time does not run backwards.

`M33MU_RTC_TRACE=1` prints clock changes, resets, set times and flags.

## Tests

### Host (`tests/`)

`stm32_rtc_test.c`, the RTC with a fake `soc`:

1. Reset values, masks, unlisted offsets, narrow reads, ignored narrow writes.
2. Roll-over of second, minute, hour, day, month and year; 28 and 29 February; week day;
   stop at the end of 2099; 12 h format at noon and midnight.
3. Prescalers other than the default; `SSR` against the elapsed cycles.
4. `WPR`: each protected bit locked and unlocked, wrong key, unprotected bits of the same
   write.
5. Initialisation mode: delays, writes refused outside it, two sessions for time and
   date, `BIN` written outside it, `INITS` for 2000 and 2001.
6. Shadow registers: each lock and each release, RSF while locked, BYPSHAD = 1, reads
   after a system reset.
7. ADD1H and SUB1H, both directions of a shift, `SHPF`.
8. Calibration: 0, -487.1 and +488.5 ppm over 8 h, exact to one pulse.
9. Alarms: each mask, date and week day, sub-seconds, a date that never comes, the
   `ALRMxSSR` mirror, writes refused while enabled, automatic clear.
10. Wake-up timer: each clock, the 17-bit range, the `WUTWF` delay per clock, reload,
    `WUTOCLR` = 1, = WUT and with the 17-bit range.
11. Interrupts: `MISR`, `SMISR` and IRQ 2 and 3 per security bit, enable after the flag,
    clear in the handler, flag kept over a reset pends again. Two periods with automatic
    clear and no register access pend the line twice. An event that is set and cleared
    while the handler is active pends the line.
12. `cycles_until_event`: a tick of that length sets the flag, one cycle less does not.
    None when nothing is armed, the clock is stopped, or the flag is set without automatic
    clear. An alarm 60 days away at 250 MHz gives one hour.
13. No drift: 8 h in steps of 1, 64, 7919 and 10^9 cycles give the same result; the same
    with 1000 changes between 32 and 250 MHz.
14. One flush of 10 years equals many short ones, with automatic clear.
15. Stopped clock: no flag moves, values stay.
16. `power_on`, load, `advance_seconds`, `set_time` and a system reset, all before `init`.
17. Peek without side effects; save and load round trip; each invalid field rejected.
18. Security: `SEC` = 1; what each feature bit hides, and which writes and flag clears it
    blocks.

`stm32_tamp_test.c`:

1. Masks and reset values; the three zones from both worlds, empty zone 2, fields above 32.
2. `TAMPSEC` and `CNT1SEC`; `SECCFGR` and `PRIVCFGR` write rules, for both values of
   `bkp_priv_secure_only`, and with TrustZone off.
3. `COUNT1R` and its end value; `BHKLOCK`; `BKBLOCK`; `BKERASE` with `RPCFG0` 0 and 1.
4. Save and load.

`backup_file_test.c`:

1. Time parser: valid forms, `Z`, offsets, leap days, each reason; week days.
2. Spec parser: colons in the path, `off` limits, each reason.
3. File: round trip, missing, each reject reason with the file unchanged, a stale `.tmp`,
   a directory that cannot be written.

`stm32h5_backup_test.c`, on the three parts with `mm_cpu_lookup`:

1. Bases, SRAM size, `BDCR` reset value, one `BDCR` behind both aliases.
2. `DBP`: each kind of register and the SRAM blocked, the free `BDCR` bits per part, reads
   allowed, `DBP` = 0 again after a system reset.
3. A target reset through `mm_execution_state` keeps each row of the ownership table, also
   while `VSWRST` = 1.
4. `VSWRST` in the HAL order: domain erased, `DBP` kept, `BDCR` restored in one write.
   Writes while it is 1.
5. `RTCSEL` single write, with 00 first; LSE bits locked while LSE runs; the two warnings.
6. RTCCLK from LSE, LSI and HSE; the HSE clock lost at a system reset; `LSIRDY` with
   LSION = 0 for the RTC and for the IWDG.
7. Clock gates, with the reset value of `AHB1ENR`.
8. Security: RTC `SEC` = 1 and each feature bit, `BDCR`, `RTCPRE`, `RTCAPBEN`, `RTCAPBLPEN`,
   `VBSEC`, TrustZone off with zones set,
   MPCWM4 open, closed and across its edge; Secure code through a Non-secure SAU region;
   a byte access after one from the other world.
9. DMA to and from the SRAM.
10. HAL-ordered sequences: clock selection, init, set time and date, get time and date,
    alarm with interrupt, wake-up timer. Each poll ends inside its HAL timeout. After
    `set_time`, the clock selection for LSE, LSE bypass, LSI and HSE keeps the time.
11. A WFI bound with an alarm in one hour, alone, with TIM2 running (interrupt, output
    channel only) and with the IWDG running. No bound without an RTC event.
12. Power cycle with `BREN` 0 and 1, `off` 0 and 3600, clock LSE and LSI.
13. File payload: save, `power_on`, load, compare; a payload of another part refused.

`execution_state_test.c` gets the ops dispatch and a null pointer case. Existing tests
must pass unchanged.

### Firmware

`tests/firmware/test-stm32h5f4-rtc-backup/main.c`, register level, built with
`_signal_common/common.mk`. `test-stm32h563-rtc-backup` and `test-stm32h533-rtc-backup`
reuse it through `MAIN_SRC`. It runs Secure with SysTick off. A stage number in `BKP0R`
tells it what to do:

| Run | Options | Checks |
|---|---|---|
| 1 | empty file | `INITS` = 0. Start LSE and the RTC, set 2026-03-01 12:00:00, set `BREN`, fill `BKP1R` to `BKP30R` and the SRAM. Alarm A interrupt after 2 s of WFI. Make the RTC Secure, put `BKP0R` in zone 1 and the other backup registers in zone 2. System reset. Then: `DBP` = 0, a write without it is ignored, time runs on, `SECCFGR`, `BKP1R` and the SRAM are kept. Arm alarm B for one hour later |
| 2 | same file, `off=3600` | `INITS` = 1, time one hour later, `ALRBF` set, data kept. Eight hourly wake-up interrupts in WFI (needs `--no-realtime`). Non-secure code reads `TR` and `BKP1R` but not `BKP0R`, and cannot write the calendar, `BKP1R` or the SRAM. With MPCWM4 open for 1 KB it can use that part of the SRAM |
| 3 | same file | The time stood still. `VSWRST` clears the clock, the backup registers and the SRAM |
| 4 | `--rtc:start=2026-03-01T12:00:00` only | `BKP0R` = 0 and `INITS` = 1. Start LSE and the RTC: date, week day 7 and time are right, and an alarm A interrupt comes after 2 s |

`BKP31R` holds the second of the day at the end of a stage, for the time checks of the next
run. The Non-secure call is the small stub of the OCTOSPI fixture.

Run n passes with `BKPT` 0x70 + n. With one code for all, a run that lost its backup file or
ignored `--rtc:start` would repeat run 1 and pass. Fail: `BKPT` with the number of the
failed step.

`_signal_common/ivt.c` gets `RTC_Handler` (IRQ 2) and `RTC_S_Handler` (IRQ 3).

```sh
for t in stm32h5f4 stm32h563 stm32h533; do
  F=tests/firmware/test-$t-rtc-backup/app.bin
  B=/tmp/m33mu-rtc-$t.bkp
  rm -f $B
  run() { bkpt=$1; shift
      build/m33mu --cpu $t --no-realtime --expect-bkpt $bkpt --timeout 60 \
      --quit-on-faults "$@" $F; }
  run 0x71 --backup:file=$B
  run 0x72 --backup:file=$B:off=3600
  run 0x73 --backup:file=$B
  run 0x74 --rtc:start=2026-03-01T12:00:00
done
```

The workflow also checks that a cut file, a file of another part, and
`--rtc:start` on `nrf5340` are refused with the right message, and that a refused file or a
run with a missing image leaves the backup file byte-identical.

## Known limitations

- No tamper detection, timestamp, tamper interrupt, or erase of other secrets. The ATOSEL
  bits that `ATCR1` and `ATCR2` share on hardware (A p2290-2291) are stored separately.
- Firmware that skips its RTC clock set-up when `INITS` = 1 sees a stopped clock after
  `--rtc:start` in a new domain.
- A backup file from a run with TrustZone on keeps its `RTC_SECCFGR`. Used with TrustZone
  off, it leaves the RTC partly or fully closed.
- `BIN` ≠ 00 behaves as BCD mode; `SSRUF` and `SSCLR` have no effect.
- RTC outputs, reference clock detection, `LPCAL` and `DBG_RTC_STOP` are stored only or
  ignored. The end-of-century overflow does not reach TAMP.
- Privilege is not checked: `PRIVCFGR` is storage.
- No GTZC illegal-access event. The 0 of a blocked backup SRAM read is a choice.
- A payload carries only the SRAM size, not the part. The CPU name in the file tells H563
  and H5F4 apart.
- The WFI bound of a timer channel that has only a DMA request enabled (CCxDE) is the next
  update, not the compare.
- `RCC_RSR` is not modelled, so firmware cannot tell a power-on from a system reset by
  its flags.
- LSE and LSI are exact and start at once. There is no LSE failure.
- No Stop or Standby: a WFI is always Sleep, and RTC time runs the same in it.
- Code cannot run from the backup SRAM, TUI write watchpoints do not see it, and its ECC
  and the RAMCFG software erase (A p254-256, C p265-267) are not modelled.
- Other errata are not modelled: rare wrong calendar reads with BYPSHAD = 0 (ES0639 2.11.2,
  ES0621 2.12.2; read twice with BYPSHAD = 1), a backup-domain reset missed after a partial
  VBAT drop (all parts), `TSF` set when the timestamp is disabled, and an LSE that may not
  start with LSEDRV = 00 on H563 and H533.
- Reads by GDB or the TUI are real reads and can take the shadow lock.
- With `--no-realtime`, host input during a long WFI is seen only after the jump.
- Two m33mu processes must not share a backup file; there is no lock.

## Choices to confirm

| Choice | Default taken | Alternative |
|---|---|---|
| `BIN` = 01, 10, 11 | stored, one warning | model the 32-bit counter |
| Smooth calibration | changes the rate of the ideal LSE | store only |
| Backup SRAM without `BREN` | lost at a power cycle, with a message | always kept |
| `--timeout` and kill | do not save | write the file at each change, slower |
| `--rtc:start` with an existing file | replaces the calendar in every run | only if the clock was never set |
| Time zone offset | rejected | convert to UTC |
| `monitor power-cycle` | keeps the domain, like a run with the file | also cut VBAT |
| `RTCEN` = 0 | the RTC freezes and HAL times out. The RM only says that rtc_ck is off (A p591); a user reports the same for U575 without a clock source | check on a board |
| `--rtc:start` in a new domain | sets only the calendar | also start LSE; HAL firmware on LSI or HSE then loses the time |
