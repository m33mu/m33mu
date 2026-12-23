# GTZC illegal-access events (STM32H5)

The global TrustZone controller (GTZC) decides which SRAM blocks and peripherals are Secure. When it refuses an access, its
TZIC part latches a flag and can raise the secure `GTZC` interrupt. This document describes the model for STM32H5F4, H563
and H533. "Other SoCs" lists the few changes in shared code. "Changes for existing firmware" lists what can break an
image that used to run.

Sources: RM0481 Rev 5 (H563, H533) and RM0517 Rev 1 (H5F4). Page numbers are PDF pages. GTZC is chapter 5 in both.
**(assumed)** marks behaviour that the manuals do not state; see "Assumptions".

## Behaviour

An access passes these checks in order. The first one that refuses it decides the result.

| Check | Result when refused | TZIC event |
|---|---|---|
| SAU | SecureFault | No |
| MPU | MemManage | No |
| GTZC: data access | Read 0, write ignored, execution continues | Yes |
| GTZC: instruction fetch | BusFault, `IBUSERR` | Yes; for a Non-secure fetch **(assumed)** |
| Non-secure fetch from Non-secure-callable memory, not `SG` | SecureFault, `INVEP` | No |

The check uses the security of the bus transaction, not of the CPU:

- CPU: the final attribute of the address from the SAU and the IDAU (see "Address attribution"). A Non-secure-callable
  address gives a Secure transaction. So Secure code that uses a Non-secure address makes a Non-secure transaction.
- GPDMA: the channel's source or destination attribute.

### SRAM (MPCBB)

| Transaction | Block | `SRWILADIS` | Read or write | Fetch |
|---|---|---|---|---|
| Non-secure | Secure | any | Blocked, event | BusFault, event |
| Secure | Non-secure | 0 | Blocked, event | BusFault, event |
| Secure | Non-secure | 1 | Allowed | BusFault, event |
| Same security | | any | Allowed | Allowed |

(RM0481 p. 197-198, 251; RM0517 p. 202-203, 260.) An access that spans two blocks is refused if either block refuses it.
The event is the `SRAMx` bit. `MPCBBx_REG` is for the MPCBB registers.

`INVSECSTATE` does not affect this check. It only selects how RCC treats the SRAM clock bits (RM0481 p. 251). m33mu used
to invert the block attribute with it.

### Peripherals

Every modelled block that the GTZC protects refuses and reports. Blocks that already had a check used to test the CPU state
or the alias; on the H5 parts they now test the transaction security.

| Block | Event (register.bit) | Reported access |
|---|---|---|
| Peripherals behind TZSC `SECCFGR1-3`: USART, UART, LPUART, TIM2-5, ADC, RNG, HASH, AES, SAES, PKA, SPI, I2C, USB and its packet memory, Ethernet, ICACHE, DCACHE1, IWDG, WWDG, CRS, UCPD1 | Same position as in `SECCFGR` | Read, write, also while the clock of the block is off |
| GPDMA1, GPDMA2 | 4.0, 4.1 | Read, write |
| Flash memory | `FLASH` | Read, write and erase that the flash filter refuses |
| Flash registers | `FLASH_REG` | Read, write of a secure register |
| OTFDEC1 | 4.4 | Write of any register (RM0481 p. 1661) |
| SBS | 4.6 | Read, write of a secure register |
| RTC | 4.7 | Read, write of a globally protected register |
| TAMP | 4.8 | Read, write |
| PWR | 4.9 | Write of `SECCFGR` |
| RCC | 4.10 | Write of `SECCFGR` |
| EXTI | 4.11 | Write of `SECCFGR`; read, write of `LOCKR` |
| TZSC | 4.16 | See "Registers" |
| TZIC | 4.17 | Any Non-secure access |
| BKPSRAM | 4.20 | Read, write |

These refusals do **not** report: secured RCC and PWR bits, single protected bits in mixed RTC registers, `RTC_WPR`
(RM0481 p. 2210, 2215-2216), secured GPIO pins (RM0481 p. 624), secured EXTI inputs, secured `SBS_PMCR` bits, and reads
of any `SECCFGR` except `SBS_SECCFGR`.

**Flash memory** (RM0481 tables 60 and 61). A read of a sector of the other security gives 0. A write or an erase changes
only sectors of its own security, in both directions: otherwise nothing changes, `WRPERR` is set in the status register of
the control register that was used, and the event is reported. `NSCR` makes Non-secure erases and `SECCR` Secure ones; one
foreign sector refuses a whole bank erase. The filter needs the watermarks, `--secwm1` and `--secwm2` (`cli-usage.md`).
Without them every sector is open to both.

**Flash registers** (RM0481 p. 306, 337, 341-383). Secure: `SECKEYR`, `SECOBKKEYR`, `SECSR`, `SECCR`, `SECCCR`,
`SECOBKCFGR`, `SECBOOTR_CUR/PRG`, `SECWMxR_PRG` and `SECBBxRy`. Everything else, including `SECWMxR_CUR` and
`SECEPOCHR_CUR`, is open to both.

**SBS** (RM0481 p. 640, 647-661). Always secure: `RSSCMDR`, `EPOCHSELCR`, `SECCFGR`, `CSLCKR`, `ECCNMIR`. `SECCFGR` makes
these secure: `MESR`, `CCCSR`, `CCVALR`, `CCSWCR` (`SBSSEC`), `CFGR2` (`CLASSBSEC`), `FPUIMR` (`FPUSEC`). In `PMCR`, the
PB6-PB9 bits follow GPIOB `SECCFGR` and the Ethernet bits follow the TZSC; hidden bits read 0 and keep their value, without
an event **(assumed)**.

**EXTI** (RM0481 p. 784-821). An input set in `SECCFGRx` disappears from every other register for a Non-secure access: its
bits read 0 and ignore writes, including its `EXTICRx` field. `PRIVCFGRx` stays readable. `LOCKR` freezes `SECCFGRx` and
`PRIVCFGRx` until a reset.

SBS, UCPD1 and CRS used to keep separate registers per alias. They now have one set, like every other peripheral.

USART1-3 on H563 and H5F4 no longer act through the SAU attribute, so a refused access reads 0 like every other
peripheral instead of raising a SecureFault, and `TT` no longer reflects their TZSC bit.

Backup SRAM used to skip its check while every SRAM block was Secure. It now depends only on TrustZone being enabled, and
`stm32h5_mpcbb_any_nonsecure()` is removed.

The GPIO ports use the transaction security too. `RCC_SECCFGR` is one register behind both aliases.

### Address attribution

On the three parts, the SAU result is combined with the IDAU (RM0481 Table 8, p. 156; map on p. 131-132; RM0517 p. 141, 160):

1. SAU: Secure when disabled with `ALLNS = 0`, Non-secure when disabled with `ALLNS = 1`. When enabled, the matching region
   decides, an address without a region is Secure, and `ALLNS` has no effect.
2. If that gives Non-secure and the IDAU range is Non-secure-callable, the result is Non-secure-callable. These ranges are
   0x0C000000-0x0FFFFFFF, 0x30000000-0x3FFFFFFF and 0x50000000-0x5FFFFFFF. All other addresses are Non-secure in the IDAU.

Before, a disabled SAU always gave Secure, and an enabled one applied `ALLNS` to addresses without a region. ST's GTZC
examples for H563 and H533 run with the SAU disabled and `ALLNS = 1`.

So most of the Secure alias can be Non-secure-callable, and Non-secure code must enter it through `SG`. Any other
instruction fetched there in Non-secure state raises a SecureFault with `SFSR.INVEP`.

`BXNS` or `BLXNS` to an address that is not Non-secure, and `SG` outside Non-secure-callable memory, raise their SecureFault
at once. It used to stay pending until the next fault.

## Registers

One register set per block, visible through both aliases. Bases (Non-secure alias; the Secure alias adds 0x10000000):
TZSC 0x40032400, TZIC 0x40032800, MPCBB1 0x40032C00, then one MPCBB every 0x400.

"Non-secure" below is the transaction security, as above. Writes must be 32 bits wide; narrower writes are ignored
**(assumed)**. GDB and the undo of `--record` write single bytes, so in debug mode narrow writes work and the locks do not
apply.

| Register | Non-secure read | Non-secure write |
|---|---|---|
| TZSC `CR`, `MPCWMx`; MPCBB `CR`, `CFGLOCK1` | 0, event **(assumed)** | Ignored, event |
| TZSC and MPCBB `SECCFGR` | Value, no event | Ignored, event |
| TZSC and MPCBB `PRIVCFGR` | Value, no event | Only bits whose `SECCFGR` bit is 0; no event **(assumed)** |
| All TZIC registers | 0, event | Ignored, event |

The event is `TZSC`, `TZIC` or `MPCBBx_REG`.

- **TZIC:** `IER` is read/write. `SR` is read-only. `FCR` clears `SR` bits written as 1 and reads 0; the HAL relies on
  that, because `HAL_GTZC_TZIC_ClearFlag()` is a read-modify-write.
- **Existing bits:** `IER` and `SR` keep only the bits that the part has. Writes to other bits are ignored.
- **Locks:** `TZSC_CR.LCK` freezes `SECCFGR` and `PRIVCFGR`. `MPCWMx` `SRLOCK` freezes its own subregion (RM0517 p. 222;
  in RM0481 p. 216 and 218 either lock freezes both).
  `MPCBB_CR.GLOCK` freezes only `CR`, and `CFGLOCK1` bit y freezes `SECCFGRy` and `PRIVCFGRy`. Lock bits can be set but
  not cleared, and the write that sets one still applies its other bits **(assumed)**. A write refused by a lock raises
  no event **(assumed)**. A system reset releases them (RM0481 p. 201, 216, 251-252).
- **Reset values:** 0, except MPCBB `SECCFGR` and `PRIVCFGR`, which are all ones.
- **Privilege** rules are not modelled. `PRIVCFGR` is stored and has no effect.

### Interrupt

`GTZC_IRQn` is 8. The line is high while any `SR & IER` is not 0. `SR` latches even when the event is masked **(assumed)**;
the HAL handler masks `SR` with `IER` itself.

The NVIC model has no level input, so the GTZC evaluates the line on every new flag and every `IER` or `FCR` write. A rising
line pends the interrupt. While the line stays high, the H5 tick (`stm32h5_watchdog_tick`) pends it again when it is neither
pending nor active, so after the handler returns or after an `ICPR` write. An interrupt that is already pending stays
pending when the line falls, as in the NVIC.

### Flash event bits

CMSIS has `FLASH` at bit 2 and `FLASH_REG` at bit 3 of register 4. Both manuals have them the other way round (RM0481
p. 230-231, RM0517 p. 237). The model follows CMSIS, because firmware is compiled against it. The question is open at
[cmsis-device-h5 #13](https://github.com/STMicroelectronics/cmsis-device-h5/issues/13). Both bits are defined once, in
`cpu/stm32h5_gtzc.h`.

### TrustZone disabled

With `--no-tz` or a Non-secure image, nothing is filtered or reported. The TZIC, every `SECCFGR` except the EXTI one, the
secure flash registers, `SBS_RSSCMDR` and `SBS_CSLCKR` read 0 and ignore writes. `PRIVCFGR` resets to 0 and is fully
writable (RM0481 p. 167, 252). The choice is known only after the first reset, so the registers test it on each access. Address attribution keeps the old rules, which the forced Non-secure boot uses.

## Implementation

### Bus filter

The GTZC check is a separate step after the SAU/MPU interceptor. SoCs that install no filter keep their behaviour.

```c
enum mm_bus_verdict { MM_BUS_OK = 0, MM_BUS_RAZWI, MM_BUS_ERROR };
typedef enum mm_bus_verdict (*mm_bus_filter_cb)(void *opaque, enum mm_access_type type,
                                                enum mm_sec_state sec, mm_u32 addr, mm_u32 size);
void mm_memmap_set_bus_filter(struct mm_memmap *map, mm_bus_filter_cb fn, void *opaque);
enum mm_sec_state mm_memmap_transaction_sec(const struct mm_memmap *map, enum mm_sec_state sec, mm_u32 addr);
```

- The five accessors in `src/memmap.c` that call the interceptor (`read`, `write`, `fetch_read16`, `read8`, `write8`) call
  the filter next. This covers stacking, vector reads, exclusive accesses, and the DMA accessors, which skip only the
  interceptor.
- `sec` is the state of the CPU. The filter first looks at the address, then asks `mm_memmap_transaction_sec()`, because
  that lookup is the expensive part. It returns the DMA attribute during DMA, otherwise `map->bus_attr(addr)`.
- Without a `bus_attr` resolver (the web build) the filter sees only DMA and Non-secure CPU accesses.
- `MM_BUS_RAZWI` returns 0 or drops the write, and reports success to the caller. A dropped write is not traced.
- `MM_BUS_ERROR` is only for fetches. The accessor fails and `mm_memmap_take_bus_error()` returns true once. Each fetch
  clears the marker first, so it cannot go stale.
- `stm32h5_gtzc_register_mmio()` installs the filter.

After the filter, `mm_memmap_fetch_read16()` calls `mm_prot_ns_entry()` (`mm_memmap_set_ns_entry`) for a Non-secure fetch
of a halfword other than 0xE97F, which is both halves of `SG`. It refuses Non-secure-callable memory. Translation blocks
and single steps both fetch this way.

### Interceptor

A new target flag `MM_TARGET_FLAG_BUS_FILTER`, set for the three parts, makes `mm_prot_interceptor()` and
`mm_prot_bus_attr_for_addr()` ignore the MPCBB.

The attribution rules above apply to a target with an `idau_nsc` callback in `struct mm_target_cfg`; the address ranges are
in `stm32h5_idau_nsc()`. `mm_sau_attr_region_for_addr()` (`src/m33mu/sau.c`) uses it, so the interceptor, `BXNS`/`BLXNS`,
`SG` and `TT` agree. `--no-tz` and a Non-secure boot clear the callback.

### BusFault

For a failed fetch, `raise_mem_fault()` checks the marker before `securefault_pending` and raises a BusFault: `IBUSERR`
without `BFAR`, targeting Secure unless `AIRCR.BFHFNMINS` is 1. If `SHCSR.BUSFAULTENA` is 0, or `PRIMASK`, `FAULTMASK`,
`BASEPRI` or the priority of the current handler holds it back, it becomes a HardFault of that target state, so
`raise_hard_fault()` gets the target state as a parameter.

### Accesses that are not the CPU's

```c
enum mm_access_mode { MM_ACCESS_MODE_CPU = 0, MM_ACCESS_MODE_SPECULATIVE, MM_ACCESS_MODE_MASTER, MM_ACCESS_MODE_DEBUG };
enum mm_access_mode mm_memmap_set_access_mode(enum mm_access_mode mode);   /* returns the previous mode */
mm_bool mm_memmap_events_enabled(void);                                    /* true in CPU mode, outside a peek */
```

| Mode | Bus filter | Events | Used by |
|---|---|---|---|
| CPU | Yes | Yes | CPU, GPDMA |
| Speculative | Yes | No | Translation-block building, which fetches ahead and refetches a failed first instruction |
| Master | No; peripherals do not refuse either | No | Ethernet DMA |
| Debug | As Master, and register locks do not apply | No | GDB, TUI, coverage dump, web bridge, trace old-byte reads and undo, fault messages |

Ethernet DMA tries a Non-secure access and then a Secure one. A blocked access that "succeeds" with 0 would break that, so
it passes the filter and does not report.

Outside the CPU mode the interceptor records no fault status. A refused look-ahead fetch used to leave
`securefault_pending` set, which turned the next MemManage into a SecureFault.

A translation block caches the permission to execute, so changing a `SECCFGR` or `CR` of the MPCBB invalidates the blocks
of the SRAM bank, in both aliases.

### GTZC model

`cpu/stm32h5_gtzc.c` holds the TZSC, TZIC and MPCBB registers, the bus filter and the interrupt. The filter covers SRAM and
all peripherals behind the TZSC, which are one table of addresses and event bits (`g_tzsc_blocks`). Their models have no
check of their own. Blocks with rules per register (flash, RCC, PWR, RTC, TAMP, EXTI, SBS, GPIO, GPDMA) check in their
model. The only entry for events is:

```c
void stm32h5_gtzc_illegal_access(mm_u32 event);          /* STM32H5_GTZC_EVENT(reg, bit) */
```

It does nothing when `mm_memmap_events_enabled()` is false or TrustZone is disabled. It is called where a block refuses the
access, before the block returns.

Models shared with other SoCs (`stm32_gpdma`, `stm32_rtc`, `stm32_tamp`, `stm32_gpio`) get an optional callback, null
elsewhere, where they keep their present test. The blocks on the H5 use:

```c
mm_bool stm32h5_nonsecure_access(void);
mm_bool stm32h5_gtzc_refuses(mm_u32 event);      /* the same test; reports a refusal */
```

Both decide with the transaction security. The address comes from `mmio_active_addr()`, which the MMIO bus sets for each
access next to `mmio_active_sec()`.

The registers have `save` and `load` hooks, on one alias. Reverse stepping does not undo `SR`, like other device state.

### Flash filter on H533

The flash filter used `tz_attr_for_addr != 0` to detect TrustZone. H533 has no such hook, so its filter never ran. All three
parts now use `stm32h5_trustzone_enabled()`, which turns the filter on for H533.

### GPIO

The GPIO model already hides secured pins from Non-secure code but misses `ODR`, `LCKR` and `HSLVR` writes, and narrow
writes at odd offsets, which can overwrite `SECCFGR`. These gaps are closed. The `SECCFGR` reset value stays 0 (the manual
gives all pins secure), because changing it could break existing images.

### Other SoCs

They install no bus filter and no `idau_nsc`. These changes in shared code reach them:

- An exception that changes the security state no longer clears `CONTROL.SPSEL` of the other state.
- A refused `BXNS`, `BLXNS` or `SG` raises its SecureFault at once.
- Look-ahead and debugger accesses record no fault status.
- GPIO: the Non-secure writes described above.
- L552: a read that crosses into a flash sector of the other security gives 0.

## Changes for existing firmware

An image for the three parts can now behave differently in these cases. A refused access reads 0 silently, so look for the
flag in `TZIC_SRn` first.

- **Wrong alias.** Secure code that uses the Non-secure alias of a Secure block or peripheral, or the Secure alias of a
  Non-secure SRAM block, reads 0. The second case used to be a fault. `SRWILADIS` allows it for data.
- **GPDMA.** A channel reaches Secure memory only with `SSEC` or `DSEC`, which need its `SECCFGR` bit.
- **SAU.** With the SAU enabled, `ALLNS` no longer opens addresses without a region. Non-secure code that branches into
  Non-secure-callable memory anywhere but at an `SG` faults.
- **Refused `BXNS` or `BLXNS`** faults at the branch, not later or never.
- **Flash.** With the watermarks set, a write or erase of a sector of the other security is refused with `WRPERR`, from both
  states. On H533 the filter is new. The secure flash registers read 0 for Non-secure accesses.
- **GPIO.** Secure code that uses the Non-secure alias of a port cannot reach secured pins.
- **GTZC registers** ignore writes narrower than 32 bits. `INVSECSTATE` no longer inverts the SRAM blocks.
- **H563.** `AESSEC` and `SAESSEC` protect nothing, because the part has neither block.

## Assumptions

None of this has been checked on a board.

| Question | Choice | Reason |
|---|---|---|
| Does a blocked Non-secure **read** of SRAM or a TZSC peripheral raise an event? | Yes | Chapter 5 names only writes, but the DMA table (RM0481 p. 162) and the flash, RTC, TAMP and SBS text say it for reads |
| What does a blocked Secure read of a Non-secure SRAM block return? | 0 | As for DMA and flash |
| Does a blocked **Non-secure** fetch also set the flag? | Yes | The manual states only the bus error. For a Secure fetch from a Non-secure block it states the event (RM0481 p. 197) |
| Does a write refused by a lock raise an event? | No | The manuals only say "ignored" |
| Is `SR` set while masked? | Yes | `IER` is described as an interrupt enable, and the HAL masks `SR` itself |
| Non-secure read of a secure-only TZSC or MPCBB register | 0, event | As for the TZIC |
| Non-secure write of `PRIVCFGR` bits owned by Secure | Ignored, no event | The HAL does this in normal use |
| Narrow writes to GTZC registers | Ignored | The manual allows only words |
| `EXTI_SECCFGR`, `EXTI_LOCKR`, TZSC `CR` and `MPCWMx`, MPCBB `CR` and `CFGLOCK1` with TrustZone disabled | Read and write | RM0481 p. 167 says that all secure registers read 0; the model does that only for the ones listed above |
| `MPCWMx` `SRLOCK` on H563 and H533 | Freezes its own subregion | RM0481 p. 216 and 218 say that either lock freezes both; RM0517 is explicit, and the block is the same |

## Not modelled

- Events of blocks that m33mu does not model on these parts, such as FDCAN, I3C, SDMMC, SAI, OTFDEC2 and, on the H5F4, USB
  OTG.
- OCTOSPI and its memory windows, FMC. To follow with the OCTOSPI model.
- Secure access to Non-secure backup SRAM: it only warns, as before.
- Privilege rules, including the `SPRIV` bits of PWR and RCC, who may write `FLASH_PRIVCFGR` and `FLASH_PRIVBBxRy`
  (RM0481 p. 357, 370), and the GTZC clock enable (`TZSC1EN`).
- Flash fetches, and a Secure fetch from a Non-secure peripheral (RM0481 p. 198).
- Most bits that `RCC_SECCFGR` and `PWR_SECCFGR` protect: only the RTC, LSI, LSE and backup domain ones are. `INVSECSTATE`
  has no effect, because the SRAM clock bits of RCC are not modelled.
- The second view of the SRAM at 0x0A000000 and 0x0E000000 (RM0517 p. 141). m33mu has separate memory at 0x0A000000, which
  the GTZC does not check.
- A misaligned access that crosses the end of an SAU region: the SAU attribute of its first byte counts.
- `MPCWMxAR` and `MPCWMxBR` reset to 0 with TrustZone disabled; the manual gives 0x08000000.

## Tests

Host tests, `tests/stm32h5_gtzc_test.c`:

- `IER`, `SR`, `FCR`, masked events, interrupt 8 (raise, clear, pend again), valid bits of the three parts
- Register access from both security states, and every lock, with its release on reset
- SRAM: the table above, both aliases, an access across two blocks, DMA, and an SAU-Secure address that still faults
- Non-secure fetch from Non-secure-callable flash and SRAM: only `SG` passes
- Byte writes in debug mode, also to locked registers
- Attribution: `SAU_CTRL` 0 to 3, a region over a Secure alias, 0x10000000, 0x70000000 and 0x90000000, `BLXNS` and `SG`
  with the SAU disabled and `ALLNS = 1`
- Blocked fetch: bus-error marker
- Flash write and erase in both directions, and a read across the watermark
- Translation-block look-ahead, reverse steps, the Master mode and a snapshot
- Each reporting block: the right bit, read 0, write ignored; Secure code through a Non-secure address, and a Non-secure
  DMA channel on a Secure alias
- A second flag while interrupt 8 is active: pended again after the handler
- Flash registers, EXTI, SBS and OTFDEC1: every secure register, partly hidden registers, byte accesses, `EXTI_LOCKR`, and
  their behaviour with TrustZone disabled
- No event: secured RCC bits, `SECCFGR` reads, speculative and debug accesses, TrustZone disabled

`tests/prot_sau_nsc_test.c`: the H563 USART3 case expected a SecureFault and now expects read 0 and an event. The cases with
a generic target stay. `tests/stm32h5_backup_test.c`: a Non-secure read of backup SRAM is refused from the start.

`tests/exception_bus_fault_test.c`: the state and priority of the BusFault, its escalation, and a refused `BXNS` or `BLXNS`.
`tests/gdbstub_packet_test.c`: the debugger passes the filter.

Firmware, `test-stm32{h5f4,h563,h533}-gtzc-illegal-access`: Non-secure code reads and writes a Secure SRAM block, a Secure
timer and SPI, and reads `FLASH_SECCR`. The Secure `GTZC` handler records and clears the flags, Non-secure code continues,
and the data is unchanged. A Non-secure call into a Secure block ends in a BusFault. The partition lock is checked last. The tests
run without `--quit-on-faults`, because the BusFault is intended.
