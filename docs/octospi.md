# OCTOSPI with external NOR and PSRAM on STM32H5

Targets: `stm32h5f4` (two OCTOSPI ports), `stm32h563` and `stm32h533` (one).
Other parts are unchanged and only gain one `0` in the CPU table.

m33mu had no OCTOSPI on H5: the registers were unmapped and every access to
0x90000000 faulted. Firmware that keeps a staging image in an external PSRAM
and a journal in an external NOR flash could not run. This change adds the
OCTOSPI controller (`cpu/stm32_octospi.c`), a NOR and a PSRAM device behind it,
the memory-mapped windows, the DMA requests and the `--octospi` option.

Sources, with the short names used below (page numbers are PDF pages):

| Name | Document |
|---|---|
| A | RM0481 Rev 5 (H563/H533), chapter 24 for OCTOSPI. Chapter 25 is H543/H553 only (p1047) and does not apply |
| C | RM0517 Rev 1 (H5F4), chapter 26 for OCTOSPI, 27 for OCTOSPIM, 29 for DLYB |
| HAL | STM32CubeH5 `stm32h5xx_hal_xspi.c` and `stm32h5xx_ll_dlyb.c`, main branch (line numbers of the copy read on 2026-12-22) |
| ES0565 | Errata sheet of H562/H563/H573, Rev 9. The H533 and H5F4 sheets were not checked for OCTOSPI |
| W128, W256 | Winbond W25Q128JV Rev I, W25Q256JV Rev G |
| A6404 | AP Memory APS6404L-3SQR Rev 2.3 |
| A6408, A128, A256 | AP Memory APS6408L-OBMx Rev 3.9, APS12808L-OBMx Rev 3.0a, APS256XXN-OBx9 Rev 1.2 |

"Choice" marks model behaviour that no source states. UNVERIFIED marks a fact
that was not confirmed.

## Goals and non-goals

Goals:
- Indirect read and write, automatic status polling and memory-mapped read and
  write, with the flags, interrupts, abort and DMA requests that the H5 HAL
  XSPI driver and register-level drivers depend on.
- A quad NOR with a busy time that auto-polling can wait for, and a quad or
  octal PSRAM, chosen on the command line.
- Both ports at once on H5F4.

Non-goals: executing code from the window (XIP), HyperBus transactions,
dual-memory mode, signal timing, bandwidth, caches, OTFDEC on the new windows.
See "Known limitations".

## Terms

| Term | Meaning |
|---|---|
| Instance | One controller, OCTOSPI1 or OCTOSPI2. Index 0 or 1 in the code |
| Port | The pins a device is soldered to, 1 or 2. `--octospi:<port>` names a port |
| Window | The 256 MB address range of an instance |
| Command | One device operation: instruction, address, alternate bytes, dummy cycles, data |
| Transaction | What the device sees between NCS falling (`begin`) and rising (`end`). A command is one transaction unless CSBOUND splits it |
| Open | A transaction whose `end` has not been called |
| DR access | A read or write of `OCTOSPI_DR` that the controller accepts, by the CPU or the DMA |
| Pass | One run of the DMA service loop |

## Per-target facts

| | H533 | H563 | H5F4 | Source |
|---|---|---|---|---|
| Ports | 1 | 1 | 2 | A p991, C p1102 |
| OCTOSPI1 registers (NS / S) | 0x47001400 / 0x57001400 | same | same | A p134, p139; C p142 |
| OCTOSPI2 registers | - | - | 0x47002400 / 0x57002400 | C p142 |
| OCTOSPIM register | - | - | 0x47003400 / 0x57003400 | C p142 |
| DLYBOS1 | 0x4600F000 / 0x5600F000 | same | same | A p134, p139; C p142 |
| DLYBOS2 | - | - | 0x4600F400 / 0x5600F400 | C p142 |
| OCTOSPI1 window | 0x90000000 | same | same | A p131-132, C p141 |
| OCTOSPI2 window | - | - | 0x70000000 | C p141 |
| IRQ | 78 | 78 | 78, 150 | A p762, p767; C p881, p883 |
| GPDMA request (`REQSEL`) | 57 | 57 | 57, 143 | A p681; C p685, p687 |
| `CR.MSEL` | bit 7 | bit 7 | bit 30 (see Registers) | A p1023, C p1133 |
| `CR.CSSEL`, `CR.NOPREF`, `DCR1.EXTENDMEM`, `DCR3.MAXTRAN` | - | - | present | C p1102, p1134, p1137, p1140 |

Each register block is 0x400 bytes, each window 0x10000000. One request number
serves both directions, on GPDMA1 and GPDMA2.

RCC (offsets from 0x44020C00 / 0x54020C00) and GTZC1:

| | OCTOSPI1 | OCTOSPI2 (H5F4) | OCTOSPIM (H5F4) | Source |
|---|---|---|---|---|
| `AHB4RSTR` 0x06C, `AHB4ENR` 0x094, `AHB4LPENR` 0x0BC | bit 20 | bit 21 | bit 22 | A p540, p554, p568; C p549-550, p562-563, p576 |
| Kernel clock select (00 = HCLK4) | `CCIPR4` 0x0E4 [1:0] | `CCIPR5` 0x0E8 [13:12] | - | A p588; C p592-593 |
| `TZSC_SECCFGR3` (0x018) | bit 24 | bit 25 | bit 5 | A p206-207; C p211-213 |
| MPCWM controller in TZSC | 1, at 0x40 | 5, at 0x80 | - | A p195, C p200; 0x80 is from the RM formula and CMSIS |

The windows have no Secure alias (A p124) and the IDAU marks them Non-secure
(figures A p131-132, C p141), so the SAU gives the attribute (A p156, C p160).

## Decisions

| Decision | Reason |
|---|---|
| Data moves in zero time. Virtual time passes only for the NOR busy time, the polling interval and the memory-mapped timeout | Same model as SPI and ADC DMA; 1 instruction = 1 cycle |
| The FIFO is real for indirect reads (32 bytes, refilled after each pop). Indirect writes go straight to the device, so `FLEVEL` reads 0 and `FTF` stays 1 in FMODE = 00 | A driver sees every flag it waits for; no write ever stalls |
| Polling starts on the `IR` write (ADMODE = 0) or the `AR` write (ADMODE ≠ 0), never on `CCR` | C p1125 says `CCR`, but lists `CCR` before `IR` in the same sequence; C p1120 says it begins as an indirect read; HAL rewrites `IR` or `AR` (l.1877-1897) |
| The first poll runs at the start, the next ones each period | A match that is already true is seen at once |
| `TEF`: the command does not run, `BUSY` stays 0, `TCF` is not set. Checked at the trigger and only when ADMODE ≠ 0 | Choice. The RM only says that `TEF` is set (C p1127-1128); a stale `AR` must not fail a command without address |
| Abort completes inside the `CR` write | HAL_XSPI_Abort_IT clears `FMODE` in the next statement, which `BUSY` = 1 would block |
| `ABORT` with `BUSY` = 0 does nothing, `TCF` included | Choice. HAL aborts only when `BUSY` = 1 |
| `EN` = 0 ends everything like an abort but does not set `TCF`; registers and latched flags stay | Choice for `TCF`; C p1121, p1136 for the rest |
| `FTF` reads 0 while `EN` = 0 | `SR` resets to 0 (C p1140), while an enabled idle FMODE = 00 must show 1 for HAL_XSPI_Transmit (l.1207) |
| Leaving polling mode drops the polling `FTF` and data | Choice. Otherwise the next HAL_XSPI_Receive reads `DR` too early |
| A window fault is a refused bus access: MemManage for the CPU, `DTEF` for the DMA | m33mu has no BusFault path for memory accesses (`raise_mem_fault` in `src/main.c`) |
| Memory-mapped write with `WCCR.DQSE` = 0: fault in the RM's cases (octal DTR, dual-memory, HyperBus); otherwise it works and warns once | C p1128. ES0565 2.5.1 says every such write fails on H563; H533 and H5F4 are UNVERIFIED |
| `BERRF`, `BERRIE`, `ADOFF`, `ADOFFEN` are reserved: read 0, writes ignored | Both feature tables say "not available" (A p991, C p1102), although CMSIS defines them for H5F4. HAL does not use them |
| Consecutive memory-mapped stores form one transaction, which ends at a non-sequential store, a read, the timeout, an abort, `EN` = 0 or a reset | The ST NOR example programs a page with byte stores after one WREN. Ending on a read or a jump is a choice |
| CSBOUND is modelled; REFRESH, MAXTRAN, wrap and delays are stored only | A NOR sees the split (the second program has no WREN); nothing else is visible to firmware |
| The device rejects a wrong line mode or address length with one warning | It exposes a wrong driver configuration instead of returning plausible data |
| Dummy cycles are not checked | Drivers disagree: ST's BSP uses latency - 1, Zephyr does not |
| The windows are MMIO regions, present only when `--octospi` is given | `ram_regions` is static and always accessible; without the option nothing changes for existing `--spiflash:...:mmap=` users |
| A Non-secure transaction to a range that MPCWM does not open reads 0, its writes are ignored, and it warns once per reset | With TZEN = 1 the window is Secure until MPCWM opens it (A p200, C p205). The RMs state an illegal-access event for a Non-secure write and a bus error for a fetch, but no result for a data read (A p197, C p202): reading 0 is a choice and UNVERIFIED |
| A warm reset keeps device contents, busy time, WEL and QPI/address modes | The external device stays powered |
| 66/99 ends a NOR operation in progress | The datasheet says so (W128 p60, W256 p78), and Zephyr resets the flash at start-up in case an erase was running |
| `MUXEN` = 1 routes both instances to one port, without arbitration time | HAL_XSPIM_Config sets `MUXEN` for a single instance on the other's default port, and between the two calls of a port swap (l.2855, l.2947-2959) |
| `AHB4RSTR` resets the instances and OCTOSPIM | HAL_XSPI_DeInit and MspDeInit use it |
| NOR array and file handling move to a shared `nor_array`; `spiflash.c` keeps its command set, ID and zero busy time | No copy, no change for `--spiflash` |

## Controller

### Registers

All reset to 0. "Lock" = the write is ignored while `BUSY` = 1 (A p1015,
C p1126). Bits outside the mask read 0. Unlisted offsets read 0 and ignore
writes.

| Offset | Name | Mask H563/H533 | Extra bits on H5F4 | Lock |
|---|---|---|---|---|
| 0x000 | CR | 0x30DF1FCF | see below | per bit |
| 0x008 | DCR1 | 0x071F3F0B | 0x00200000 | yes |
| 0x00C | DCR2 | 0x000700FF | - | yes |
| 0x010 | DCR3 | 0x001F0000 | 0x000000FF | yes |
| 0x014 | DCR4 | 0xFFFFFFFF | - | yes |
| 0x020 | SR | read only | - | - |
| 0x024 | FCR | 0x0000001B, write 1 to clear, reads 0 | - | no |
| 0x040 | DLR | 0xFFFFFFFF | - | yes |
| 0x048 | AR | 0xFFFFFFFF | - | yes, and while FMODE = 11 |
| 0x050 | DR | FIFO port | - | - |
| 0x080 | PSMKR | 0xFFFFFFFF | - | yes |
| 0x088 | PSMAR | 0xFFFFFFFF | - | yes |
| 0x090 | PIR | 0x0000FFFF | - | yes |
| 0x100, 0x140, 0x180 | CCR, WPCCR, WCCR | 0x2F3F3F3F | - | yes |
| 0x108, 0x148 | TCR, WPTCR | 0x5000001F | - | yes |
| 0x110, 0x150, 0x190 | IR, WPIR, WIR | 0xFFFFFFFF | - | yes |
| 0x120, 0x160, 0x1A0 | ABR, WPABR, WABR | 0xFFFFFFFF | - | yes |
| 0x130 | LPTR | 0x0000FFFF | - | yes |
| 0x188 | WTCR | 0x0000001F | - | yes |
| 0x200 | HLCR | 0x00FFFF03 | - | yes |

`CR` bits (A p1021-1024, C p1133-1136):

| Bits | Name | While BUSY = 1 |
|---|---|---|
| 0 `EN`, 1 `ABORT`, 2 `DMAEN`, 12:8 `FTHRES`, 16 `TEIE`, 17 `TCIE`, 18 `FTIE`, 19 `SMIE`, 20 `TOIE` | | writable |
| 3 `TCEN`, 6 `DMM`, 22 `APMS`, 23 `PMM`, 29:28 `FMODE`, `MSEL` | | locked |
| 24 `CSSEL` (H5F4) | | locked |
| 25 `NOPREF` (H5F4) | | writable; stored only |

`CR` masks: H563/H533 0x30DF1FCF (`MSEL` = bit 7), H5F4 0x73DF1F4F (`MSEL` =
bit 30). `ABORT` is in the mask as a write action and always reads 0. `MSEL` is
stored only: the device answers whatever its value. For H5F4, C p1133 says that
bit 30 is mirrored in bit 7, but C p1135 marks bit 7 reserved; the model keeps it
reserved (choice). `CSSEL` resets to 0 on both instances (C p1133), although
C p1162 gives 1 as the default of OCTOSPI2.

While `DMM` = 1, `AR` bit 0 reads 0 and `DLR` bit 0 reads 1, and commands use
these values (C p1142-1143).

Byte and half-word accesses read their lanes, and writes merge into the current
value. An access that crosses a word reads 0 and is ignored (choice). A write
to any byte of `IR` or `AR` counts as a write of the register for the triggers.

`SR` is computed on each read: `FLEVEL` [13:8], `BUSY` 5, `TOF` 4, `SMF` 3,
`FTF` 2, `TCF` 1, `TEF` 0.

### Triggers

With `EN` = 1, `BUSY` = 0 and FMODE ≠ 11 (A p1007, C p1118):

| FMODE | DMODE | ADMODE | Starts on |
|---|---|---|---|
| 00 | 0 | 0 | `IR` write |
| 00 | 0 | ≠ 0 | `AR` write |
| 00 | ≠ 0 | any | first `DR` write |
| 01, 10 | any | 0 | `IR` write |
| 01, 10 | any | ≠ 0 | `AR` write |

- Writing the value already present triggers too (C p1118).
- `ABR`, `CCR`, `DLR` and every `W*`/`WP*` register never trigger.
- `EN` = 0 stores the register and starts nothing (choice).
- Reserved mode codes 5-7 give 0 lines but count as "not 0" (choice).
- The device gets the instruction, address and alternate bytes cut to their byte
  count, as on the wire. An absent phase has 0 lines, 0 bytes and value 0.
- `IMODE` = `ADMODE` = `ABMODE` = `DMODE` = 0 starts nothing (choice): a driver
  that writes `IR` before `CCR` after reset must not get a spurious `TCF`.
- A stale `CCR` with an address and no data makes any later `AR` write in
  FMODE = 00 send that command again, for example a HAL `WRITE_CFG` right after
  an erase. This follows the RM rule and is kept.

At the trigger, with `size` = 2^(DEVSIZE+1) in 64 bits:

- First, with DMODE = 100 and DDTR = 1, an indirect read, or an indirect write with
  `CCR.DQSE` = 0, clears bit 0 of AR and sets bit 0 of DL for the rules below, and
  warns once if that changes either (A p1020, C p1131-1132). The registers keep
  the written values (choice).
- `len` = 0 if DMODE = 0; min(DL, 3) + 1 when polling; `size` - (ADMODE ? AR :
  0) if DL = 0xFFFFFFFF, without limit if also DEVSIZE = 0x1F; else DL + 1.
- If ADMODE ≠ 0: `TEF` = 1 and no command when AR ≥ `size`, or when
  FMODE is 00/01 and AR + `len` > `size`. A `DR` write that triggers this is
  dropped. The unlimited case has no `TEF`.

### Indirect mode

State: `remaining` (bytes still to move on the device side), a 32-byte FIFO, and
the open transaction.

**No data** (DMODE = 0): `begin`, `end`, `TCF` = 1. `BUSY` never shows 1.
FMODE = 01 with DMODE = 0 is treated the same (choice; the RM forbids it).

**Read**: `begin`, then *fill*: while the FIFO has room and `remaining` > 0, read
one device byte. When `remaining` reaches 0: `end`, `TCF` = 1. Every `DR` read
pops 1, 2 or 4 bytes, little-endian, then fills again. A `DR` read wider than
what is left returns the bytes there are, with 0 above them. So `TCF` can be 1
with `FLEVEL` > 0, as HAL's `TC` handler expects (l.648-654).

**Write**: the first `DR` write does `begin`. Each `DR` write sends its 1, 2 or 4
bytes, low byte first, until `remaining` is 0; the bytes beyond are dropped
(C p1119). At 0: `end`, `TCF` = 1. The next `DR` write starts a new command.

**DR access rules** (C p1143): offset 0x050 only; accesses at 0x051-0x053 read 0
and are ignored.

| FMODE | DR read | DR write |
|---|---|---|
| 00 | 0 | as above; ignored if DMODE = 0 or `EN` = 0 |
| 01 | pop; 0 if the FIFO is empty (choice) | ignored |
| 10 | last status; clears `FTF` | ignored |
| 11 | 0 (C p1126) | ignored |

**CSBOUND** (C p1116-1117): with CSBOUND = n > 0 and ADMODE ≠ 0, before moving a
byte whose address is a multiple of 2^n, other than the first of the command,
the controller calls `end` and `begin` with that address. The same applies to
memory-mapped transactions, but not to a polling read (at most 4 bytes).

**Chip select** (H5F4): with `DCR1.EXTENDMEM` = 1 the address chooses it: NCS1
below 2^DEVSIZE, NCS2 from there on, NCS1 without address (choice). `CSSEL` is
then ignored, and crossing 2^DEVSIZE splits the transaction like CSBOUND
(C p1130, p1137). Otherwise `CSSEL` chooses.

**Release**: `stm32_octospi_release` calls `end` on the open transaction. A
memory-mapped one becomes closed. An indirect one is marked `released`, and
`begin` is sent again at `cur_addr` before its next byte, as the hardware does
after losing the bus (C p1117). Without an address the command restarts from its
beginning. For a page program this second command has no WREN, so the NOR
ignores it.

### Automatic status polling

Start: `BUSY` = 1, one poll at once, `next_poll` = `now` + `period`.

One poll: `begin`, read `len` bytes, `end`. The bytes go to `poll_data`, first
byte in bits 7:0, unread bytes 0. `FTF` = 1. Match (C p1120):
- `PMM` = 0: (`poll_data` ^ `PSMAR`) & `PSMKR` = 0. A mask of 0 matches (choice).
- `PMM` = 1: ~(`poll_data` ^ `PSMAR`) & `PSMKR` ≠ 0.

The mask is in `PSMKR` (0x080) and the match value in `PSMAR` (0x088), as in the
register descriptions; C p1120 calls the mask register `PSMAR` by mistake.

On a match `SMF` = 1, and with `APMS` = 1 polling ends and `BUSY` = 0. `TCF` is
not set. With `APMS` = 0 polling goes on until an abort or `EN` = 0.

`period` = (`PIR` + 16) × (PRESCALER + 1) CPU cycles. 16 is the frame length of
an 8-bit instruction and 8-bit status on one line, a fixed choice that keeps the
period above 0 with `PIR` = 0. The kernel clock is always taken as HCLK.

### Memory-mapped mode

FMODE = 11 starts nothing; `BUSY` = 0 until the first good window access, then 1
until an abort, `EN` = 0 or a reset (C p1121). Reads use
`CCR`/`TCR`/`IR`/`ABR`, writes use `WCCR`/`WTCR`/`WIR`/`WABR`. `DLR` is ignored.

A window access of `size` bytes at `offset` is refused (callback returns
`MM_FALSE`, no flag changes, `BUSY` unchanged) when (C p1128):
1. the clock is off, `EN` = 0 or `FRCK` = 1;
2. FMODE ≠ 11;
3. `offset` + `size` > min(2^(DEVSIZE+1), 256 MB);
4. DMODE = 0 in the `CCR` (read) or `WCCR` (write), unless MTYP is HyperBus (100
   or 101);
5. it is a write, `WCCR.DQSE` = 0, and `WCCR` selects 8 data lines with DDTR, or
   DMM = 1, or MTYP is HyperBus;
6. it is a write to an odd address with DMM = 1 (A p1020, C p1131);
7. DMM = 1 with 8 data lines.

Otherwise:

```
want = read ? OPEN_MM_READ : OPEN_MM_WRITE
if open != want or cur_addr != offset:
    close the open transaction, if any
    begin(command from CCR.. or WCCR.., address = offset)
move size bytes, low byte first, applying CSBOUND
mm_busy = 1
to_deadline = now + LPTR.TIMEOUT * (PRESCALER + 1) + 64
```

Any alignment works. ADMODE = 0 sends no address and otherwise behaves the same.

**Timeout**: with `TCEN` = 1 and a transaction open, reaching `to_deadline`
closes the transaction and sets `TOF`; `BUSY` stays 1 (C p1120: only NCS is
released). It applies after reads and writes and whatever `NOPREF` is (choice).
The 64 extra cycles cover the translation-block path, which adds the time of up
to 64 instructions (`ops[64]`, `src/m33mu/code_cache.c`) after the block ran:
the timeout can be late by one block but never splits a store sequence early.

There is no prefetch buffer: each load reads the device.

### Abort, disable, FRCK, reset

- `ABORT` = 1 with `BUSY` = 1: close the transaction, empty the FIFO, stop
  polling, clear `mm_busy` and `frck_busy`, set `TCF`. In a `CR` write the locked
  bits are masked first, with the `BUSY` before the abort, then the abort runs.
- Closing a page program commits the bytes received so far, which is what a NOR
  does when NCS rises.
- `EN` 1 → 0: the same without `TCF`, also when the same write sets `ABORT`.
- Both clear the polling `FTF`. `poll_data` stays readable in `DR` until `FMODE`
  changes.
- `frck_busy` is set, so `BUSY` = 1 and no command starts, only when a `DCR1` write
  takes `FRCK` from 0 to 1 with `EN` = 1, or a `CR` write takes `EN` from 0 to 1 with
  `FRCK` = 1. An abort clears it and sets `TCF`; a later `CR` write with `EN` already
  1 does not set it again. `FRCK` keeps its value until software clears it
  (C p1138), and no command starts while `EN` = 1 and `FRCK` = 1. HAL_XSPI_DLYB_SetConfig
  and _GetClockPeriod set `FRCK`, abort, clear `FMODE`, then clear `FRCK`.
- RCC or system reset: close the transaction, all registers and state 0. `now`
  keeps counting.

### Flags

| Flag | Set | Cleared |
|---|---|---|
| `BUSY` | indirect transaction open, or FIFO not empty, or polling, or `mm_busy`, or `frck_busy` | when none holds |
| `TCF` | last byte moved on the device side; no-data command done; abort with `BUSY` = 1 | `FCR` bit 1, reset |
| `FTF` | FMODE 00 and `EN` = 1: always. FMODE 01: `FLEVEL` > FTHRES, or `remaining` = 0 and `FLEVEL` > 0. FMODE 10: each poll | FMODE 01: when the condition ends. FMODE 10: `DR` read, abort, `EN` = 0, FMODE change |
| `SMF` | polling match | `FCR` bit 3, reset |
| `TEF` | see Triggers | `FCR` bit 0, reset |
| `TOF` | memory-mapped timeout | `FCR` bit 4, reset |

Starting a command clears no latched flag.

### Interrupt

One line per instance, a level: (`TEF`&`TEIE`) | (`TCF`&`TCIE`) | (`FTF`&`FTIE`) |
(`SMF`&`SMIE`) | (`TOF`&`TOIE`). Same pattern as `adc_irq_eval`
(`cpu/stm32_adc.c`): if the level is 1, pend the NVIC line unless it is already
pending; if its handler is active, set `irq_held` and evaluate again on each
tick until the handler has returned. Evaluated after every register write, `DR`
access, window access, tick and DMA pass. HAL serves one flag per entry and
enables `TCIE` after `TCF` may already be set, so both the level and the
re-evaluation are needed.

### DMA requests

Request level: `EN` = 1, `DMAEN` = 1, `FTF` = 1, and FMODE = 01, or FMODE = 00
with DMODE ≠ 0. Never in polling or memory-mapped mode (C p1135). The router and
its rules are those of [dma-requests.md](dma-requests.md).

```
service(s):
    if dma_busy: return
    dma_busy = 1; dma_more = 0; dma_rerun = 0
    for n = 0; ; n++:
        if not request level: break
        if n == 1024: dma_more = 1; break
        before = dr_count
        if dma_request(line) == NONE:
            if dma_rerun: dma_rerun = 0; continue
            break
        if dr_count == before: warn once; break
    dma_busy = 0
    irq_eval
```

`dr_count` counts `DR` accesses, dropped bytes and writes dropped by `TEF` or
`FRCK` included, so a channel drains without the no-progress warning. The pass runs at the end
of every register write, after a CPU `DR` access, on each tick if `dma_more`, and
from the router's ready callback; the callback only sets `dma_rerun` while
`dma_busy` = 1. The limit of 1024 beats keeps a circular channel from hanging a
register write; longer transfers go on at the next ticks.

One request moves one beat, so bursts are served as single beats, and a tail
shorter than FTHRES + 1 still requests because `FTF` stays 1 for it. HAL's
receive order (channel on, `AR` written, then `DMAEN`) works because the request
is a level.

### Timing

| Operation | Virtual time |
|---|---|
| Register access, indirect data, window access, DMA beat, abort | none |
| NOR program, erase, status write | the busy time of the device |
| Polling | `period` between polls |
| Memory-mapped timeout | `to_deadline` |

`stm32_octospi_tick(s, cycles)`:
1. `now` += `cycles`.
2. If polling and `now` ≥ `next_poll`: advance `next_poll` by whole periods to the
   first value > `now`, and do **one** poll. Polls skipped inside one tick would
   have read the same status, except a busy bit that dropped, which the poll at
   `now` sees.
3. If a memory-mapped transaction is open, `TCEN` = 1 and `now` ≥ `to_deadline`:
   timeout.
4. If `dma_more`: `service`.
5. If `irq_held`: `irq_eval`.

The devices tick before the controllers, so a poll sees the elapsed busy time.

`stm32_octospi_cycles_until_event(s)` returns the minimum of, or
`STM32_OCTOSPI_NO_EVENT`:
- `dma_more`: 1;
- `TCEN` = 1 with a transaction open: `to_deadline` - `now` (at least 1);
- polling with `FTIE` = 1 and `FTF` = 0: `next_poll` - `now`;
- polling with `SMIE` = 1, `SMF` = 0 and a `poll_data` that matches (only with
  `APMS` = 0): `next_poll` - `now`, as each matching poll sets `SMF` again;
- polling where the last poll read a busy device: the first poll time at or
  after the end of the busy time, from the device's `busy_cycles`. Without this,
  a WFI during a 45 ms erase would wake for each of some 100000 polls.
- polling where the last poll read an idle device: nothing more, as the status
  cannot change. `poll_saw_busy` (`busy_cycles` > 0 at the last poll) records
  which case applies.

## Interface: controller and devices

New `include/m33mu/octospi_dev.h` (after the license header):

```c
#ifndef M33MU_OCTOSPI_DEV_H
#define M33MU_OCTOSPI_DEV_H

#include "m33mu/types.h"

#define MM_OCTOSPI_PORTS 2

/* One command as sent on the wire. Line counts are 0 (phase absent), 1, 2, 4 or 8. */
struct mm_octospi_cmd {
    mm_u32 instr;
    mm_u32 addr;
    mm_u32 alt;
    mm_u8 instr_lines;
    mm_u8 instr_bytes;
    mm_u8 addr_lines;
    mm_u8 addr_bytes;
    mm_u8 alt_lines;
    mm_u8 alt_bytes;
    mm_u8 data_lines;
    mm_u8 dummy;
    mm_bool data_dtr;
};

/* begin: NCS falls, phases up to the dummies. read/write: one data byte.
 * end: NCS rises. peek: array byte without side effects. busy_cycles: CPU
 * cycles until the device is ready, 0 when it is. */
struct mm_octospi_dev_ops {
    void (*begin)(void *ctx, const struct mm_octospi_cmd *cmd);
    mm_u8 (*read)(void *ctx);
    void (*write)(void *ctx, mm_u8 value);
    void (*end)(void *ctx);
    mm_u8 (*peek)(void *ctx, mm_u32 addr);
    void (*tick)(void *ctx, mm_u64 cycles);
    mm_u64 (*busy_cycles)(void *ctx);
    void (*shutdown)(void *ctx);
};

struct mm_octospi_dev {
    const struct mm_octospi_dev_ops *ops;
    void *ctx;
};

enum mm_octospi_kind {
    MM_OCTOSPI_NOR = 0,
    MM_OCTOSPI_PSRAM = 1
};

struct mm_octospi_cfg {
    int port;               /* 1-based */
    enum mm_octospi_kind kind;
    mm_u32 size;            /* bytes, power of two */
    mm_bool octal;          /* PSRAM only */
    mm_u32 busy_pct;        /* NOR only: percent of the typical busy times */
    char path[256];         /* NOR only: "" = not saved */
};

/* spec is the text after "--octospi:". On failure *err names the reason. */
mm_bool mm_octospi_dev_parse_spec(const char *spec, struct mm_octospi_cfg *out,
                                  const char **err);
mm_bool mm_octospi_dev_register_cfg(const struct mm_octospi_cfg *cfg);
const struct mm_octospi_dev *mm_octospi_dev_get(int port);
const struct mm_octospi_cfg *mm_octospi_dev_info(int port);
mm_u32 mm_octospi_dev_count(void);
/* Converts busy times to CPU cycles when an operation starts. */
void mm_octospi_dev_set_clock(mm_u64 (*cpu_hz)(void));
void mm_octospi_dev_tick_all(mm_u64 cycles);
void mm_octospi_dev_shutdown_all(void);

#endif /* M33MU_OCTOSPI_DEV_H */
```

- `read` outside a data-out command and any byte of a rejected command return
  0xFF. `get` and `info` return 0 for an empty or invalid port.
- Without `set_clock`, devices assume 64 MHz.
- `register_cfg` prints `[OCTOSPI] port 1 attached NOR size=16M file=...`. It returns
  `MM_FALSE` without a message for a used port or a bad size.
- The controllers always pair `begin` and `end` and never nest them, also when two
  instances share a device (see OCTOSPIM).
- `mm_octospi_dev_get` returns a pointer to static storage. After `shutdown` the
  ops stay callable: reads give 0xFF and everything else does nothing, so a
  controller that still holds an open transaction can close it.

Constructors shared by the three device sources, in
`src/m33mu/octospi_dev_priv.h`:

```c
mm_bool mm_octospi_nor_open(const struct mm_octospi_cfg *cfg, struct mm_octospi_dev *out);
mm_bool mm_octospi_psram_open(const struct mm_octospi_cfg *cfg, struct mm_octospi_dev *out);
mm_u64 mm_octospi_us_to_cycles(mm_u64 us);
```

The same header declares `struct mm_octospi_phases`, `mm_octospi_phases_match` and
`mm_octospi_warn_ignored`, the line and address check of both devices.

New `include/m33mu/nor_array.h`:

```c
/* NOR storage: erased = 0xFF, programming only clears bits, optional file. */
struct mm_nor_array {
    mm_u8 *data;
    mm_u32 size;
    mm_u32 dirty_lo;        /* dirty range [lo, hi), empty when lo >= hi */
    mm_u32 dirty_hi;
    mm_bool whole_image;    /* sync rewrites the whole file; open clears it */
    const char *tag;        /* prefix of error messages */
    char path[256];         /* "" = memory only */
};

mm_bool mm_nor_array_open(struct mm_nor_array *a, const char *path, mm_u32 size,
                          const char *tag);
void mm_nor_array_close(struct mm_nor_array *a);      /* sync, then free */
void mm_nor_array_sync(struct mm_nor_array *a);
mm_u8 mm_nor_array_read(const struct mm_nor_array *a, mm_u32 addr);  /* addr % size */
void mm_nor_array_program(struct mm_nor_array *a, mm_u32 addr, mm_u8 value);
void mm_nor_array_erase(struct mm_nor_array *a, mm_u32 addr, mm_u32 len);
mm_u8 mm_nor_array_log2(mm_u32 size);
```

`open` keeps `spiflash_load`'s behaviour: a missing or short file is padded with
0xFF and written in full. `sync` does nothing when the range is empty. Otherwise it
opens the file `r+b` and writes only the dirty range; with `whole_image` = 1, or if
that open fails, it writes the whole image with `wb`. `program` and `erase` mark
the range and do not sync.

### Reuse in spiflash.c

`struct mm_spiflash` replaces `data`, `size`, `path` and `dirty` with a
`struct mm_nor_array` opened with the tag `"spiflash"`, then sets `whole_image` = 1.
`--boot spiflash` loads images through `mm_spiflash_get_storage` without marking
them dirty, and they reach the file only because each sync writes everything.

`spiflash_sync`, `spiflash_load`, `spiflash_erase_range`, `spiflash_read_byte` and
`spiflash_capacity_byte` become calls to the functions above, with a `sync`
wherever the old code synced: after each erase, at CS high after a program that
changed data, and at shutdown. The command decoder, the RDID answer
(C2 20 log2), the public API, the printed lines, the file contents and the mmap
path do not change. One exception: with an empty path the old code printed an error
at each sync, and now the contents are silently kept in memory only.

## NOR device

`src/m33mu/octospi_nor.c`. A quad SPI NOR with the Winbond W25Q-JV command set.

- Sizes 1 MB to 32 MB, power of two, default 16 MB. The default answers as a
  W25Q128JV-IQ, ID EF 40 18 (W128 p22). 32 MB answers EF 40 19 (W25Q256JV-IQ,
  W256 p25), 2 MB EF 40 15 (W25Q16JV, from ST's example). Other sizes answer
  EF 40 log2(size) as a **generic** part: their IDs were not checked in a
  datasheet.
- Address length: 3 bytes. Only the 32 MB part has the 4-byte mode (B7/E9) and
  the 4-byte opcodes; it powers up in 3-byte mode (W256 p24).

"Lines" is instruction-address-data. "cur" is the current address length.

| Op | Function | Lines | Address bytes |
|---|---|---|---|
| 03, 0B | read | 1-1-1 | cur |
| 3B / BB | dual read | 1-1-2 / 1-2-2 | cur |
| 6B / EB | quad read | 1-1-4 / 1-4-4 | cur |
| 13, 0C, 3C, BC, 6C, EC | the six reads, 32 MB only | same | 4 |
| 02 / 32 / 38 | page program | 1-1-1 / 1-1-4 / 1-4-4 | cur |
| 12 / 34 / 3E | page program, 32 MB only | same | 4 |
| 20, 52, D8 | erase 4 KB, 32 KB, 64 KB | 1-1-0 | cur |
| 21, DC | erase 4 KB, 64 KB, 32 MB only | 1-1-0 | 4 |
| C7, 60 | chip erase | 1-0-0 | - |
| 06, 04, 50 | WREN, WRDI, volatile status write enable | 1-0-0 | - |
| 05, 35, 15 | read SR1, SR2, SR3, repeating | 1-x-1 | any, ignored |
| 01, 31, 11 | write SR1 (second byte: SR2), SR2, SR3 | 1-0-1 | - |
| 9F | JEDEC ID, repeating | 1-0-1 | - |
| 90 | EF, device ID | 1-1-1 | 3, ignored |
| AB | leave power-down; device ID as data | 1-x-x | any, ignored |
| 5A | SFDP | 1-1-1 | 3 |
| 66, 99 | reset enable, reset | 1-0-0 | - |
| B7, E9 | 4-byte mode on, off, 32 MB only | 1-0-0 | - |
| B9 | power-down | 1-0-0 | - |
| 77 | set burst with wrap: accepted, no effect | 1-x-x | any, ignored |

38 and 3E are Macronix opcodes that Zephyr may choose; Winbond parts lack them.
Device ID (90, AB) = log2(size) - 1, which gives 17 and 18 as in W128 p22 and
W256 p25. An erase, chip erase included, accepts any number of data lines. For any
other mismatch of lines or address bytes, for DTR data, for an instruction longer
than one byte and for an unknown opcode, warn once per device with the opcode and the
expected and received phases, and ignore the command. So a page program with
DMODE = 0 is a mismatch and leaves `WEL` set. The alternate bytes are ignored. AB
repeats the device ID on every data byte, and 90 alternates EF and the ID.

Status registers: SR1 = `BUSY` 0, `WEL` 1, bits 6:2 writable. SR2 = `QE` 1, always 1
(fixed on the -IQ parts, W128 p17), bit 6 writable. SR3 = 0x60 at start (`DRV` for
-IQ, W128 p18), mask 0x64; bit 0 reads 1 in 4-byte mode.

Rules (W128 p14, p17, p27, p66):
- Everything is decided at `begin`; program, erase and status write act at `end`.
- `BUSY` = 1: only 05, 35, 15, 66 and 99 are accepted. Others are ignored, reads give
  0xFF for the whole transaction, with one warning per device.
- Program, erase and status write need `WEL` = 1, else they are ignored. A status
  write also works after 50, then with no busy time. With both 06 and 50 pending it
  counts as the 06 kind.
- A program latches up to 256 bytes; the address wraps inside the page and later
  bytes replace earlier ones. At `end` the latched bytes are ANDed into the array
  and the array is synced. A program with no data byte does nothing and leaves
  `WEL` set.
- Erase aligns the address down to its size.
- `BP2-0` (SR1 bits 4:2) ≠ 0 protects the **whole** array: program and erase are
  ignored and `WEL` clears (simplification).
- At the end of the busy time `BUSY` and `WEL` clear together. The array and the
  file already have the new content when the busy time starts.
- 99 acts only directly after 66, also while `BUSY`. It ends the busy time and the
  4-byte mode and clears `BUSY` and `WEL` (W128 p60, W256 p78). The other status bits
  stay. The array keeps the
  finished result of an interrupted operation, where a real part may hold corrupt
  data, and the 30 µs of tRST are not modelled (simplifications).
- After B9 only AB is accepted; other commands are ignored without a warning.
- A transaction still open at shutdown is dropped, not committed, as at power-off.

Busy time, typical values of W128 p66:

| Operation | Time |
|---|---|
| Page program | 0.4 ms |
| Erase 4 KB / 32 KB / 64 KB | 45 / 120 / 150 ms |
| Chip erase | 2.5 s per MB (40 s at 16 MB, W128; 80 s at 32 MB, W256 p84) |
| Status write after 06 | 10 ms |

Cycles = time × CPU clock × `busy` / 100, computed when the operation starts and
at least 1 unless `busy` = 0. With `busy=0` the operation ends at `end`. A clock
change during the operation does not change it. A typical chip erase exceeds the
5 s HAL default timeout, as on hardware.

SFDP (256 bytes, 0xFF elsewhere). It is synthetic: derived from the W25Q256 and
W25Q512JV dumps in QEMU's `hw/block/m25p80_sfdp.c`, with the density of the part.
JESD216 itself was not available.
- Up to 16 MB, one 9-DWORD table that declares 3-byte addresses only:
  - 0x00: `53 46 44 50 00 01 00 FF  00 00 01 09 80 00 00 FF`
  - 0x80: `E5 20 F1 FF  dd dd dd dd  44 EB 08 6B  08 3B 42 BB  FE FF FF FF
    FF FF 00 00  FF FF 21 EB  0C 20 0F 52  10 D8 00 00`
- 32 MB, the W25Q512JV layout (16 DWORDs plus the 4-byte instruction table):
  - 0x00: `53 46 44 50 06 01 01 FF  00 06 01 10 80 00 00 FF
    84 00 01 02 D0 00 00 FF  03 00 01 02 F0 00 00 FF`
  - 0x80: `E5 20 FB FF  dd dd dd dd  44 EB 08 6B  08 3B 42 BB  FE FF FF FF
    FF FF 00 00  FF FF 40 EB  0C 20 0F 52  10 D8 00 00  36 02 A6 00
    82 EA 14 E2  E9 63 76 33  7A 75 7A 75  F7 A2 D5 5C  19 F7 4D FF
    E9 70 F9 A5`
  - 0xD0: `FF 0A F0 FF  21 FF DC FF`
- `dd dd dd dd` = size × 8 - 1, little-endian (16 MB: `FF FF FF 07`).

A 9-DWORD table that declares "3 or 4 bytes" would make Zephyr send 4-byte
addresses without B7, hence the two forms.

## PSRAM device

`src/m33mu/octospi_psram.c`. Volatile, zero-filled at start (choice), never busy,
no write enable. Contents survive a warm reset. Addresses wrap at the size.

**Quad** (`type=quad`, the default), APS6404L command set (A6404 p9). Sizes 1 MB
to 16 MB, default 8 MB. Address 3 bytes.

| Op | Function | Lines, SPI mode | Lines, QPI mode |
|---|---|---|---|
| 03 | read | 1-1-1 | - |
| 0B | fast read | 1-1-1 | 4-4-4 |
| EB | quad read | 1-4-4 | 4-4-4 |
| 02 | write | 1-1-1 | 4-4-4 |
| 38 | quad write | 1-4-4 | 4-4-4 |
| 35 / F5 | enter / leave QPI | 1-0-0 / - | - / 4-0-0 |
| 66, 99 | reset enable, reset (back to SPI mode) | 1-0-0 | 4-0-0 |
| C0 | wrap toggle: accepted, no effect | 1-0-0 | 4-0-0 |
| 9F | ID, address ignored | 1-1-1 | - |

The ID is 0D 5D, then a 6-byte EID (A6404 p15): 40 00 00 00 00 00 for 8 MB, which
carries the density bits 010 and a zero die ID; all 0 for other sizes, which are
generic parts. Further ID bytes read 0.

**Octal** (`type=octal`), the APS6408/APS128/APS256 command set (A6408 p10).
Sizes 4, 8, 16, 32 or 64 MB, default 32 MB. The low byte of the instruction is
decoded, so 8080h works. The instruction, the data and a 4-byte address must use 8
lines. FF needs only the 8 instruction lines: any address phase, no data.

| Op | Function |
|---|---|
| 00, 20 | read |
| 80, A0 | write |
| 40 | mode register read: pairs 0→0,1; 1→1,2; 2→2,3; 3→3,4; 4→4,8; 8→8,0 |
| C0 | mode register write: only the first byte counts; MR0, MR4, MR8 are writable |
| FF | reset: mode registers to their defaults |

Mode registers at reset: MR0 0x09, MR1 0x0D (AP Memory), MR3 0, MR4 0x40,
MR8 0x05 (A6408). MR2 by size: 4 MB 0x91, 8 MB 0x93, 16 MB 0x95, 32 MB 0xDF,
64 MB 0x96. They combine the density codes with "good die" and take reserved bits
as 0 (UNVERIFIED on real parts); 0xDF follows A256 Tables 10-12. Bursts are
always linear: hybrid wrap and page wrap are not modelled. The number of dummy
cycles and the DQS setting are not checked. Mode register addresses outside the
table read 0.

A line or address mismatch warns once and is ignored, as in the NOR. The quad part
also rejects DTR data; the octal part accepts STR and DTR.

## Interface: controller and SoC

New `cpu/stm32_octospi.h`:

```c
#define STM32_OCTOSPI_FIFO     32u
#define STM32_OCTOSPI_REGS     (0x204u / 4u)
#define STM32_OCTOSPI_WINDOW   0x10000000u
#define STM32_OCTOSPI_NO_EVENT ((mm_u64)-1)

struct stm32_octospi_soc {
    mm_u32 index;           /* 0 = OCTOSPI1; passed to every callback */
    const char *name;       /* snapshot region and message prefix */
    mm_u32 base;            /* non-secure; the secure alias is + 0x10000000 */
    mm_u32 window;
    int irq;
    mm_u32 dma_line;
    mm_u32 cr_mask;
    mm_u32 cr_lock;         /* CR bits that BUSY locks */
    mm_u32 dcr1_mask;
    mm_u32 dcr3_mask;
    mm_bool (*clock_enabled)(mm_u32 index);
    mm_bool (*access_allowed)(mm_u32 index);            /* register security gate */
    /* Device on chip select ncs (0 = NCS1); 0: nothing answers. No side effects. */
    const struct mm_octospi_dev *(*device)(mm_u32 index, mm_u32 ncs);
    void (*acquire)(mm_u32 index, mm_u32 ncs);          /* before each begin; may be 0 */
    /* MM_FALSE: read 0, ignore the write; may be 0. */
    mm_bool (*window_allowed)(mm_u32 index, mm_u32 offset, mm_u32 size_bytes);
    enum stm32_dma_req_result (*dma_request)(mm_u32 line);  /* 0: no requests */
};

enum stm32_octospi_open {
    STM32_OCTOSPI_CLOSED = 0,
    STM32_OCTOSPI_INDIRECT,
    STM32_OCTOSPI_MM_READ,
    STM32_OCTOSPI_MM_WRITE
};

struct stm32_octospi_state {
    const struct stm32_octospi_soc *soc;
    struct mm_nvic *nvic;
    const struct mm_octospi_dev *dev;   /* device of the open transaction */
    mm_u32 regs[STM32_OCTOSPI_REGS];
    mm_u32 flags;           /* TEF, TCF, SMF, TOF and the polling FTF, at SR positions */
    mm_u8 fifo[STM32_OCTOSPI_FIFO];
    mm_u32 fifo_count;
    enum stm32_octospi_open open;
    mm_bool released;       /* indirect: send begin again before the next byte */
    mm_bool endless;
    mm_u64 remaining;
    mm_u32 cur_addr;
    mm_bool polling;
    mm_bool poll_saw_busy;
    mm_u32 poll_data;
    mm_u64 next_poll;
    mm_bool mm_busy;
    mm_bool frck_busy;
    mm_u64 to_deadline;
    mm_u64 now;
    mm_u32 dr_count;
    mm_bool dma_busy;
    mm_bool dma_rerun;
    mm_bool dma_more;
    mm_bool irq_held;
    mm_u32 warned;
};

/* Registers both register aliases, and the window when map_window is set. */
void stm32_octospi_init(struct stm32_octospi_state *s, const struct stm32_octospi_soc *soc,
                        struct mmio_bus *bus, struct mm_nvic *nvic, mm_bool map_window);
void stm32_octospi_reset(struct stm32_octospi_state *s);
void stm32_octospi_tick(struct stm32_octospi_state *s, mm_u64 cycles);
mm_u64 stm32_octospi_cycles_until_event(const struct stm32_octospi_state *s);
void stm32_octospi_dma_ready(struct stm32_octospi_state *s);
/* Ends the open transaction on the device; the transfer goes on later. */
void stm32_octospi_release(struct stm32_octospi_state *s);
```

- `init` calls `reset` first when `s->soc` is set, so that an open transaction
  reaches `end`, then clears the state. `reset` works on a zeroed state.
- The controller uses no device when `device()` returns 0, `CR.DMM` = 1, or MTYP is
  100 or 101 (HyperBus). Commands still complete, reads give 0xFF, writes are
  lost. The last two warn once.
- Before each `begin` it calls `acquire`, then `device`. Peek calls only `device`.
- Each warning appears once per run: `reset` keeps `warned`, `init` clears it.
- Register accesses with the clock off, or refused by `access_allowed`, read 0 and
  ignore writes without a fault, as for the ADC (`cpu/stm32h5_adc.c`).
- `M33MU_OCTOSPI_TRACE=1` prints each transaction (instance, opcode, address,
  lines, byte count).

## H5 glue

New `cpu/stm32h5_octospi.c` and `cpu/stm32h5_octospi.h`:

```c
extern const struct mm_target_octospi_ops stm32h5_octospi_1port;   /* H533, H563 */
extern const struct mm_target_octospi_ops stm32h5_octospi_2port;   /* H5F4 */
/* Bits 20..22 of a value written to RCC_AHB4RSTR. */
void stm32h5_octospi_rcc_reset(mm_u32 ahb4rstr);
```

New in `include/m33mu/target.h`, with a forward declaration of
`struct mm_prot_ctx` and a trailing field
`const struct mm_target_octospi_ops *octospi;` in `struct mm_target_cfg`:

```c
#define MM_OCTOSPI_WINDOW_SIZE 0x10000000u

/* Optional OCTOSPI model, driven with the timers (m33mu/timer.h). */
struct mm_target_octospi_ops {
    mm_u32 ports;
    mm_u32 window[2];
    void (*init)(struct mmio_bus *bus, struct mm_nvic *nvic);
    void (*reset)(void);
    void (*tick)(mm_u64 cycles);
    mm_u64 (*cycles_until_event)(void);
    /* Adds the window entries; MM_FALSE when the table is full. */
    mm_bool (*register_prot)(struct mm_prot_ctx *prot);
};
```

Every entry of `src/cpu_db.c` lists all fields, and `-Wextra -Werror` rejects a
short initialiser, so each non-H5 entry gets a trailing `0`; the H5 entries use
a new `<SOC>_OCTOSPI` macro from their `cpu_config.h`.

- `init` runs after MMIO registration (`mm_timer_init`), which cleared the DMA
  router: it calls `mm_octospi_dev_set_clock(stm32h5_cpu_hz)`, initialises the
  part's instances with `map_window` = (`mm_octospi_dev_count()` > 0), binds each
  request line with `stm32h5_dma_bind`, and registers OCTOSPIM and DLYB.
- `tick` runs `mm_octospi_dev_tick_all`, then each instance.
- **Clock gate**: `AHB4ENR` (0x094) bit 20 or 21, in either RCC bank, as
  `adc_clock_enabled` does. OCTOSPIM uses bit 22. DLYB is not gated: no RM bit was
  found for it.
- **Security gate**: a Non-secure access (`mmio_active_sec()`) with the
  `TZSC_SECCFGR3` bit set reads 0 and is ignored. DLYB has no such bit.
- **RCC reset**: `rcc_write` in `cpu/stm32h5_mmio.c` calls
  `stm32h5_octospi_rcc_reset` with the new register value after a write that
  touches offset 0x06C. Bits 20 and 21 reset their instance, bit 22 OCTOSPIM. The
  block is reset at the write and is usable while the bit stays 1
  (simplification). Bits of instances the part lacks are ignored.
- **OCTOSPIM** (C p1168): one register, `CR` at 0, mask 0x00FF0073. Routing:
  `MUXEN` = 0 and `MODE` = 0: instance n uses port n; `MODE` = 1: swapped.
  `MUXEN` = 1: both use port 1 (`MODE` = 0) or port 2 (`MODE` = 1) (C p1161-1163).
  The route is read at each `begin`. Reset is direct, so both ports work without
  touching it (C p1162).
  - With `CSSEL_OVR_EN` = 1, `CSSEL_OVR_O1`/`O2` replace the `ncs` that the instance
    asks for, also with EXTENDMEM (choice). Devices sit on NCS1, so NCS2 gives no
    device; `acquire` warns once per instance, whatever selected NCS2.
  - With `MUXEN` = 1, `acquire` first releases the other instance. A write or reset
    of `CR` releases both. So a device never sees nested transactions.
- **DLYB** (C p1252-1257): `CR` mask 0x3; `CFGR` bits 14:8 and 3:0, writable only
  with `SEN` = 1. With `SEN` = 1, `CFGR` also reads `LNGF` = 1 and `LNG` = 0x3FF, a
  model constant that makes HAL's calibration end at its first step. A plain
  store would make HAL_XSPI_DLYB_GetClockPeriod time out.
- **MPCWM** (`window_allowed`), checked before the controller sees the access. The
  security is that of the bus transaction, from `mm_memmap_bus_sec`: the DMA side's
  `SSEC`/`DSEC`, or the SAU attribution of the address for the CPU, so Secure code
  is blocked too when it goes through a Non-secure SAU region. A range is open when
  an enabled subregion (`SREN` = 1, `SEC` = 0 in the CFGR at +0x0 or +0x8,
  `START`/`LENGTH` in 128 KB units at +0x4 or +0xC) of the secure TZSC block covers
  its first and last byte.
  - Non-secure and closed: reads 0, ignores the write, no device transaction.
    Applies only if some MPCBB block is Non-secure (`stm32h5_mpcbb_any_nonsecure`
    in `cpu/stm32h5_mmio.c`), which shows that TZEN = 1 firmware set up a Non-secure
    world. MPCBB resets to all secure, so `--no-tz` images are not affected.
  - Secure and open: illegal on hardware too (A p197, C p202), but works with a
    warning.
  - Each warning appears once per instance until a target reset; `AHB4RSTR` does
    not re-arm it or the NCS2 warning.
- The TUI clock list gets an AHB4 bus with `OCTOSPI1` and `OCTOSPI2`.

## Integration

**Time.** All execution paths reach `mm_timer_tick` through
`mm_execution_advance_cycles` (`src/execution_clock.c`): translation blocks,
single instructions, WFI fast-forward, idle, lockup and web. `src/timer.c` calls
the `octospi` ops in `mm_timer_init`, `mm_timer_reset` and `mm_timer_tick`, last in
each. `mm_timer_adc_cycles_until_event` returns the minimum of the ADC and OCTOSPI
bounds, so `mm_execution_state_cycles_until_wake` needs no change; its name stays
and its comment says so. In the translation-block path an event can come up to 64
cycles early relative to the instruction stream, as for the ADC.

**Memory map.** `mm_execution_state_init_target_devices` runs after
`mm_spiflash_register_mmap_regions`, in `src/main.c` and `src/web_bridge.c`. The
window is reached through the MMIO path of `mm_memmap_read/write` and by the DMA
through `mm_memmap_dma_read/write`.

**Protection.** `mm_prot` has no entry for 0x60000000-0x9FFFFFFF, so when a device
is attached `src/main.c` calls `octospi->register_prot`, next to
`mm_spiflash_register_prot_regions`. It adds one Secure and one Non-secure
read/write entry per window, and the host test checks the same function.
H5F4 then uses 29 of the 32 entries, so one `--spiflash` with `mmap=` fits and two do not; a failed
`register_prot` prints an error and ends the run with exit code 1. The
SAU decides as usual: with it disabled the window is Secure, and Non-secure code
needs an SAU region.

**Reset.** `mm_execution_state_reset_soc` → `mm_timer_reset` → `ops->reset` closes
open transactions, so devices need no reset call. Devices are registered once,
before the reset loop, and keep their state.

**Shutdown.** `mm_octospi_dev_shutdown_all()` next to `mm_spiflash_shutdown_all()`
writes the NOR file and prints `[OCTOSPI] port 2 disconnected`. The file is also
updated at each program and erase.

**Snapshots.** Regions `OCTOSPI1` and `OCTOSPI2` (first alias only, version 1) save
`stm32_octospi_state` from `regs` to `irq_held`, without the pointers and
`warned`. `load` rejects `fifo_count` > 32, `open` out of range or `dma_busy` = 1,
and then changes nothing. Otherwise it calls `end` on the transaction open at that
moment, copies the state, sets a memory-mapped `open` to closed and marks an
indirect one `released`: exact for a memory read, not for a page program in
progress. Device contents and state are not in the snapshot, as for `--spiflash`.
OCTOSPIM and DLYB are not saved.

**Peek.** Registers and window implement `peek` and honour `mmio_peek_mode()`. A
register peek reads 0 with the clock off but ignores the security gate, as for the
ADC. `DR` returns the FIFO head without popping, the window returns `ops->peek` under the
same access rules, and nothing changes state. The real binary never enables peek
(`mmio_bus_enable_step_hooks` is called only by tests), so there a GDB read of
`DR` pops the FIFO, and a GDB read of the window is a real read that ends an open
memory-mapped write.

**Record and undo.** No `begin_step`/`end_step`. With `--record`, a store first
reads the old value (`memmap_read_old_bytes`), so a window store is preceded by a
window read. PSRAM works and reverse stepping restores it, except for DMA and
timed effects; a NOR page program by memory-mapped stores breaks into single
bytes and loses all but the first. Controller state is not restored. Worse,
`mm_trace_undo_step` writes the old bytes back through the normal path, one byte
at a time, registers included. Stepping back over a store to `IR`, `AR` or `DR` is
therefore a real write that can start a command and program or erase the NOR and
its file. The old-value read before a `DR` store also pops the FIFO or clears the
polling `FTF`. `docs/cli-usage.md` advises a scratch `file=` with `--record`.

**Web/WASM.** `mm_web_attach_device` accepts `octospi:<spec>` and
`mm_web_detach_devices` calls the shutdown. The port is not checked there against
the CPU. The new files need only stdio and are picked up by the source glob.

**TUI.** The peripheral list gets one line per device:
`OCTOSPI port 2 NOR size=16M file=...` (`file=none` without a file) or
`OCTOSPI port 1 PSRAM size=8M type=quad`.

## Command line

```
--octospi:<port>:nor[:size=<n>][:file=<path>][:busy=<percent>]
--octospi:<port>:psram[:size=<n>][:type=quad|octal]
```

| Key | Rule | Default |
|---|---|---|
| `<port>` | `1` or `2` | required |
| `size` | decimal or 0x number, optional suffix `K` or `M` (either case); a power of two in the range of the device | NOR 16M, quad 8M, octal 32M |
| `file` | non-empty path without `:`; at most 255 characters | contents are lost at exit |
| `busy` | 0 to 1000 | 100 |
| `type` | `quad` or `octal` | `quad` |

Keys may come in any order, each at most once. `file` and `busy` are NOR only,
`type` is PSRAM only; elsewhere, and after a trailing `:`, the reason is `unknown key`.
`busy` is decimal, and leading zeros do not mean octal. The size range is checked
before the power of two. Errors go to stderr with exit code 1:

| Case | Message |
|---|---|
| any parse error | `invalid octospi spec: <arg> (<reason>)` |
| same port twice | `--octospi: port <n> is used twice` |
| port the CPU lacks | `--octospi: CPU <name> has no OCTOSPI port <n>` |
| `--spiflash` `mmap` range touching any window of the CPU | `--spiflash mmap at 0x... overlaps the OCTOSPI window at 0x...` |
| device cannot be opened | `failed to register octospi device on port <n>` |
| protection table full | `--octospi: no room for the window protection entries, use fewer --spiflash mmap ranges` |

Reasons: `port must be 1 or 2`, `device must be nor or psram`, `unknown key`,
`key given twice`, `bad size`, `size out of range for this device`,
`size must be a power of two`, `bad busy value`, `bad type`, `bad path`.

The parse goes next to `--spiflash:` in `src/main.c`. The port and overlap checks
run after the target is known, before the devices are registered. Without
`--octospi` the registers exist, commands read 0xFF, and the window faults.

Example for H5F4, PSRAM on port 1 (0x90000000), NOR on port 2 (0x70000000):

```sh
build/m33mu --cpu stm32h5f4 --octospi:1:psram:size=8M \
    --octospi:2:nor:size=16M:file=journal.bin firmware.elf
```

## Tests

### Host (`tests/`)

`octospi_dev_test.c`, devices through `mm_octospi_dev_ops`:
- Spec parser: defaults, suffixes, key order, every reason above.
- NOR: ID per size; SFDP signature, density and both layouts; reads in each line
  mode; WREN needed; program ANDs, wraps in the page, last bytes win; each erase
  size and alignment; `BUSY`/`WEL` during and after, with the exact cycle count at
  a set clock; `busy=0` and `busy=200`; commands ignored while busy; block
  protection; 66/99 when idle and during an erase; B9/AB; 4-byte mode and
  every 4-byte opcode at 32 MB, rejected at 16 MB;
  wrong lines and wrong address length ignored; status read with an address phase.
- File: created and padded, updated after `end`, only the dirty range written,
  reopened with its contents.
- PSRAM quad: ID, each read/write opcode, QPI entry and exit, address wrap.
  Octal: read/write, mode register pairs, second write byte ignored, reset with a
  24-bit STR address and no data (the form of ST's BSP).

`spiflash_nor_array_test.c`: the `--spiflash` front end after the refactoring:
RDID C2 20 log2, program, erase, WRSR lock, and file contents equal to the array
after each operation and after shutdown, with an existing, a short, a missing and
an oversized file. Bytes written through `mm_spiflash_get_storage` reach the file
with the next program.

`stm32_octospi_test.c`, controller with a fake device that logs transactions and a
fake `dma_request`:
- Masks per part, `CR` per-bit locking, all registers locked while busy.
- Every row of the trigger table; same-value rewrite; `EN` = 0; empty `CCR`; `DLR`
  written after `IR`/`AR`.
- Odd address and odd length in octal DTR: read, write with `DQSE` 0 and 1; the
  forced bits of `AR` and `DLR` with DMM = 1.
- `ncs` from `CSSEL` and from EXTENDMEM, with the split at 2^DEVSIZE.
- `release` during a memory-mapped and an indirect transfer: the rest follows.
- Indirect read of 1, 32, 33 and 100 bytes with byte, half-word and word pops:
  `FLEVEL`, `FTF` at threshold and tail, `TCF` before the FIFO is empty, `BUSY`.
  Indirect write, extra bytes dropped. Undefined length. `TEF` cases.
- Polling: AND/OR, 1 to 4 bytes, `APMS` 0/1, period, `FTF`, `DR`, stale `FTF`
  dropped, `cycles_until_event` in each case, repeated matches with `APMS` = 0 and
  `SMIE` = 1 included.
- Memory-mapped: `BUSY` rule, sequential merge, each closing event, timeout and its
  slack, CSBOUND split, each refusal, `DR` reads 0.
- Abort in each mode, `EN` = 0, `ABORT` when idle. `FRCK` in the HAL order: `FRCK` = 1,
  `ABORT`, `FCR`, `FMODE` = 0, `FRCK` = 0, then a command.
- IRQ: level, enable after flag, re-entry with two flags, clear.
- DMA: level at `DMAEN` 0 → 1, tail below the threshold, `NONE` and ready, re-run,
  no-progress guard, 1024-beat limit continued by the tick.
- Peek without side effects; snapshot round trips and rejects; `load` while a
  memory-mapped or an indirect write is open. The fake device asserts that `begin`
  and `end` are paired throughout.

`stm32h5_octospi_test.c`, on the three parts with `mm_cpu_lookup`, the real GPDMA
and real devices (pattern: `stm32h5_adc_dma_test.c`):
- Bases, aliases, windows, IRQ numbers; OCTOSPI2 and OCTOSPIM absent on H563/H533.
- NOR: HAL-ordered write enable, erase, auto-poll until ready with the time
  checked, program, memory-mapped read.
- PSRAM: memory-mapped writes and reads of each size and alignment.
- DMA: HAL-ordered transmit and receive with `TCF` on both sides; memory-to-memory
  into the window; a refused window access gives `DTEF`.
- H5F4: both ports at once; requests 57 and 143. OCTOSPIM in the order of
  HAL_XSPIM_Config: OCTOSPI1 alone on port 2, OCTOSPI2 alone on port 1, and a swap
  with an access between its two steps; both instances on one device; chip-select
  override.
- Clock gate, `SECCFGR3` gate, `AHB4RSTR`, DLYB calibration sequence.
- MPCWM, on each port and subregion: Non-secure reads and writes blocked when
  closed, `SEC` = 1 or just outside the range; not inside the range or without a
  Non-secure MPCBB block. Opening the range of the other port does not help. The SAU
  attribution and the DMA side decide, and a word across the edge is blocked.
- Target reset keeps NOR busy time and PSRAM contents and the DMA bindings.
- `mm_timer_adc_cycles_until_event` covers a poll.
- Protection: `register_prot` on a fresh context, then `mm_prot_interceptor`: with
  the SAU off a Non-secure access is refused; with an SAU region, Non-secure and
  Secure reads and writes pass on each window, and a fetch is refused. This is the
  only test of the Non-secure entry, as the firmware runs Secure.
- No window without a device.

Existing tests must pass unchanged, `stm32_spi_test.c` in particular.

### Firmware

`tests/firmware/test-stm32h5f4-octospi/main.c`, register level, built with
`_signal_common/common.mk`; `test-stm32h563-octospi` and `test-stm32h533-octospi`
reuse it through `MAIN_SRC`, with `SIGNAL_TARGET` set and
`CFLAGS += -DOCTOSPI_ONE_PORT` after the include line. Runs Secure. GPDMA1 channel
0 is secure and privileged as in `dma_test.h`, serves both directions in turn,
and uses the non-secure `DR` address (`SSEC`/`DSEC` = 0 on that side).

NOR part, on its instance:
1. Reset with 66/99, read the ID (EF 40 18), check SFDP `SFDP`.
2. WREN, auto-poll `WEL`; erase 4 KB at 0x10000; auto-poll `BUSY` = 0 with `SMIE`
   and WFI, and check that the first status read showed `BUSY`. Read 192 erased bytes
   with 6Bh and expect FFh.
3. Append four 48-byte records, each starting with `M33MU-OCTOSPI-NOR`, by quad
   page program (32h): two by CPU, two by DMA, each followed by an auto-poll.
4. Read them back memory-mapped with EBh, then abort and check `BUSY` = 0 and `TCF`.
5. Read them back by indirect DMA read with a `TCF` interrupt.

PSRAM part:
1. Reset with 66/99, read the ID (0D 5D).
2. Memory-mapped (EBh/38h, `WCCR.DQSE` = 1): write and verify a pattern with byte,
   half-word and word accesses in 64 KB spread over the 8 MB.
3. Fill 4 KB by indirect DMA write (38h) and verify it memory-mapped.
4. Fill 4 KB of the window with a memory-to-memory DMA and verify it.
5. From Non-secure code in SRAM1 with an SAU region over the window: loads read 0 and
   stores are ignored until MPCWM1 opens the range, then both work.

SysTick (10 ms) bounds each WFI at about 3 s. It also wakes the CPU, so only the host
tests show that `cycles_until_event` ends a WFI. EBh on the NOR sends the mode byte
FFh as alternate bytes, which keeps a real W25Q out of continuous read. Pin setup is
board specific and left out.

On H5F4 the PSRAM is on OCTOSPI1 and the NOR on OCTOSPI2, both required, and a last
step copies the records from the NOR window to the PSRAM window with both
memory-mapped, then compares them. With one port, the firmware reads the NOR ID; if
it is EF 40 18 it runs the NOR part, else it requires the PSRAM ID and runs the
PSRAM part. CI runs it once with each device.

Pass: `BKPT #0x7f`. Fail: `BKPT #0x01` to `#0x7e`, the number of the failed step
(any code other than the expected one gives exit code 1).

`_signal_common/ivt.c` gets `OCTOSPI1_Handler` (IRQ 78) and `OCTOSPI2_Handler`
(IRQ 150), and the table grows from 16 + 150 to 16 + 151 entries.

```sh
rm -f /tmp/m33mu-octospi-nor.bin
build/m33mu --cpu stm32h5f4 --dualbank --octospi:1:psram:size=8M \
    --octospi:2:nor:size=16M:file=/tmp/m33mu-octospi-nor.bin \
    --expect-bkpt 0x7f --timeout 60 --quit-on-faults \
    tests/firmware/test-stm32h5f4-octospi/app.bin
grep -q M33MU-OCTOSPI-NOR /tmp/m33mu-octospi-nor.bin
for t in stm32h563 stm32h533; do
  rm -f /tmp/m33mu-octospi-nor.bin
  build/m33mu --cpu $t --octospi:1:nor:size=16M:file=/tmp/m33mu-octospi-nor.bin \
      --expect-bkpt 0x7f --timeout 60 --quit-on-faults \
      tests/firmware/test-$t-octospi/app.bin
  grep -q M33MU-OCTOSPI-NOR /tmp/m33mu-octospi-nor.bin
  build/m33mu --cpu $t --octospi:1:psram:size=8M \
      --expect-bkpt 0x7f --timeout 60 --quit-on-faults \
      tests/firmware/test-$t-octospi/app.bin
done
```

## Known limitations

- **No XIP.** `mm_memmap_fetch_read16` never reads MMIO, so a fetch from a window
  faults. The ICACHE remap of external memory is not modelled either.
- **MPCWM**: the 0 of a blocked read is UNVERIFIED, no illegal-access event is
  raised, and Secure access to an open range only warns. Firmware that opens no
  SRAM block to Non-secure is not checked. Privilege is not checked.
- No caches: missing DCACHE maintenance between CPU and DMA use of the PSRAM does
  not show.
- Transfers take no time, so throughput, DMA pacing and FIFO stalls cannot be
  measured. `BUSY` is hard to observe except while the FIFO holds data, polling
  runs or memory-mapped mode is active.
- The kernel clock is HCLK whatever `CCIPR4`/`CCIPR5` select. This only scales the
  polling interval and the timeout.
- `MTYP` only matters for HyperBus. The D1/D0 byte order of 001 and 011 in octal DTR
  and the row/column address of 011 are not modelled (C p1123, p1137): data
  written and read with one setting is right, but device-made data, such as the
  octal mode registers, is not swapped as on hardware.
- `MSEL` is stored only: a quad device answers whichever IO lines it selects.
- Not modelled: HyperBus, dual-memory mode, a device on NCS2, OCTOSPIM arbitration
  time, wrapped bursts, REFRESH, MAXTRAN, dummy-cycle checks, pin
  configuration, `AHB4LPENR`, GTZC illegal-access events, privilege checks.
- NOR: no suspend/resume, security registers, individual block locks, extended
  address register, continuous-read mode, QPI, octal or DTR. Suspend is announced
  by the 32 MB SFDP table but ignored. Status registers return to their defaults
  when m33mu starts. Killing m33mu or sending 66/99 during an erase leaves the
  sector erased, not half-erased.
- OTFDEC does not decrypt the new windows. Separately, m33mu maps the H5 OTFDEC at
  0x420C5000 while the RMs give 0x46005000 (A p134, C p142); not changed here.
- `SAU_CTRL.ALLNS` with the SAU disabled still gives Secure in m33mu
  (`src/m33mu/sau.c`), so Non-secure access to a window needs an SAU region.

## Choices to confirm

| Choice | Default taken | Alternative |
|---|---|---|
| Read of a window range that MPCWM closes to Non-secure | reads 0, warns once | fault, if a board shows one |
| Memory-mapped write with `WCCR.DQSE` = 0 in quad mode | warn once | fault, as ES0565 describes for H563 |
| NOR busy time | typical datasheet values, `busy=` scales them | shorter default for faster runs |
| Generic NOR identity | Winbond command set and ID EF 40 xx | another family |
| Octal PSRAM | included, linear bursts only | drop it until a part is chosen |
| XIP from the PSRAM | not modelled | add a fetch path |
