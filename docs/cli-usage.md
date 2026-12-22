# Command-Line Usage

## Basic Form

```sh
build/m33mu [options] <image.bin[:offset]|image.elf|image.hex|image.uf2> [more images...]
```

`m33mu` can run as a straightforward CLI process, as an interactive TUI with `--tui`, or as a debug target with `--gdb`.

## Core Modes

- Pure CLI:

```sh
build/m33mu tests/firmware/test-stm32h563/app.bin
```

- Interactive TUI:

```sh
build/m33mu --tui tests/firmware/test-stm32h563/app.bin
```

- GDB remote debugging:

```sh
build/m33mu --gdb --gdb-symbols firmware.elf firmware.bin
```

## Frequently Used Options

- `--cpu <cpu>`: select the MCU/SoC profile
- `--tui`: start the interactive ncurses UI. Press F9 to switch between the emulator and built-in debugger views.
- `--gdb`: expose a GDB remote server on port `1234`. Besides `monitor info`, `reset`, `quit`, `capstone` and `fault-clock`, it takes monitor commands for test harnesses (virtual time, power cycling, flash operations, UART capture): see [GDB monitor commands](gdb-monitor.md)
- `--port <n>`: override the GDB port
- `--gdb-symbols <elf>`: load debug symbols from one or more ELFs

- `--uart-stdout`: send UART output to stdout instead of PTYs. Guest bytes are never dropped: a host that drains stdout slowly stalls the emulator instead of losing output, and what the guest sees at the UART registers does not depend on the host side. The emulator's own messages keep their place relative to guest bytes on a blocking stdout, which is what a shell pipe, file or terminal provides. A PTY, by contrast, is best effort: with no reader or a slow one the oldest queued bytes are dropped, so use `--uart-stdout` when a complete transcript matters.
- `--dump`: print instruction/decode tracing
- `--record`: keep an in-memory execution trace for reverse/debug workflows
- `--call-trace`: log calls, returns, interrupts, and TrustZone SG transitions
- `--quit-on-faults`: terminate when the first fault is raised
- `--timeout <seconds>`: force a host-side timeout. On expiry the CPU state (PC, LR, SP, xPSR, mode, secure state and r0-r12) is written to stderr before exit, so a hang in an unattended run says where it hung.
- `--no-realtime`: run virtual time as fast as the host allows instead of pacing it against the wall clock. Instructions run back to back and a core in WFI/WFE jumps straight to its next SysTick deadline (or steps 200 us of virtual time when none is armed), so firmware delays and idle periods cost almost no wall time. The guest cannot tell the difference: SysTick, timers, watchdogs and the DWT cycle counter all count virtual cycles. Whatever sits in wall time outside the emulator can: PTY/terminal input arrives at an arbitrary virtual time, TAP/VDE/USB peers see the guest's timeouts expire early, and a guest idling with no SysTick while waiting for host input spins a host core. `--timeout` stays wall-clock. See [CI and automated testing](ci-testing.md#--no-realtime).
- `--rng-seed <n>`: fix the stream every modeled RNG peripheral draws from, making a run reproducible. Without it a seed is drawn from the host and announced on stderr, so any run can be replayed.
- `--expect-bkpt <imm>`: turn a firmware BKPT into a pass/fail test signal
- `--capstone`: cross-check decode/execute behavior against Capstone
- `--fault-clock <NNN>`: skip the instruction fetched at virtual cycle `NNN`, for fault-injection testing. May be repeated up to 16 times; values must not be contiguous.

In the TUI debugger, Tab cycles through the command, code, text, and data panes; the selected pane title is black on white. Up/Down scroll the focused pane by one row; Left/Right and Page Up/Page Down scroll by eight rows. Typing in the text/data panes edits their start address fields; Enter pins the address. Text follows PC and data centers on SP by default; `text auto` and `data auto` restore following. Continue (`c` or F2) clears manual scrolling and makes all three panes follow PC and SP again. An empty Return in the command pane repeats its last command. The command line accepts `help`, `c`, `s`, `si` (step one instruction), `n`/`next` (step over a call), `b symbol_name`, `b *0xADDRESS`, `watch ADDRESS [1|2|4]`, `delete SLOT`, `info registers`, `x ADDRESS`, `disassemble ADDRESS`, `bt`, `up`, `down`, and `mon`. `bt` shows the current frame, the LR return address, and candidate return addresses found on the stack; stack candidates are approximate. `up` and `down` select a frame for the code pane. `mon` supports `info`, `reset`, `quit`, `capstone on/off`, and `fault-clock [N|clear]`. ELF symbols are loaded automatically from ELF images and used for breakpoints, backtraces, and text disassembly labels; `--gdb-symbols` also supplies symbols. The text pane shows assembly mnemonics with symbol annotations even when Capstone cross-checking is off. While stopped, its PC instruction row is black on white. The data pane shows hexadecimal bytes and aligned ASCII characters in separate colors; the four bytes starting at SP are black on white while stopped. The left pane shows syntax-colored C source when DWARF points to a readable source file, with the current line in black on white. Breakpoints and write watchpoints share six slots. CLI `--gdb` continues to serve external GDB clients.

## Recording And Debug-Oriented Options

The trace/record options are useful when debugging difficult firmware behavior:

- `--record`
- `--record-start <pc>`
- `--record-start-dump`
- `--record-start-dump-ram`
- `--record-end-dump-ram`
- `--record-window <n>`
- `--record-dump <n>`
- `--record-trace <path>`
- `--record-quiet`

These let you capture a bounded execution window, dump machine state around a specific PC, and export traces for offline inspection.

## Coverage Options

For firmware built with `clang -fprofile-instr-generate -fcoverage-mapping`
(and `-fcoverage-mcdc` for MC/DC bitmaps):

- `--covdump <prefix>`: on exit, write the LLVM instrumentation regions read
  from the emulated memory map to `<prefix>.cnts.bin` and `<prefix>.bits.bin`
  (the verbatim `__llvm_prf_cnts`/`__llvm_prf_bits` contents), plus
  `<prefix>.json`, a manifest with the ELF used, each region's address and
  size, the security state read, the exit reason, and the cycle count.
  No `.profraw` is produced here — that versioned LLVM container is meant to
  be assembled host-side, next to the `llvm-profdata` that consumes it.
  Region bounds come from the firmware's `__start___llvm_prf_*` /
  `__stop___llvm_prf_*` linker symbols; a missing instrumentation symbol or
  an unmapped region is a hard error rather than a silently empty dump.
- `--covdump-elf <file>`: read the coverage symbols from `<file>` instead of
  the loaded image. Required when more than one ELF image is loaded.
- `--covdump-when success|always`: dump only on runs that satisfy
  `--expect-bkpt` (`success`), or on every exit including faults and
  timeouts (`always`, the default) — a run that ends badly still yields the
  counters it accumulated, and the manifest's `exit_reason` records which
  case applied.

## Debug Cross-Check Options

- `--capstone`: enable Capstone-based cross-check logging for decode/execute behavior
- `--capstone-verbose`: same as `--capstone`, with more operand-level detail in the logs

## Peripheral / Backend Options

`m33mu` can attach optional emulated or host-backed peripherals:

- `--spiflash:SPIx:file=<path>:size=<n>[:mmap=0xaddr][:cs=GPIONAME]`
- `--octospi:<port>:nor[:size=<n>][:file=<path>][:busy=<percent>]`
- `--octospi:<port>:psram[:size=<n>][:type=quad|octal]`
- `--usb`
- `--usb:udc=<name>`
- `--usb:path=/dev/gadget/<name>`
- `--tap[:name]`
- `--vde[:/path/to/vde.ctl]`
- `--tpm:SPIx:cs=GPIONAME[:file=<path>]`
- `--ta100:SPIx:cs=GPIONAME[:file=<path>][:profile=<name>][:serial=<hex>]`
- `--iotsafe-uart:<uart-base-hex>[:file=<path>]`

### OCTOSPI NOR and PSRAM

`--octospi:<port>:...` attaches a memory to an OCTOSPI port: 1 or 2 on
`stm32h5f4`, 1 on `stm32h563` and `stm32h533`. By default port 1 is mapped at
`0x90000000` and port 2 at `0x70000000`. Keys may come in any order, each at
most once. See [octospi.md](octospi.md) for the model and its limits.

- `size=<n>`: decimal or `0x` number with an optional `K` or `M` suffix, a power
  of two. NOR 1M to 32M (default 16M), quad PSRAM 1M to 16M (default 8M), octal
  PSRAM 4M to 64M (default 32M).
- `file=<path>` (NOR): keeps the contents. The file is created or padded with
  `0xFF`, and updated at each program and erase. Without it the contents are lost
  at exit. The path cannot contain `:`.
- `busy=<percent>` (NOR): scales the typical program, erase and status write
  times, 0 to 1000 (default 100). With 0 they end at once.
- `type=quad|octal` (PSRAM): the APS6404L or the APS6408L/APS256XX command set
  (default `quad`). PSRAM contents are always lost at exit.

The NOR has the quad Winbond W25Q-JV command set. Code cannot run from the
window, and without `--octospi` accesses to it fault. An `--spiflash` `mmap=`
range must not overlap a window.

With TrustZone in use, Non-secure code needs the window opened in GTZC MPCWM1 (port
1) or MPCWM5 (port 2) besides an SAU region. Until then reads give 0, writes are
ignored, and a warning is printed once.

With `--record`, use a scratch `file=`: stepping back over a store to an OCTOSPI
register is a real write and can start a command that changes the NOR and its file.

```sh
build/m33mu --cpu stm32h5f4 --octospi:1:psram:size=8M \
    --octospi:2:nor:size=16M:file=journal.bin firmware.elf
```

### Rust Plugin Secure Elements

The following devices are compiled in only when `cargo` is found at build time
(`M33MU_HAS_RUST_PLUGINS`). The simulator logic is provided by the
[wolfssl/simulators](https://github.com/wolfssl/simulators) Rust crates vendored
under `third_party/wolfssl-simulators/`.

- `--atecc608:SPIx:cs=GPIONAME[:file=<path>]`  
  Microchip ATECC608A secure element over SPI. Chip-select is a GPIO (e.g. `PA4`).
  Optional `file=` path enables NV persistence.

- `--se050:I2Cx[:addr=<hex>][:file=<path>]`  
  NXP SE050 secure element over I2C. Default address `0x48`.
  Optional `file=` path enables NV persistence.

- `--iotsafe-uart:<uart-base-hex>[:file=<path>]`  
  GSMA IoTSAFE modem+SIM simulator over an emulated UART. The modem currently
  implements an extensible AT dispatcher and `AT+CSIM` transport with IoTSAFE
  applet support for certificate files, RNG, ECC P-256 key generation, public
  key import/export, ECDSA sign/verify, ECDH, and HKDF extract. Slot and file
  identifiers are 16-bit so wolfSSL's `_ex` IoTSAFE APIs can be exercised.
  Optional `file=` path enables NV persistence for SIM files and key slots.

- `--stsafe:I2Cx[:addr=<hex>][:file=<path>]`  
  STMicro STSAFE-A120 secure element over I2C. Default address `0x20`.
  Optional `file=` path enables NV persistence.

- `--tropic01:SPIx:cs=GPIONAME[:file=<path>]`  
  Tropic Square TROPIC01 secure element over SPI (libtropic L1/L2/L3
  protocol: REQ_ID framing, X25519 handshake, AES-GCM encrypted channel).
  Chip-select is a GPIO (e.g. `PA4`). Optional `file=` path is a JSON
  NV file.

Only one Ethernet backend can be selected at a time.

## Signal Injection

Replay recorded voltage traces onto GPIO inputs. See
[signal-injection-gpio.md](signal-injection-gpio.md).

- `--signal-file=<path>`: load a `.sigc` signal container
- `--signal-bind:trace=<name>:target=<PXn>[:role=gpio]`: drive input pin `PXn` from a trace.
  `role=` defaults to `gpio`, the only role supported. Each pin can be bound once.
  On `stm32h563`, `stm32h533` and `stm32h5f4`, a bound pin in analog mode also feeds ADC1/2
  (and ADC3 on `stm32h5f4`), full scale `--adc-vref-mv`;
  see [signal-injection-adc.md](signal-injection-adc.md)
- `--signal-sync=<symbol|addr>`: start replay when the PC first reaches this address
  (a symbol requires an ELF image). Required with `--signal-bind`, optional with
  `--signal-record`; the run exits with 1 if the address is never reached
- `--vdd-mv=<mV>`: supply voltage for the GPIO input thresholds and the default ADC
  reference, decimal 1..5500 (default 3300)
- `--adc-vref-mv=<mV>`: ADC full-scale reference, decimal 1..5500 (default: `--vdd-mv`)
- `--adc-noise-lsb=<n>`: add uniform ±n LSB noise to each conversion before the clamp,
  in LSBs of the configured resolution, decimal 0..4095 (default 0)
- `--adc-seed=<s>`: noise PRNG seed, decimal or `0x` hex, 64-bit (default 0). The PRNG
  is re-seeded at every reset, so a reboot replays the same sequence
- The ADC model exists only on `stm32h563`, `stm32h533` and `stm32h5f4`; any `--adc-*` flag
  on another CPU exits with 1
- `--gpio-vil-mv=<mV>`, `--gpio-vih-mv=<mV>`: GPIO input low/high thresholds. Each one
  overrides its side only; the other keeps its default of `VDD/2 - 125 mV` / `VDD/2 + 125 mV`.
  The effective VIL must be below the effective VIH
- `--signal-record=<path>`: write the levels driven on watched output pins to a CSV
  (`t_ns,pin,level`). Times count from `--signal-sync` when given, otherwise from the
  first instruction. See [signal-record-gpio.md](signal-record-gpio.md)
- `--signal-watch:target=<PXn>`: record pin `PXn` (repeatable, up to 32). Required with
  `--signal-record`

## TrustZone / Memory / Flash Options

- `--no-tz`: run without TrustZone protections for the session
- `--secwm1=<strt>:<end>`, `--secwm2=<strt>:<end>`: provision a flash secure
  watermark on stm32h5 targets, as the option bytes of a real board carry it.
  Sectors are counted within the bank, and `strt > end` means the bank holds no
  secure sector. A bank left unnamed is secure in full.

  Passing either flag turns on the flash TrustZone filter, which reads back zero
  when the security attribute of an access does not match the attribution of the
  target sector, in both directions, exactly as silicon does. Passing neither
  leaves the filter inert and says so on stdout: which sectors are secure is a
  property of the board's option bytes rather than of the image, so there is
  nothing sound to infer from an image alone.

  wolfBoot's stm32h5 TrustZone layout, for example, is
  `--secwm1=0:47 --secwm2=0:127`: bootloader secure, boot partition non-secure so
  the application can run, bank 2 secure for the update partition at
  `0x0C100000`.

  On stm32l552 the pages are 0..127 per bank and the filter is always on while
  `OPTR.TZEN` is set. Out of reset bank 1 is secure in full and bank 2 holds no
  secure page, the provisioning wolfBoot documents for its STM32L5 TrustZone
  configurations. The L5 filter refuses only non-secure transactions (read as
  zero, writes and non-secure erases ignored); secure software may read a
  non-secure page.
- `--dualbank`: enable STM32 dual-bank flash behavior
- `--persist`: write modified flash contents back to the original input BINs when supported
- `--flash-trace <file>`: append one line per flash operation (program, erase, mass erase, or a bulk rewrite such as a bank swap) to `file`: `P <addr> <value>` (value little-endian, two hex digits per byte), `E <addr> #<len>`, `M <addr>`, `B <addr> #<len>`, and for an option byte change the firmware makes, `O <NAME>=<value> ...` with every option byte after it. Addresses are flash base plus offset. Works on every target whose flash is writable, without per-target support: each port already reports the ranges it changes for `--persist`, and the kind is read from the array (a range of 32 bytes or more left all 0xFF is an erase).
  Programs and erases the chip starts but does not carry out are operations too, which change nothing: `X <addr> <wanted> <old>` for a program the chip's rules refuse (on STM32H5, a program over a word that is not erased), `W <addr>` for a program or erase of write-protected flash. They are counted at the end of the run.
- `--optbyte NAME=VALUE`: set an option byte as the device ships, before it boots; may be repeated. The names are the target's (an unknown name lists them). STM32H5: `SWAP_BANK`, `WRPSG1`, `WRPSG2` (bit N cleared write-protects sectors 4N..4N+3 of that bank, as on the chip), `SECWM1`, `SECWM2` (raw register values; `--secwm1/2` is the friendlier form). STM32L552: `OPTR` (the whole register; `DBANK` and `SWAP_BANK` keep following the modelled geometry and swap), `SECWM1`, `SECWM2` (raw `SECWMxR1` values). Option bytes stay outside the flash image, which keeps only the flash array.
- `--flash-cut <n>`: cut the power just before flash operation `n` (counted from 0, as in the trace). The operation does not happen, the array keeps what it held, and the run stops with exit status 3. With `--persist` the image files are left in that state, so the same command line without `--flash-cut` powers the device up from the cut: a power-loss test in two runs.
- `--flash-cut-erase <addr>`: cut the power just before the first erase that covers bus address `addr`.
- `--flash-timing none|typical|max`: make flash erases and programs take the time the datasheet gives them (default `none`: instant). The core stands still meanwhile, as it fetches from that flash, while SysTick, timers and watchdogs keep counting, so a watchdog shorter than a sector erase resets the chip as on silicon. Program time counts per started program unit, erase time per started erase unit (bank and mass erases are that sum). Trace lines then end with `@<us>`. Data exists for `stm32h563` (DS14258 table 51: 31/100 us per 128 bits, 2/10 ms per 8 KB sector); other targets warn and take no time.
- `--puf-seed <value>`: fill initial RAM deterministically from a fixed PRNG seed
- `--puf-cold-boot <n>`: select the deterministic cold-boot index used for PUF noise derivation
- `--puf-noise <n>`: with `--puf-seed`, flip exactly `n` pseudo-random bits per 127-bit block
- `--meminfo`: print SAU/MPU layout and related logs
- `--boot flash|ram|spiflash`
- `--boot-offset=0x...`

## Environment Variables

- `CAPSTONE_PC=<hex>`
- `M33MU_MEMWATCH=<addr:size>`
- `M33MU_NVIC_TRACE=1`
- `M33MU_SYSTICK_TRACE=1`
- `M33MU_SLEEP_TRACE=1`
- `M33MU_PROT_TRACE=1..3`
- `M33MU_OCTOSPI_TRACE=1`: print each OCTOSPI transaction (instance, opcode, address, lines, byte count)
- `M33MU_STM32H5_IDCODE=<hex|decimal>`: replace the STM32H5 DBGMCU_IDCODE value (e.g. `0x10016484`)
- `M33MU_STM32L5_OPTR=<hex|decimal>`: the STM32L552 `FLASH_OPTR` the part powers up with (default `0x9F4F70AA`: TZEN=1, DBANK=1, RDP level 0); `--optbyte OPTR=` overrides it

See [m33mu.1](/home/dan/src/m33mu/m33mu.1) for full descriptions and examples.
