# GPDMA peripheral requests: SPI on STM32H5

Implemented on `stm32h5f4`, `stm32h563` and `stm32h533`. The other parts that
share `cpu/stm32_spi.c` (`stm32u585`, `stm32l552`, `stm32n657`) get the SPI
register fixes below but no DMA requests.

Before this change `cpu/stm32_spi.c` ignored `CFG1.TXDMAEN`/`RXDMAEN`, so
`HAL_SPI_TransmitReceive_DMA`, `HAL_SPI_Transmit_DMA` and
`HAL_SPI_Receive_DMA` never moved data. It also had gaps that the DMA paths
hit first: no master receive-only mode (what `HAL_SPI_Receive` and
`HAL_SPI_Receive_DMA` use), `TSIZE` counted bytes instead of frames, `CSTART`
was level-triggered and never cleared, no `CSUSP`, one internal flag drove
`EOT`, `TXTF` and `TXC` together, `SR` bit 10 (reserved) read as a BUSY flag,
and `SPE` = 0 was refused while a transfer ran or the RX FIFO held data. This
change raises GPDMA requests from the SPI, through the request router of
[dma-requests.md](dma-requests.md), and closes those gaps.

Sources: RM0517 Rev 1 (H5F4) §63.4.14 "Communication using DMA", §63.11
SPI registers, Table 128 "Programmed GPDMA1/2 request"; RM0481 Rev 5
(H563/H533) same sections and request table; STM32CubeH5 HAL
`stm32h5xx_hal_spi.c` (`HAL_SPI_TransmitReceive_DMA`, `HAL_SPI_Receive_DMA`,
`HAL_SPI_Transmit_DMA`, `HAL_SPI_IRQHandler`, `SPI_CloseTransfer`,
`HAL_SPI_Abort`).

## Terms

| Term | Meaning |
|---|---|
| Frame | One data item of `CFG1.DSIZE` + 1 bits; the model moves 1, 2 or 4 bytes per frame. `TSIZE` counts frames. |
| Direction | From `CFG2.COMM`: 00 full duplex, 01 transmit-only, 10 receive-only, 11 half duplex, which transmits when `CR1.HDDIR` = 1 and receives when 0. "Receives only" below means COMM = 10, or 11 with `HDDIR` = 0. |
| Transfer | What a `CSTART` 0 → 1 edge starts: `TSIZE` frames, or endless with `TSIZE` = 0. It ends at `EOT`, on `CSUSP`, or when `SPE` clears. |
| TX request | `spiN_tx_dma`: asks the GPDMA to write one frame to `TXDR`. |
| RX request | `spiN_rx_dma`: asks the GPDMA to read one frame from `RXDR`. |
| Clocked frame | A frame the master generates without a `TXDR` write when it receives only, sending 0xFF on MOSI. |
| Pass | One run of `spi_dma_service` for an instance. |

Request numbers (RM0517 Table 128, identical in RM0481):

| | SPI1 | SPI2 | SPI3 | SPI4 | SPI5 | SPI6 |
|---|---|---|---|---|---|---|
| rx | 6 | 8 | 10 | 47 | 49 | 51 |
| tx | 7 | 9 | 11 | 48 | 50 | 52 |

SPI5/SPI6 exist on `stm32h5f4` and `stm32h563`; `stm32h533` has SPI1-SPI4.

## Decisions

| Decision | Reason |
|---|---|
| Frames still move in zero time, as for CPU accesses; requests are served synchronously by the router | Same timing model as the ADC requests |
| A transfer starts only on a `CSTART` 0 → 1 edge with `SPE` = 1, in a write that does not also set `CSUSP`; writing `CSTART` = 0 does nothing; `CSUSP` is never stored and reads 0 | RM `CR1`: `CSTART` is `rs`, `CSUSP` `w`. `SET_BIT(CR1, CSUSP)` in `HAL_SPI_Abort` writes `CSTART` back as 1 and must not restart |
| `CSTART` clears at `EOT`, on suspend and when `SPE` clears | RM `CR1.CSTART`; `HAL_SPI_Abort` waits for it |
| Master and slave keep the same transfer, `TSIZE` and `EOT` rules; only clocked frames are master-only | The in-repo fixtures run the SPI as a slave (`CFG2` = 0) with `CSTART`, 32-bit `TXDR` writes and `EOT`; there is no external master to clock a slave |
| TX request asserted while `SPE` = 1, `TXDMAEN` = 1, the direction transmits, and a transfer is running with frames left | RM: requests follow `TXP`. With no TxFIFO in the model, nothing is queued before `CSTART`; HAL sets `CSTART` right after `SPE` |
| RX request asserted while `SPE` = 1, `RXDMAEN` = 1, the direction receives, and the RX FIFO holds at least one frame | RM: requests follow `RXP` |
| A master that receives only clocks frames while the transfer has frames left and the RX FIFO has room for a frame | `HAL_SPI_Receive*` use receive-only (COMM = 10, or 1-line with `HDDIR` = 0) |
| When the RX FIFO is full, clocking stalls until a frame is read, whatever `MASRX` is; no `SUSP`, no `OVR` | Model simplification. On silicon `MASRX` = 1 suspends and sets `SUSP`, `MASRX` = 0 (HAL's default) overruns; both only matter when nothing reads `RXDR` in time |
| Transmit-only discards received bytes: `RXP` never sets | RM §63.4.14 |
| `TSIZE` counts frames; `RXPLVL` counts frames (00 above 16-bit frames), `RXWNE` means at least 4 bytes | RM `CR2.TSIZE`, `SR.RXPLVL`/`RXWNE`; the byte count ended 16-bit transfers at half length |
| `EOT`, `TXTF` and `SUSP` are separate latched flags. `EOTC` clears `EOT`, `TXTFC` clears `TXTF`, `SUSPC` clears `SUSP`; `SPE` 0 → 1 clears `EOT` only | RM `SR` bit descriptions |
| `TXC` reads 1 unless a transfer with `TSIZE` > 0 still owes frames | RM: set at the end of the transfer and while the SPI is disabled (SR reset value 0x1002); there is no TxFIFO to drain in an endless transfer |
| `SR` bit 10 reads 0 | Reserved (RM `SR`); the old BUSY bit is internal state only |
| `SPE` = 0 is always accepted: it ends any transfer, flushes the RX FIFO, clears `CSTART`, and ends the bus transaction once when `poll_cs` = 0 or `CFG2.SSOE` = 1; the latched flags stay | RM `CR1.SPE`. `SPI_CloseTransfer` clears `SPE` on a DMA error or a polling timeout, mid-transfer |
| `CSUSP` = 1 during a transfer ends it, sets `SUSP` (IRQ if `EOTIE`) and clears `CSTART` | `HAL_SPI_Abort`; the only way to stop an endless transfer |
| `EOT` stays latched until `EOTC` or re-enable | HAL enables `EOTIE` only from the DMA complete callback, after `EOT` is set |
| A DMA beat or CPU access wider than a frame moves one frame; with that direction's DMA enable bit set it warns once | Existing fixtures write 32 bits to `TXDR` with 8-bit frames and expect one frame; packing is not modelled |
| `TXDMAEN`/`RXDMAEN` on a part without request support warns once | Same rule as the ADC's `DMAEN` |
| A pass counts frames (TX frames plus clocked frames). A `TSIZE`-bounded transfer runs to its end in one pass; an endless transfer moves at most 32 frames per pass and `stm32_spi_poll` continues it | Bounded transfers complete synchronously; an endless transfer with a circular channel cannot hang a register write, and advances at the device poll cadence |
| A ready callback arriving during a pass sets a re-run flag: the pass clears its per-direction stops and loops again | A link transfer can change `REQSEL` while a pass runs (`gpdma_notify_ready`) |
| `stm32_spi_poll` runs the pass for every enabled instance | Continues endless transfers and retries a direction a pass gave up on |
| The H5 parts set `poll_cs` = 1, as `stm32u585` does: with software NSS the bus transaction follows the GPIO chip select, not `SPE`; with `CFG2.SSOE` = 1 (the SPI drives NSS) `SPE` = 0 still ends it. A device on H5 with software NSS therefore needs `cs=` | HAL clears `SPE` after every transfer; a command then a `HAL_SPI_Receive_DMA` under one CS must reach the same flash command. The H5 GPIO model already re-polls every SPI device on each GPIO change (`exti_gpio_update_cb`), and `spiflash`/`tpm_tis` follow CS when it is configured |
| Requests per frame, not per packet (`FTHLV` ignored) | One beat per request, as the router serves |

## Interface

`struct stm32_spi_config` (`cpu/stm32_spi.h`) gets four trailing fields,
also added (NULL) to the positional initializers of the non-H5 parts:

```c
const int *dma_rx_line;                                  /* per instance, -1: none */
const int *dma_tx_line;
enum stm32_dma_req_result (*dma_request)(mm_u32 line);   /* NULL: no requests */
void (*dma_bind)(mm_u32 line, void (*ready)(void *ctx), void *ctx);
```

`dma_request` takes no context: the H5 router is a singleton
(`stm32h5_dma_request`). `stm32_spi_init` binds each instance's lines through
`dma_bind` with the instance as context; the ready callback runs the
instance's pass, and does nothing for an instance not initialised
(`owner` = 0). `stm32_spi.c` includes only `stm32_dma_req.h`.

`struct stm32_spi_inst` gets `endless`, `eot`, `txtf`, `suspended`
(replacing `eot_pending`), `tx_frames` (frames shifted, the TX progress
measure), `dma_rx_line`, `dma_tx_line`, `dma_busy`, `dma_rerun` and
`dma_warned`.

## SPI behaviour

**Pass** (`spi_service`): returns at once if `owner` = 0 or `dma_busy` is
set. Else sets `dma_busy` and loops:
1. RX request asserted and RX not stopped: call `dma_request(rx)`. If the
   result is `NONE`, or the FIFO did not shrink (the channel's `SAR` is not
   `RXDR`), stop RX for this pass (the second case warns once).
2. Else, a master that receives only, with frames left and room in the FIFO,
   and under the frame limit: clock one frame.
3. Else, TX request asserted, TX not stopped and under the frame limit: call
   `dma_request(tx)`. If the result is `NONE`, or the TX frame counter did not
   advance (the channel's `DAR` is not `TXDR`), stop TX for this pass (the
   second case warns once).
4. Else, if `dma_rerun`: clear it and both stops, loop. Otherwise end the pass.

The frame limit is 32 frames per pass for `TSIZE` = 0 and none otherwise.
RX goes first, so a full-duplex DMA drains each received frame before the
next TX beat. `LAST` needs no SPI action: `EOT` follows `TSIZE`, not the
channel.

The pass runs after: a `CFG1` write, a `CR1` write, a CPU `TXDR` write, a CPU
`RXDR` read, a `CFG1`/`CFG2` write, a ready callback from the router, and
`stm32_spi_poll`. DMA accesses to `TXDR`/`RXDR` happen inside the pass; their
own call returns at once because `dma_busy` is set. Only a ready callback
marks a re-run.

**Transfer end**: after the frame that brings the remaining count to 0, `EOT`
and `TXTF` are set, `CSTART` clears, no further frame is clocked. The RX FIFO
keeps unread frames and RX requests continue until it is empty.

**Interrupts**: `stm32_spi_poll` pends the IRQ for `SUSP` with `EOTIE`, in
addition to the existing `RXP`/`TXP`/`DXP`/`EOT`/`TXTF` sources. `TXC` is
not an interrupt source: it reads 1 whenever the SPI is idle, and HAL's
handler acts only on `EOT` and `SUSP`.

**CPU accesses**: in receive-only, `TXDR` writes are ignored. A frame that
does not fit in the RX FIFO is dropped whole.

## H5 glue

`cpu/stm32h5f4/stm32h5f4_spi.c`, `cpu/stm32h563/stm32h563_spi.c` and
`cpu/stm32h533/stm32h533_spi.c` give the request numbers above,
`dma_request` = `stm32h5_dma_request`, `dma_bind` = `stm32h5_dma_bind` and
`poll_cs` = 1. `mm_target_spi_init` runs in
`mm_execution_state_init_target_devices`, after
`mm_execution_state_register_target_mmio` initialises the router, so the
bindings hold; a system reset repeats both, a SoC reset touches neither.

## Snapshots

The SPI snapshot replaces `eot_pending` with `eot`, `txtf`, `suspended` and
adds `endless`, `tx_frames` and `dma_warned` (snapshot version 2). `--record` has the same limits as the
ADC requests ([dma-requests.md](dma-requests.md), Snapshots): beats started by
a firmware store are logged inside its step; beats continued by
`stm32_spi_poll` are not.

## Not implemented

TxFIFO/RxFIFO sizes per instance, `FTHLV` packets and data packing (so
`HAL_SPI_Transmit`/`Receive` polling with `FifoThreshold` above one frame,
which accesses several frames at once, does not reach `TSIZE`; a CPU access
narrower than a frame counts as a whole frame), `OVR`,
`UDR`, `MODF`, `CRC`, TI mode, I2S, slave mode with an external master,
`MASRX` suspend in receive-only, bit timing (`MBR`), security and privilege
checks for SPI registers.

## Tests

Host (`tests/`):
- `stm32_spi_test.c` additions, CPU path: `TSIZE` and `RXPLVL` in frames with
  16-bit frames; transmit-only leaves the RX FIFO empty; master receive-only
  fills the FIFO at `CSTART`, refills after each `RXDR` read, ends at `TSIZE`
  with `EOT`; half duplex with `HDDIR` = 0 the same; slave receive-only clocks
  nothing; slave full duplex with `CFG2` = 0 and `CR1 |= CSTART` reaching
  `EOT` twice in a row (the fixtures' pattern); `CSTART` cleared at `EOT`;
  `CR1` = `SPE|CSTART|CSUSP` mid-transfer suspends without restarting, sets
  `SUSP`, clears `CSTART`, pends the IRQ with `EOTIE`, `SUSPC` clears it;
  `TXTFC` alone leaves `EOT` set; `SPE` = 0 accepted mid-transfer and with
  data in the FIFO; `EOT` latched and pended once `EOTIE` is set later;
  re-enable clears `EOT` but not `TXTF`/`SUSP`; `SR` bit 10 reads 0; `TXC`.
- `stm32_spi_test.c` additions with a fake `dma_request`: full-duplex pass
  order (RX before the next TX); `NONE` stops a direction; no-progress guards;
  requests gated by `SPE`, enable bits, direction and `CSTART`; ready callback
  runs the pass, and one arriving during a pass re-runs it; endless transfer
  moves 32 frames per pass and continues on poll; snapshot round trip.
- `stm32h5_spi_dma_test.c`: SPI → router → GPDMA → RAM on the H5 memory map
  with a fake bus device: HAL-ordered full-duplex transfer with `TCF` and
  `EOT`; transmit-only; receive-only; 16-bit frames with half-word beats;
  circular receive-only with `TSIZE` = 0 and `HTF`/`TCF`, stopped by `CSUSP`;
  a SoC reset and a target reset both keep the request bindings.

Firmware (register-level, BKPT 0x7f, added to `firmware-build` and
`.github/workflows/test-firmware.yml`), with a dedicated flash file
(`--spiflash:SPI1:file=/tmp/spi-dma-flash.bin:size=4096:cs=PB0`). GPDMA1
channel 0 serves RX (`SSEC` = 0, `DSEC` = 1) and channel 1 TX (`SSEC` = 1,
`DSEC` = 0), both secure and privileged as in the ADC DMA fixtures. The
fixtures build with `tests/firmware/_signal_common/common.mk`, whose vector
table gains `GPDMA1_CH1_Handler` (IRQ 28) and `SPI1_Handler` (IRQ 55). As in
HAL, the DMA complete interrupt enables `EOTIE` and the SPI `EOT` interrupt
closes the transfer (`SPE` = 0, DMA enable bits cleared).
- `test-stm32h5f4-spi-dma`: RDID by full-duplex DMA (C2 20 0C); WREN and
  sector erase by CPU; four page programs by transmit-only DMA; read back by
  full-duplex DMA; read back by a CPU command then receive-only DMA under one
  CS; circular receive-only with `TSIZE` = 0 stopped as `HAL_SPI_Abort` does
  (`CSUSP`, wait for `CSTART` = 0, clear `SUSP`, abort the channel), checking
  that the buffer holds a contiguous, lap-aligned window of the flash.
  Also built for `stm32h563` and `stm32h533` (`test-stm32h563-spi-dma`,
  `test-stm32h533-spi-dma`, same `main.c`).
