# VERA, VEBRA and VERAQD on the C64

This fork of VICE adds the VERA board of the VeraX16 PBI card (VERA_ATARI_PBI project)
to the cartridge expansion port of the C64. The board can carry three bitstreams,
selected by the user:

- **VERA 48.0.1** (default): the standard VERA card, registers at `$DF00` (or `$DE00`
  with `-verabase`), 25 MHz FPGA, audio, FX, layers and sprites.
- **VEBRA** (`blit-0.1` bitstream): fixed 640x480 1 bpp screen, power-on desktop and
  a 2D blitter in `$1B-$1D`, no audio, no FX except `FX_CTRL`.
- **VERAQD** (`qd-0.1` bitstream): fixed 640x480 1 bpp screen with a 16x16 hardware
  cursor and a QuickDraw engine, a small programmable 16 bit processor (the QDE) that
  runs QuickDraw from the command stream written to `$0D`. It has a power-on desktop,
  no audio, no layers, no sprites, no palette; FX only has `FX_CTRL`.

The card is the same in all three cases: registers at `$DF00` (or `$DE00`), the
select latch at `$DFFD` and 256 KB of GeoRAM. A change of the board resource while
the card is inserted is a new FPGA configuration: remove and insert the card again
(the emulator logs this).

## Options

| Option | Meaning |
|---|---|
| `-vebra` / `+vebra` | enable / disable the VEBRA bitstream |
| `-veraqd` / `+veraqd` | enable / disable the VERAQD bitstream (exclusive with VEBRA: the one set last wins) |
| `-vebrabase ADDR`, `-veraqdbase ADDR` | base address of the card (`0xDF00` or `0xDE00`) |
| `-vebrasdcard FILE`, `-veraqdsdcard FILE` | raw SD card image exposed through the VERA SPI |
| `-vebrarenderer R`, `-veraqdrenderer R` | renderer of the card window |
| `-vebradebuglevel N`, `-veraqddebuglevel N` | log level |
| `-veraqdfw FILE` | firmware of the QDE for the VERAQD: the hex file of `tools/qdasm.py` of VERA_ATARI_PBI |
| `-veraqdrom FILE` | handler ROM of the VERAQD (default: none) |

Resources: `VERAVebra`, `VERAQD`, `VERAQDFirmware`, `VERA`, `VERABase`, `VERAWriteable`,
and the per-board names read as the `VERA` ones. The GTK3 settings page has a check
box for each board.

In the VERAQD the window is titled `VERAQD [C64]` and the discovery registers read
DCSEL 63 `'V',0,1,1`, DCSEL 62 `'QDRW'`, DCSEL 61 interface 1, capabilities `$FF`.
The engine is `src/c64/cart/veraqd.c/.h/.veraqd_fw.h`, the same files as in atari800
and a2emu (only the license header differs). It is a clock-by-clock port of
`qde_core.v` and `qde_sys.v` of `fpga-vera/qd-0.1`, it runs the real firmware of the
bitstream (3628 words), and it includes the pictures (`REC_BEGIN`, `REC_END`,
`EXEC_LIST`). Registers, commands and formats are in
`Documentation/VERA-QD-0.1-Programmers-Reference.md` of the VERA_ATARI_PBI repository.

## Tests

- `tests/vice_veraqd_check.sh` in OpenGEOS checks the VERAQD on the C64 (49 PASS).
- The atari800 check `test/veraqd/run.sh` compares the shared engine with the C
  reference of QuickDraw and with the firmware of the board repository.
