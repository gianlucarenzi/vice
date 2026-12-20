/*
 * vera_core.c - VERA (Video Enhanced Retro Adapter of the Commander X16),
 *               machine independent core.
 *
 * Ported from the VeraX16 PBI card of atari800 (src/pbi_verax16.c): the chip
 * is the same, only the bus glue differs. The host (vera.c for the C64) maps
 * the 32 registers, drives the time and takes the IRQ and the frames.
 *
 * VERA register map (offsets from the base of the host):
 *   0x00 ADDR_L      VRAM address bits  7:0 (active address port)
 *   0x01 ADDR_M      VRAM address bits 15:8
 *   0x02 ADDR_H      bit[0]=A16; bits[7:4]=auto-increment selector
 *   0x03 DATA0       VRAM access via address port 0 (auto-advances)
 *   0x04 DATA1       VRAM access via address port 1 (auto-advances)
 *   0x05 CTRL        bit[0]=ADDRSEL, bit[1]=DCSEL, bit[7]=RESET
 *   0x06 IEN         interrupt enable (bits: VSYNC RASTER SPRCOL AFLOW)
 *   0x07 ISR         interrupt status (R); write 1 to clear bits (W)
 *   0x08 IRQLINE_L   raster interrupt scanline, bits 7:0
 *   0x09-0x0C        DCSEL-muxed (DC_VIDEO.. / DC_HSTART.. / FX registers)
 *   0x0D-0x13        Layer 0 registers (L0_CONFIG .. L0_VSCROLL_H)
 *   0x14-0x1A        Layer 1 registers (L1_CONFIG .. L1_VSCROLL_H)
 *   0x1B  AUDIO_CTRL, 0x1C AUDIO_RATE, 0x1D AUDIO_DATA (PCM FIFO)
 *   0x1E  SPI_DATA,   0x1F SPI_CTRL
 *
 * VERA VRAM layout (128 KB, $00000-$1FFFF):
 *   $00000-$1F9BF : tile/bitmap/map data
 *   $1F9C0-$1F9FF : PSG voice registers (16 voices x 4 bytes)
 *   $1FA00-$1FBFF : palette (256 entries x 2 bytes, 12-bit RGB)
 *   $1FC00-$1FFFF : sprite attributes (128 sprites x 8 bytes)
 *
 * Written by
 *  Gianluca Renzi <gianlucarenzi@eurek.it>
 *
 * This file is part of VICE, the Versatile Commodore Emulator.
 * See README for copyright notice.
 *
 *  This program is free software; you can redistribute it and/or modify
 *  it under the terms of the GNU General Public License as published by
 *  the Free Software Foundation; either version 2 of the License, or
 *  (at your option) any later version.
 *
 *  This program is distributed in the hope that it will be useful,
 *  but WITHOUT ANY WARRANTY; without even the implied warranty of
 *  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 *  GNU General Public License for more details.
 *
 *  You should have received a copy of the GNU General Public License
 *  along with this program; if not, write to the Free Software
 *  Foundation, Inc., 59 Temple Place, Suite 330, Boston, MA
 *  02111-1307  USA.
 *
 */

#include "vice.h"

#include <math.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <sys/types.h>
#ifdef HAVE_UNISTD_H
#include <unistd.h>
#endif

#include "vera_compat.h"
#include "vera_core.h"
#include "vera_video.h"
#include "vebra_blit.h"
#include "veraqd.h"
#include "veraqd_fw.h"

#if defined(_WIN32)
#define fseeko fseeko64
#define ftello ftello64
#endif
/* ------------------------------------------------------------------ */
/* Configuration                                                        */
/* ------------------------------------------------------------------ */

static int   verax16_debuglevel = 0;

#define VERAX16_LOG(level, ...) \
    do { if (verax16_debuglevel >= (level)) Log_print(__VA_ARGS__); } while (0)

static char   verax16_sdcard_filename[FILENAME_MAX] = "";
static FILE  *verax16_sdcard_file       = NULL;
static off_t  verax16_sdcard_size       = 0;
static int    verax16_sdcard_writable   = FALSE;

int vera_core_enabled = FALSE;

/* host lines per second x 100 (vera_core_set_host_line_rate) */
static unsigned int vera_host_line_rate_x100 = 0;

/* ------------------------------------------------------------------ */
/* VERA chip constants                                                  */
/* ------------------------------------------------------------------ */

#define VERA_VRAM_SIZE   0x20000u   /* 128 KB */

/* Emulated VERA firmware: 48.0.1 (X16Community vera-module, top.v VERSION_*) */
#define VERA_VERSION_MAJOR 48u
#define VERA_VERSION_MINOR 0u
#define VERA_VERSION_PATCH 1u

/* FX coprocessor modes */
#define FX_MODE_NORMAL     0
#define FX_MODE_LINE_DRAW  1
#define FX_MODE_POLY_FILL  2
#define FX_MODE_AFFINE     3

/* VERA ADDR_H auto-increment step lookup (index = ADDR_H bits[7:3]) */
static const int vera_step_lut[32] = {
    0,   0,
    1,   -1,
    2,   -2,
    4,   -4,
    8,   -8,
    16,  -16,
    32,  -32,
    64,  -64,
    128, -128,
    256, -256,
    512, -512,
    40,  -40,
    80,  -80,
    160, -160,
    320, -320,
    640, -640
};

/* ------------------------------------------------------------------ */
/* VERA chip state                                                      */
/* ------------------------------------------------------------------ */

/* Bumped by every write that can change the picture (VRAM data, DC and layer
 * registers, power-on/reset, direct VRAM pokes): the renderer skips lines
 * whose last render used the current value. */
static unsigned int vera_video_version = 1;

unsigned int vera_core_get_video_version(void)
{
    return vera_video_version;
}

/* 128 KB VRAM — not cleared on soft chip reset, only on power-on */
static UBYTE vera_vram[VERA_VRAM_SIZE];

/* VEBRA (Versatile Embedded Blitter Retro Adapter) is this same board loaded with the
 * blit-0.1 bitstream (fpga-vera/blit-0.1 of VERA_ATARI_PBI): the same 32 registers, the same
 * video generator, layers, sprites, palette and SPI, but no audio, no composite output and no
 * FX (only transparent writes, 4-bit mode and the 16-bit hop), a power-on desktop, and a
 * 1 bpp blitter in the registers $1B-$1D.  It replaces the VERA 48.0.1 bitstream when the host
 * asks for it (vera_core_set_vebra() before the power-on); what differs is switched by
 * vebra_mode. */
static int vebra_mode = FALSE;

/* VERAQD is this same board loaded with the qd-0.1 bitstream (fpga-vera/qd-0.1 of VERA_ATARI_PBI): a
 * 640x480 1 bpp display with a 16x16 cursor, the SD card and the registers of the others, and no
 * layers, sprites, palette, audio or FX.  A small processor in the FPGA runs QuickDraw from the commands
 * written to one register ($0D), through the same blitter as the VEBRA's (veraqd.h): the emulation
 * runs the firmware of the bitstream.  vera_core_set_veraqd() selects it before the power-on;
 * veraqd_mode is exclusive with vebra_mode. */
static int veraqd_mode = FALSE;
static char veraqd_fw_filename[1024] = "";              /* another firmware (the hex file of tools/qdasm.py) */
static uint16_t veraqd_pm[VERAQD_PM_SIZE];              /* the firmware the engine loads at power-on */
/* the two boards with a mono screen and no audio FIFO (the blit-0.1 and the qd-0.1 bitstreams) */
#define MONO_BOARD (vebra_mode || veraqd_mode)

/* VEBRA: vera_vram[] above $1FA00 is what the video shows there (the palette RAM and the
 * sprite attribute RAM), which only the CPU writes; the blitter reaches the RAM under them,
 * kept here.  The CPU writes both and reads this one. */
#define VEBRA_TOP_BASE 0x1FA00u
static UBYTE vebra_top[VERA_VRAM_SIZE - VEBRA_TOP_BASE];

/* the byte DATA0/DATA1 read at addr */
static UBYTE vera_vram_peek(ULONG addr)
{
    addr &= 0x1FFFFu;
    if (vebra_mode && addr >= VEBRA_TOP_BASE)
        return vebra_top[addr - VEBRA_TOP_BASE];
    return vera_vram[addr];
}

/* Two independent address ports.
 * ADDRx registers address the port selected by CTRL.ADDRSEL.
 * DATA0 always uses port 0; DATA1 always uses port 1.              */
static UBYTE vera_addr_l[2];    /* VRAM address bits  7:0  */
static UBYTE vera_addr_m[2];    /* VRAM address bits 15:8  */
static UBYTE vera_addr_h[2];    /* bit[0]=A16; bit[1]=nibble; bit[2]=nibble incr; bits[7:3]=INCR index */
static UBYTE vera_rddata[2];    /* DATA port read-ahead latch */

/* CTRL: bit[0]=ADDRSEL, bits[6:1]=DCSEL, bit[7]=RESET (self-clearing) */
static UBYTE vera_ctrl    = 0;
static UBYTE vera_ien     = 0;   /* interrupt enable (bits 3:0) */
static UBYTE vera_isr     = 0;   /* interrupt status  */
static UWORD vera_irqline = 0;   /* raster IRQ line (bits 8:0) */
static UWORD vera_scanline_raw = 0;  /* current raster line before 9-bit clamp */
static UBYTE vera_current_field = 0;
static unsigned int vera_scanline_accum = 0;
static int vera_midline_x_fp = 0;
static UBYTE vera_sprite_frame_collisions = 0;

/* DCSEL-muxed registers at offsets 0x09-0x0C (4 regs × 64 banks):
 *   vera_dc[0]: DC_VIDEO, DC_HSCALE, DC_VSCALE, DC_BORDER  (DCSEL=0)
 *   vera_dc[1]: DC_HSTART, DC_HSTOP, DC_VSTART, DC_VSTOP   (DCSEL=1)
 *   vera_dc[2]: FX_CTRL, FX_TILEBASE, FX_MAPBASE, FX_ACCUM (DCSEL=2)
 *   ... and so on.                                                 */
static UBYTE vera_dc[64][4];

/* FX coprocessor state */
static int32_t fx_pixel_pos_x = 0; /* 11.9 fixed point (20 bits) */
static int32_t fx_pixel_pos_y = 0; /* 11.9 fixed point (20 bits) */
static int16_t fx_pixel_incr_x = 0; /* 6.9 fixed point (15 bits) */
static int16_t fx_pixel_incr_y = 0; /* 6.9 fixed point (15 bits) */
static int fx_pixel_incr_x_times_32 = FALSE;
static int fx_pixel_incr_y_times_32 = FALSE;
static UBYTE fx_addr1_mode = 0;
static int fx_4bit_mode = FALSE;
static int fx_16bit_hop = FALSE;
static int fx_transparency_enabled = FALSE;
static int fx_cache_write_enabled = FALSE;
static int fx_cache_fill_enabled = FALSE;
static int fx_one_byte_cache_cycling = FALSE;
static UBYTE fx_tiledata_base_address = 0;
static UBYTE fx_map_base_address = 0;
static UBYTE fx_map_size = 0;
static int fx_apply_clip = FALSE;
static int fx_2bit_polygon_pixels = FALSE;
static uint32_t ib_cache32 = 0;
static UBYTE fx_cache_byte_index = 0;
static UBYTE fx_cache_nibble_index = 0;
static int fx_cache_increment_mode = 0;
static int fx_mult_enabled = FALSE;
static int fx_add_or_sub = 0;
static int fx_accumulate = FALSE;
static int32_t fx_mult_accumulator = 0;

static int fx_2bit_poke_mode = FALSE;
static UBYTE fx_16bit_hop_start_index = 0;

/* Layer 0 — fixed at offsets 0x0D-0x13 (7 registers) */
static UBYTE vera_l0[7];        /* CONFIG, MAPBASE, TILEBASE, HSCROLL_L/H, VSCROLL_L/H */

/* Layer 1 — fixed at offsets 0x14-0x1A (7 registers) */
static UBYTE vera_l1[7];        /* CONFIG, MAPBASE, TILEBASE, HSCROLL_L/H, VSCROLL_L/H */

/* Audio */
static UBYTE vera_audio_ctrl = 0;
static UBYTE vera_audio_rate = 0;      /* effective step (256-x above 128) */
static UBYTE vera_audio_rate_raw = 0;  /* value written, read back as is */

#define VERA_AUDIO_FIFO_SIZE   4096u
#define VERA_AUDIO_FIFO_MASK   (VERA_AUDIO_FIFO_SIZE - 1u)
#define VERA_AUDIO_FIFO_CAPACITY (VERA_AUDIO_FIFO_SIZE - 1u)
#define VERA_AUDIO_AFLOW_MASK  0x08u
#define VERA_PSG_VOICE_COUNT   16
#define VERA_PSG_REG_BASE      0x1F9C0u
#define VERA_DAC_RATE          (25000000.0 / 512.0)
#define VERA_PCM_MIX_SCALE     0.50

static UBYTE vera_pcm_fifo[VERA_AUDIO_FIFO_SIZE];
static unsigned int vera_pcm_fifo_read = 0;
static unsigned int vera_pcm_fifo_write = 0;
static unsigned int vera_pcm_fifo_count = 0;
/* PCM on VERA time (audio.v next_sample: one DAC sample every 512 clocks): the
   FIFO drains, and AFLOW changes, as CPU time passes, mixer or not */
static unsigned long long vera_pcm_done = 0;   /* VERA clock the PCM has run up to */
static UBYTE vera_pcm_acc = 0;                 /* pcm.v sr_accum_r */
#define VERA_PCM_RING 8192u
static int vera_pcm_ring[VERA_PCM_RING][2];    /* DAC-rate samples for the mixer */
static unsigned int vera_pcm_ring_wr = 0, vera_pcm_ring_cnt = 0;
static double vera_pcm_out_phase = 0.0;
static int vera_pcm_out_left = 0, vera_pcm_out_right = 0;
static int vera_pcm_current_left = 0;
static int vera_pcm_current_right = 0;
static int vera_pcm_current_valid = FALSE;

static const UBYTE vera_pcm_volume_lut[16] = {
    0, 1, 2, 3, 4, 5, 6, 8, 11, 14, 18, 23, 30, 38, 49, 64
};

static unsigned int vera_host_playback_freq = 0;
static unsigned int vera_host_channels = 1;
static int vera_host_sample_size = 2;

typedef struct {
    UWORD noiseval;
    uint32_t phase;
} VERA_PSGState;

static VERA_PSGState vera_psg_state[VERA_PSG_VOICE_COUNT];
static UWORD vera_psg_noise_state = 1;
static double vera_psg_phase = 0.0;
static int vera_psg_last_left = 0;
static int vera_psg_last_right = 0;

/* PSG level relative to POKEY, in percent. 100 = a voice at full volume
   (63, 50% pulse) has the same RMS as a POKEY channel playing a pure tone
   at volume 15: measured on mzpokeysnd (NONLINEAR_MIXING, 16 bit) ~5500,
   VERA voice with the x16emu scale below ~2010. */
static int verax16_psg_volume = 100;
#define VERA_PSG_POKEY_MATCH   2.74

static const UWORD vera_psg_volume_lut[64] = {
      0,                                           4,   8,  12,
     16,  17,  18,  20,  21,  22,  23,  25,  26,  28,  30,  31,
     33,  35,  37,  40,  42,  45,  47,  50,  53,  56,  60,  63,
     67,  71,  75,  80,  85,  90,  95, 101, 107, 113, 120, 127,
    135, 143, 151, 160, 170, 180, 191, 202, 214, 227, 241, 255,
    270, 286, 303, 321, 341, 361, 382, 405, 429, 455, 482, 511
};

/* SPI */
static UBYTE vera_spi_data = 0xFF;
static UBYTE vera_spi_ctrl = 0;
static UBYTE vera_spi_tx = 0xFF;
static int vera_spi_ss = FALSE;
static int vera_spi_busy = FALSE;
static int vera_spi_autotx = FALSE;
/* spictrl.v state: see vera_spi_clock() */
static UBYTE vera_spi_miso = 0xFF;      /* what the card drives during this byte */
static UBYTE vera_spi_bitcnt = 0;       /* bitcnt_r: busy while nonzero */
static UBYTE vera_spi_div = 0;          /* div_cnt_r, 5 bits, free running */
static int vera_spi_sck = FALSE;        /* clk_r */
static unsigned long long vera_spi_done = 0;   /* VERA clock the SPI has run up to */

enum {
    VERA_SD_CMD0   = 0,
    VERA_SD_CMD8   = 8,
    VERA_SD_CMD9   = 9,
    VERA_SD_CMD12  = 12,
    VERA_SD_CMD13  = 13,
    VERA_SD_CMD16  = 16,
    VERA_SD_CMD17  = 17,
    VERA_SD_CMD18  = 18,
    VERA_SD_CMD24  = 24,
    VERA_SD_CMD25  = 25,
    VERA_SD_CMD55  = 55,
    VERA_SD_CMD58  = 58,
    VERA_SD_ACMD13 = 0x80 | 13,
    VERA_SD_ACMD41 = 0x80 | 41
};

static UBYTE vera_sd_rxbuf[515];
static int vera_sd_rxbuf_idx = 0;
static ULONG vera_sd_lba = 0;
static UBYTE vera_sd_last_cmd = 0;
static int vera_sd_is_acmd = FALSE;
static int vera_sd_is_idle = TRUE;
static int vera_sd_is_initialized = FALSE;
static int vera_sd_ongoing_multiblock_read = FALSE;
static int vera_sd_ongoing_multiblock_write = FALSE;   /* CMD25: $FC blocks until $FD */
static int vera_sd_selected = FALSE;
static const UBYTE *vera_sd_response = NULL;
static int vera_sd_response_length = 0;
static int vera_sd_response_counter = 0;

/* ------------------------------------------------------------------ */
/* VERA internal helpers                                                */
/* ------------------------------------------------------------------ */

/* Reconstruct full 17-bit VRAM address from the three address bytes */
#define VERA_FULL_ADDR(p) \
    (((ULONG)(vera_addr_h[(p)] & 0x01u) << 16) | \
     ((ULONG)vera_addr_m[(p)] << 8) | (ULONG)vera_addr_l[(p)])

static void vera_set_full_addr(int p, ULONG addr)
{
    vera_addr_l[p] = (UBYTE)(addr & 0xFFu);
    vera_addr_m[p] = (UBYTE)((addr >> 8) & 0xFFu);
    vera_addr_h[p] = (vera_addr_h[p] & 0xFEu) | (UBYTE)((addr >> 16) & 0x01u);
}

static int vera_fx_increment_index(int p)
{
    return (vera_addr_h[p] >> 3) & 0x1F;
}

static int vera_fx_addr_nibble(int p)
{
    return (vera_addr_h[p] >> 1) & 1;
}

static void vera_fx_set_addr_nibble(int p, int nibble)
{
    vera_addr_h[p] = (vera_addr_h[p] & (UBYTE)~0x02u) | (UBYTE)(nibble ? 0x02u : 0x00u);
}

static int vera_fx_nibble_increment(int p)
{
    return (vera_addr_h[p] >> 2) & 1;
}

static int vera_adjust_fx_hop_step(int p, ULONG addr, int step)
{
    if (p == 1 && fx_16bit_hop)
    {
        int align = (int)(fx_16bit_hop_start_index & 0x03u);
        int lane = (int)(addr & 0x03u);

        if (step == 4)
            return (align == lane) ? 1 : 3;
        if (step == -4)
            return (align == lane) ? -1 : -3;
        if (step == 320)
            return (align == lane) ? 1 : 319;
        if (step == -320)
            return (align == lane) ? -1 : -319;
    }

    return step;
}

static void vera_advance_custom(int p, int step)
{
    ULONG addr = VERA_FULL_ADDR(p);

    if (fx_4bit_mode && vera_fx_nibble_increment(p) && step == 0)
    {
        if (vera_fx_addr_nibble(p))
        {
            if ((vera_fx_increment_index(p) & 1) == 0)
                addr = (addr + 1u) & 0x1FFFFu;
            vera_fx_set_addr_nibble(p, 0);
        }
        else
        {
            if (vera_fx_increment_index(p) & 1)
                addr = (addr - 1u) & 0x1FFFFu;
            vera_fx_set_addr_nibble(p, 1);
        }
        vera_set_full_addr(p, addr);
        return;
    }

    if (step != 0)
    {
        step = vera_adjust_fx_hop_step(p, addr, step);
        addr = (addr + step) & 0x1FFFFu;
        vera_set_full_addr(p, addr);
    }
}

/* Advance address port p by its configured step after a DATA access */
static void vera_advance(int p)
{
    vera_advance_custom(p, vera_step_lut[vera_fx_increment_index(p)]);
}

static void vera_refresh_prefetch(int p)
{
    vera_rddata[p] = vera_vram_peek(VERA_FULL_ADDR(p));
}

static UBYTE vera_fx_cache_get_byte(int index)
{
    return (UBYTE)((ib_cache32 >> (index * 8)) & 0xFFu);
}

static void vera_fx_cache_set_byte(int index, UBYTE value)
{
    uint32_t mask = ~(0xFFu << (index * 8));

    ib_cache32 = (ib_cache32 & mask) | ((uint32_t)value << (index * 8));
}

static void vera_fx_cache_fill_push(UBYTE value, int addr_nibble)
{
    if (!fx_cache_fill_enabled)
        return;

    if (fx_4bit_mode)
    {
        UBYTE nibble_read = addr_nibble ? (UBYTE)((value & 0x0Fu) << 4) : (UBYTE)(value & 0xF0u);

        if (fx_cache_nibble_index)
        {
            UBYTE current = vera_fx_cache_get_byte(fx_cache_byte_index);
            vera_fx_cache_set_byte(fx_cache_byte_index, (UBYTE)((current & 0xF0u) | (nibble_read >> 4)));
            fx_cache_nibble_index = 0;
            fx_cache_byte_index = (fx_cache_byte_index + 1u) & 0x03u;
        }
        else
        {
            UBYTE current = vera_fx_cache_get_byte(fx_cache_byte_index);
            vera_fx_cache_set_byte(fx_cache_byte_index, (UBYTE)((current & 0x0Fu) | nibble_read));
            fx_cache_nibble_index = 1;
        }
    }
    else
    {
        vera_fx_cache_set_byte(fx_cache_byte_index, value);
        if (fx_cache_increment_mode)
            fx_cache_byte_index = (fx_cache_byte_index & 0x02u) | ((fx_cache_byte_index + 1u) & 0x01u);
        else
            fx_cache_byte_index = (fx_cache_byte_index + 1u) & 0x03u;
    }
}

static void vera_fx_vram_cache_write(ULONG address, UBYTE data, UBYTE nibble_mask)
{
    UBYTE old = vera_vram[address & 0x1FFFFu];
    UBYTE result = data;

    if (nibble_mask & 0x02u)
        result = (UBYTE)((result & 0x0Fu) | (old & 0xF0u));
    if (nibble_mask & 0x01u)
        result = (UBYTE)((result & 0xF0u) | (old & 0x0Fu));

    vera_vram[address & 0x1FFFFu] = result;
}

static void vera_fx_write_data(ULONG address, int addr_nibble, UBYTE value)
{
    if (fx_cache_write_enabled)
    {
        UBYTE cache_to_use[4];
        UBYTE wrdata_to_use;
        UBYTE ram_wrdata[4];
        UBYTE nibble_mask[4];
        int i;

        if (fx_mult_enabled)
        {
            int32_t m_result = (int16_t)((vera_fx_cache_get_byte(1) << 8) | vera_fx_cache_get_byte(0)) *
                               (int16_t)((vera_fx_cache_get_byte(3) << 8) | vera_fx_cache_get_byte(2));

            if (fx_add_or_sub)
                m_result = fx_mult_accumulator - m_result;
            else
                m_result = fx_mult_accumulator + m_result;

            cache_to_use[0] = (UBYTE)(m_result & 0xFF);
            cache_to_use[1] = (UBYTE)((m_result >> 8) & 0xFF);
            cache_to_use[2] = (UBYTE)((m_result >> 16) & 0xFF);
            cache_to_use[3] = (UBYTE)((m_result >> 24) & 0xFF);
        }
        else
        {
            for (i = 0; i < 4; i++)
                cache_to_use[i] = vera_fx_cache_get_byte(i);
        }

        if (fx_one_byte_cache_cycling)
            wrdata_to_use = vera_fx_cache_get_byte(fx_cache_byte_index);
        else
            wrdata_to_use = value;

        if (!fx_one_byte_cache_cycling)
        {
            for (i = 0; i < 4; i++)
                ram_wrdata[i] = cache_to_use[i];
        }
        else
        {
            for (i = 0; i < 4; i++)
                ram_wrdata[i] = wrdata_to_use;
        }

        if (fx_transparency_enabled)
        {
            if (fx_4bit_mode)
            {
                for (i = 0; i < 4; i++)
                {
                    nibble_mask[i] = (UBYTE)((((ram_wrdata[i] & 0xF0u) == 0u) << 1) |
                                             ((ram_wrdata[i] & 0x0Fu) == 0u));
                }
            }
            else
            {
                for (i = 0; i < 4; i++)
                    nibble_mask[i] = (ram_wrdata[i] != 0u) ? 0u : 3u;
            }
        }
        else
        {
            nibble_mask[0] = value & 0x03u;
            nibble_mask[1] = (value >> 2) & 0x03u;
            nibble_mask[2] = (value >> 4) & 0x03u;
            nibble_mask[3] = (value >> 6) & 0x03u;
        }

        address &= 0x1FFFCu;
        for (i = 0; i < 4; i++)
            vera_fx_vram_cache_write(address + (ULONG)i, ram_wrdata[i], nibble_mask[i]);
        return;
    }

    if (fx_transparency_enabled)
    {
        if (fx_4bit_mode ? ((value & 0x0Fu) == 0u) : (value == 0u))
            return;
    }

    if (fx_4bit_mode)
    {
        UBYTE old = vera_vram[address & 0x1FFFFu];
        UBYTE result;

        if (addr_nibble)
            result = (UBYTE)((old & 0x0Fu) | (value << 4));
        else
            result = (UBYTE)((old & 0xF0u) | (value & 0x0Fu));
        vera_vram[address & 0x1FFFFu] = result;
    }
    else
    {
        vera_vram[address & 0x1FFFFu] = value;
    }
    if (vebra_mode && (address & 0x1FFFFu) >= VEBRA_TOP_BASE)       /* the CPU writes the RAM too */
        vebra_top[(address & 0x1FFFFu) - VEBRA_TOP_BASE] = vera_vram[address & 0x1FFFFu];
}

static void vera_fx_affine_prefetch(void)
{
    ULONG address;
    UBYTE affine_x_tile = (UBYTE)((fx_pixel_pos_x >> 12) & 0xFFu);
    UBYTE affine_y_tile = (UBYTE)((fx_pixel_pos_y >> 12) & 0xFFu);
    UBYTE affine_x_sub_tile = (UBYTE)((fx_pixel_pos_x >> 9) & 0x07u);
    UBYTE affine_y_sub_tile = (UBYTE)((fx_pixel_pos_y >> 9) & 0x07u);
    UBYTE affine_map_size = (UBYTE)(2u << (fx_map_size << 1));
    ULONG affine_tile_base = (ULONG)fx_tiledata_base_address << 9;
    ULONG affine_map_base = (ULONG)fx_map_base_address << 9;

    if (fx_addr1_mode != FX_MODE_AFFINE)
        return;

    if (!fx_apply_clip)
    {
        affine_x_tile &= (UBYTE)(affine_map_size - 1u);
        affine_y_tile &= (UBYTE)(affine_map_size - 1u);
    }

    if (affine_x_tile >= affine_map_size || affine_y_tile >= affine_map_size)
    {
        address = affine_tile_base +
                  ((ULONG)affine_y_sub_tile << (3 - fx_4bit_mode)) +
                  ((ULONG)affine_x_sub_tile >> fx_4bit_mode);
        if (fx_4bit_mode)
            vera_fx_set_addr_nibble(1, affine_x_sub_tile & 1u);
    }
    else
    {
        UBYTE affine_tile_idx;

        address = affine_map_base + (ULONG)affine_y_tile * (ULONG)affine_map_size + (ULONG)affine_x_tile;
        affine_tile_idx = vera_vram[address & 0x1FFFFu];
        address = affine_tile_base + ((ULONG)affine_tile_idx << (6 - fx_4bit_mode));
        address += ((ULONG)affine_y_sub_tile << (3 - fx_4bit_mode)) +
                   ((ULONG)affine_x_sub_tile >> fx_4bit_mode);
        if (fx_4bit_mode)
            vera_fx_set_addr_nibble(1, affine_x_sub_tile & 1u);
    }

    vera_set_full_addr(1, address & 0x1FFFFu);
    vera_refresh_prefetch(1);
}

static void vera_fx_accumulate_step(void)
{
    int32_t m_result = (int16_t)((vera_fx_cache_get_byte(1) << 8) | vera_fx_cache_get_byte(0)) *
                       (int16_t)((vera_fx_cache_get_byte(3) << 8) | vera_fx_cache_get_byte(2));
    if (fx_add_or_sub)
        fx_mult_accumulator -= m_result;
    else
        fx_mult_accumulator += m_result;
}

static void vera_fx_2bit_poke(UBYTE value)
{
    UBYTE cache = vera_fx_cache_get_byte(fx_cache_byte_index);
    ULONG address = VERA_FULL_ADDR(1);
    UBYTE current = vera_rddata[1];
    UBYTE result = current;

    switch (value >> 6)
    {
    case 0x00:
        result = (UBYTE)((cache & 0xC0u) | (current & 0x3Fu));
        break;
    case 0x01:
        result = (UBYTE)((cache & 0x30u) | (current & 0xCFu));
        break;
    case 0x02:
        result = (UBYTE)((cache & 0x0Cu) | (current & 0xF3u));
        break;
    default:
        result = (UBYTE)((cache & 0x03u) | (current & 0xFCu));
        break;
    }

    vera_vram[address & 0x1FFFFu] = result;
    vera_rddata[1] = result;
    fx_2bit_poke_mode = FALSE;
}

/* Value returned by the real VERA (48.0.1 HDL, top.v rddata mux) for any
 * DCSEL-muxed register ($09-$0C) that has no read path, DCSEL 63 included:
 * 'V', major, minor, build = 'V', 48, 0, 1.  The FX registers are
 * write-only, so their reads return these bytes too.  (47.0.2 returned
 * 'V', 47, 0, 0: no minor/build.) */
static UBYTE vera_version_byte_for_offset(int offset)
{
    switch (offset)
    {
    case 0x09: return (UBYTE)'V';
    case 0x0A: return (UBYTE)VERA_VERSION_MAJOR;
    case 0x0B: return (UBYTE)VERA_VERSION_MINOR;
    default:   return (UBYTE)VERA_VERSION_PATCH;
    }
}

static void vera_sd_clear_response(void)
{
    vera_sd_response = NULL;
    vera_sd_response_length = 0;
    vera_sd_response_counter = 0;
}

static void vera_sd_reset_protocol(void)
{
    vera_sd_rxbuf_idx = 0;
    vera_sd_lba = 0;
    vera_sd_last_cmd = 0;
    vera_sd_is_acmd = FALSE;
    vera_sd_is_idle = TRUE;
    vera_sd_is_initialized = FALSE;
    vera_sd_ongoing_multiblock_read = FALSE;
    vera_sd_ongoing_multiblock_write = FALSE;
    vera_sd_selected = FALSE;
    vera_sd_clear_response();
}

static void vera_sd_set_response_bytes(const UBYTE *bytes, int length)
{
    vera_sd_response = bytes;
    vera_sd_response_length = length;
    vera_sd_response_counter = 0;
}

static void vera_sd_set_response_r1(void)
{
    static UBYTE response[1];

    response[0] = (UBYTE)(vera_sd_is_idle ? 0x01u : 0x00u);
    vera_sd_set_response_bytes(response, 1);
}

static void vera_sd_set_response_r2(void)
{
    static const UBYTE not_ready[2] = { 0x1Fu, 0xFFu };
    static const UBYTE ready[2]     = { 0x00u, 0x00u };

    if (vera_sd_is_initialized)
        vera_sd_set_response_bytes(ready, 2);
    else
        vera_sd_set_response_bytes(not_ready, 2);
}

static void vera_sd_set_response_r3(void)
{
    static const UBYTE response[4] = { 0xC0u, 0xFFu, 0x80u, 0x00u };

    vera_sd_set_response_bytes(response, 4);
}

static void vera_sd_set_response_r7(void)
{
    static const UBYTE response[5] = { 0x01u, 0x00u, 0x00u, 0x01u, 0xAAu };

    vera_sd_set_response_bytes(response, 5);
}

/* the CRC-16 (CCITT, init 0) a card sends after every data block: real cards
   send it even with CRC checking off in SPI mode */
static UWORD vera_sd_crc16(const UBYTE *p, int n)
{
    UWORD crc = 0;
    int b;

    while (n--)
    {
        crc ^= (UWORD)(*p++ << 8);
        for (b = 0; b < 8; b++)
            crc = (crc & 0x8000u) ? (UWORD)((crc << 1) ^ 0x1021u) : (UWORD)(crc << 1);
    }
    return crc;
}

static void vera_sd_set_response_csd(void)
{
    static UBYTE response[23] = {
        0xFFu, 0xFFu, 0x00u, 0xFFu, 0xFEu,
        0x40u, 0x0Eu, 0x00u, 0x32u, 0x5Bu, 0x59u,
        0x00u, 0x00u, 0x00u, 0x00u, 0x7Fu, 0x80u,
        0x0Au, 0x40u, 0x00u, 0x01u,
        0x00u, 0x00u                    /* data CRC-16, filled in below */
    };
    uint64_t c_size = 0;
    UWORD crc;

    if (verax16_sdcard_size >= (off_t)(512u * 1024u))
        c_size = ((uint64_t)verax16_sdcard_size >> 19) - 1u;

    response[12] = (UBYTE)((response[12] & 0xC0u) | ((c_size >> 16) & 0x3Fu));
    response[13] = (UBYTE)((c_size >> 8) & 0xFFu);
    response[14] = (UBYTE)(c_size & 0xFFu);
    crc = vera_sd_crc16(response + 5, 16);
    response[21] = (UBYTE)(crc >> 8);
    response[22] = (UBYTE)(crc & 0xFFu);
    vera_sd_set_response_bytes(response, (int)sizeof(response));
}

static int vera_sd_seek_lba(ULONG lba)
{
    off_t offset = (off_t)lba * 512;

    if (verax16_sdcard_file == NULL)
        return FALSE;
    if (offset < 0 || offset >= verax16_sdcard_size)
        return FALSE;
    return fseeko(verax16_sdcard_file, offset, SEEK_SET) == 0;
}

static int vera_sd_load_block(UBYTE *dest)
{
    size_t bytes_read;

    dest[0] = 0xFEu;
    if (!vera_sd_seek_lba(vera_sd_lba))
    {
        dest[0] = 0x08u;
        return 1;
    }

    bytes_read = fread(dest + 1, 1, 512, verax16_sdcard_file);
    if (bytes_read != 512u)
    {
        VERAX16_LOG(2, "VeraX16: short SD read at LBA %lu", (unsigned long)vera_sd_lba);
        memset(dest + 1 + bytes_read, 0xFF, 512u - bytes_read);
    }
    {
        UWORD crc = vera_sd_crc16(dest + 1, 512);

        dest[513] = (UBYTE)(crc >> 8);
        dest[514] = (UBYTE)(crc & 0xFFu);
    }
    return 515;
}

static void vera_sd_store_block(const UBYTE *src)
{
    size_t bytes_written;

    if (!verax16_sdcard_writable)
        return;
    if (!vera_sd_seek_lba(vera_sd_lba))
        return;

    bytes_written = fwrite(src, 1, 512, verax16_sdcard_file);
    if (bytes_written != 512u)
        VERAX16_LOG(2, "VeraX16: short SD write at LBA %lu", (unsigned long)vera_sd_lba);
    fflush(verax16_sdcard_file);
}

static void vera_sd_select(int selected)
{
    vera_sd_selected = selected;
    vera_sd_rxbuf_idx = 0;
    if (!selected)
    {
        vera_sd_ongoing_multiblock_read = FALSE;
        vera_sd_ongoing_multiblock_write = FALSE;
        vera_sd_clear_response();
    }
}

static UBYTE vera_sd_handle_command(UBYTE cmd, const UBYTE *packet)
{
    static UBYTE read_block_response[516];
    static UBYTE write_error_response[2];
    ULONG arg = ((ULONG)packet[1] << 24) | ((ULONG)packet[2] << 16) |
                ((ULONG)packet[3] << 8) | (ULONG)packet[4];
    int response_length;

    vera_sd_last_cmd = cmd;

    switch (cmd)
    {
    case VERA_SD_CMD0:
        vera_sd_is_idle = TRUE;
        vera_sd_set_response_r1();
        break;
    case VERA_SD_CMD8:
        vera_sd_set_response_r7();
        break;
    case VERA_SD_CMD9:
        vera_sd_set_response_csd();
        break;
    case VERA_SD_ACMD41:
        vera_sd_is_idle = FALSE;
        vera_sd_is_initialized = TRUE;
        vera_sd_set_response_r1();
        break;
    case VERA_SD_CMD12:
        vera_sd_ongoing_multiblock_read = FALSE;
        vera_sd_set_response_r1();
        break;
    case VERA_SD_CMD13:
    case VERA_SD_ACMD13:
        vera_sd_set_response_r2();
        break;
    case VERA_SD_CMD16:
        vera_sd_set_response_r1();
        break;
    case VERA_SD_CMD18:
        vera_sd_ongoing_multiblock_read = TRUE;
        /* fall through */
    case VERA_SD_CMD17:
        vera_sd_lba = arg;
        read_block_response[0] = 0x00u;
        response_length = 1 + vera_sd_load_block(&read_block_response[1]);
        if (response_length == 2)
            vera_sd_ongoing_multiblock_read = FALSE;
        vera_sd_set_response_bytes(read_block_response, response_length);
        break;
    case VERA_SD_CMD25:
    case VERA_SD_CMD24:
        vera_sd_lba = arg;
        vera_sd_ongoing_multiblock_write = (cmd == VERA_SD_CMD25);
        if ((off_t)vera_sd_lba * 512 >= verax16_sdcard_size)
        {
            write_error_response[0] = 0x00u;
            write_error_response[1] = 0x08u;
            vera_sd_set_response_bytes(write_error_response, 2);
        }
        else
        {
            vera_sd_set_response_r1();
        }
        break;
    case VERA_SD_CMD55:
        vera_sd_is_acmd = TRUE;
        vera_sd_set_response_r1();
        break;
    case VERA_SD_CMD58:
        vera_sd_set_response_r3();
        break;
    default:
        vera_sd_set_response_r1();
        break;
    }

    return 0xFFu;
}

static UBYTE vera_sd_handle(UBYTE inbyte)
{
    UBYTE outbyte = 0xFFu;

    if (!vera_sd_selected || verax16_sdcard_file == NULL)
        return 0xFFu;

    /* CMD25 stop tran token: a stuff byte, then the card is busy for a while */
    if (vera_sd_rxbuf_idx == 0 && inbyte == 0xFDu && vera_sd_ongoing_multiblock_write)
    {
        static const UBYTE stop_busy[9] = { 0xFFu, 0, 0, 0, 0, 0, 0, 0, 0 };

        vera_sd_ongoing_multiblock_write = FALSE;
        vera_sd_set_response_bytes(stop_busy, (int)sizeof(stop_busy));
        return 0xFFu;
    }

    if (vera_sd_rxbuf_idx == 0 && inbyte == 0xFFu)
    {
        if (vera_sd_response != NULL)
        {
            outbyte = vera_sd_response[vera_sd_response_counter++];
            if (vera_sd_response_counter >= vera_sd_response_length)
            {
                if (vera_sd_ongoing_multiblock_read)
                {
                    static UBYTE read_multiblock_response[515];
                    int response_length;

                    vera_sd_lba++;
                    response_length = vera_sd_load_block(read_multiblock_response);
                    if (response_length == 1)
                        vera_sd_ongoing_multiblock_read = FALSE;
                    vera_sd_set_response_bytes(read_multiblock_response, response_length);
                }
                else
                {
                    vera_sd_clear_response();
                }
            }
        }
        return outbyte;
    }

    vera_sd_rxbuf[vera_sd_rxbuf_idx++] = inbyte;

    if ((vera_sd_rxbuf[0] & 0xC0u) == 0x40u && vera_sd_rxbuf_idx == 6)
    {
        UBYTE cmd = vera_sd_rxbuf[0] & 0x3Fu;

        vera_sd_rxbuf_idx = 0;
        if (vera_sd_is_acmd)
        {
            cmd |= 0x80u;
            vera_sd_is_acmd = FALSE;
        }
        return vera_sd_handle_command(cmd, vera_sd_rxbuf);
    }

    if (vera_sd_rxbuf_idx == 515)
    {
        vera_sd_rxbuf_idx = 0;
        if ((vera_sd_last_cmd == VERA_SD_CMD24 && vera_sd_rxbuf[0] == 0xFEu) ||
            (vera_sd_ongoing_multiblock_write && vera_sd_rxbuf[0] == 0xFCu))
        {
            /* data response token, then busy ($00) while the card programs the block */
            static const UBYTE data_response_ok[9] = { 0x05u, 0, 0, 0, 0, 0, 0, 0, 0 };
            static const UBYTE data_response_fail[9] = { 0x0Du, 0, 0, 0, 0, 0, 0, 0, 0 };

            if (verax16_sdcard_writable && vera_sd_seek_lba(vera_sd_lba))
            {
                vera_sd_store_block(vera_sd_rxbuf + 1);
                vera_sd_set_response_bytes(data_response_ok, (int)sizeof(data_response_ok));
            }
            else
            {
                vera_sd_set_response_bytes(data_response_fail, (int)sizeof(data_response_fail));
            }
            if (vera_sd_ongoing_multiblock_write)
                vera_sd_lba++;
        }
    }

    return outbyte;
}

static int vera_sdcard_attach(void)
{
    off_t size;

    if (verax16_sdcard_filename[0] == '\0')
        return TRUE;
    if (verax16_sdcard_file != NULL)
        return TRUE;

    verax16_sdcard_file = fopen(verax16_sdcard_filename, "rb+");
    verax16_sdcard_writable = TRUE;
    if (verax16_sdcard_file == NULL)
    {
        verax16_sdcard_file = fopen(verax16_sdcard_filename, "rb");
        verax16_sdcard_writable = FALSE;
    }
    if (verax16_sdcard_file == NULL)
    {
        VERAX16_LOG(0, "VeraX16: WARNING - cannot open SD image %s", verax16_sdcard_filename);
        return FALSE;
    }

    if (fseeko(verax16_sdcard_file, 0, SEEK_END) != 0)
    {
        fclose(verax16_sdcard_file);
        verax16_sdcard_file = NULL;
        verax16_sdcard_writable = FALSE;
        VERAX16_LOG(0, "VeraX16: WARNING - cannot size SD image %s", verax16_sdcard_filename);
        return FALSE;
    }

    size = ftello(verax16_sdcard_file);
    if (size < 0)
    {
        fclose(verax16_sdcard_file);
        verax16_sdcard_file = NULL;
        verax16_sdcard_writable = FALSE;
        VERAX16_LOG(0, "VeraX16: WARNING - invalid SD image size for %s", verax16_sdcard_filename);
        return FALSE;
    }

    verax16_sdcard_size = size;
    if (fseeko(verax16_sdcard_file, 0, SEEK_SET) != 0)
        VERAX16_LOG(0, "VeraX16: WARNING - cannot rewind SD image %s", verax16_sdcard_filename);

    vera_sd_reset_protocol();
    VERAX16_LOG(1, "VeraX16: SD image attached from %s (%s, %lu bytes)",
              verax16_sdcard_filename,
              verax16_sdcard_writable ? "read-write" : "read-only",
              (unsigned long)verax16_sdcard_size);
    return TRUE;
}

static void vera_sdcard_detach(void)
{
    if (verax16_sdcard_file != NULL)
    {
        fclose(verax16_sdcard_file);
        verax16_sdcard_file = NULL;
    }
    verax16_sdcard_size = 0;
    verax16_sdcard_writable = FALSE;
    vera_sd_reset_protocol();
}

/* SPI: spictrl.v of VERA 48.0.1, clock by clock on the 25 MHz VERA clock, brought
 * up to the CPU's current cycle at every SPI register access.  A byte is 8 bits x
 * 2 SCK edges: SCK toggles every clock (16 clocks per byte, 0.64 us) or, with
 * SLOW, every 32 clocks of a free-running 5-bit divider (512 clocks, 20.48 us).
 * MISO is sampled on the rising edge, MOSI shifts on the falling edge, BUSY = bit
 * counter != 0, SPI_DATA reads the receive shift register (a read during a
 * transfer sees the bits so far), a transfer requested while busy is ignored, and
 * the clock runs whether or not the card is selected (MISO then reads 1s).  The SD
 * card answers a whole byte at the start of each transfer. */
static void vera_pcm_sync(void);

/* VERA time: 25 MHz clocks since power-on, from the host CPU's cycle counter
   (vera_host_cpu_clock(), vera_host_cpu_hz()), the remainder carried */
static unsigned long long vera_time_now = 0;
static unsigned int vera_time_last_cpu = 0;
static unsigned long long vera_time_frac = 0;

static void vera_time_sync(void)
{
    unsigned int now = vera_host_cpu_clock();
    unsigned int d = now - vera_time_last_cpu;
    unsigned long long den = vera_host_cpu_hz();
    unsigned long long num;

    vera_time_last_cpu = now;
    if (den == 0u)
        return;
    num = (unsigned long long)d * 25000000ull + vera_time_frac;  /* 25 MHz */
    vera_time_frac = num % den;
    vera_time_now += num / den;
}

static void vera_spi_clock(unsigned int n)
{
    while (n && vera_spi_bitcnt)
    {
        if (!(vera_spi_ctrl & 0x02u) || vera_spi_div == 31u)
        {
            if (vera_spi_sck)
            {
                vera_spi_tx = (UBYTE)(vera_spi_tx << 1);    /* falling edge */
                vera_spi_bitcnt--;
            }
            else
            {
                vera_spi_data = (UBYTE)((vera_spi_data << 1) |  /* rising edge */
                                        ((vera_spi_miso >> (vera_spi_bitcnt - 1u)) & 1u));
            }
            vera_spi_sck = !vera_spi_sck;
        }
        vera_spi_div = (UBYTE)((vera_spi_div + 1u) & 31u);
        n--;
    }
    vera_spi_div = (UBYTE)((vera_spi_div + n) & 31u);  /* idle: only the divider runs */
    vera_spi_busy = vera_spi_bitcnt != 0u;
}

static void vera_spi_sync(void)
{
    unsigned long long d;

    vera_time_sync();
    d = vera_time_now - vera_spi_done;
    vera_spi_done = vera_time_now;
    vera_spi_clock(d > 1000000u ? 1000000u : (unsigned int)d);  /* idle: more than a byte needs */
}

static void vera_spi_begin_transfer(UBYTE byte)
{
    if (vera_spi_bitcnt)
        return;                         /* txstart is ignored while busy */
    vera_spi_tx = byte;
    vera_spi_bitcnt = 8u;
    vera_spi_busy = TRUE;
    vera_spi_miso = vera_spi_ss ? vera_sd_handle(byte) : 0xFFu;
}

/* the level of IRQ_N last given to the host */
static int vera_irq_out = 0;

static void vera_update_irq(void)
{
    /* IRQ_N is level-sensitive: asserted while (ISR & IEN) != 0 */
    int now = (vera_isr & vera_ien & 0x0Fu) != 0;

    if (now != vera_irq_out) {
        vera_irq_out = now;
        vera_host_set_irq(vera_irq_out);
    }
}

static void vera_audio_update_aflow(void)
{
    if (MONO_BOARD)                     /* no audio FIFO: bit 3 of ISR is the blitter's / the engine's */
    {
        vera_update_irq();
        return;
    }
    if (vera_pcm_fifo_count < (VERA_AUDIO_FIFO_SIZE / 4u))
        vera_isr |= VERA_AUDIO_AFLOW_MASK;
    else
        vera_isr &= ~VERA_AUDIO_AFLOW_MASK;
    vera_update_irq();
}

/* ------------------------------------------------------------------ */
/* VEBRA: the blit-0.1 bitstream                                        */
/* ------------------------------------------------------------------ */

#define VEBRA_VERSION_MAJOR 0u          /* DCSEL 63: 'V', 0, 1, 2 (top.v VERSION_*) */
#define VEBRA_VERSION_MINOR 1u
#define VEBRA_VERSION_BUILD 2u
#define VEBRA_BLIT_IFACE    1u          /* DCSEL 61: interface, capabilities, registers */
#define VEBRA_BLIT_CAPS     0x7Fu       /* blitter, pattern, copy, IRQ, desktop, list, line */
#define VEBRA_BLIT_NREGS    VEBRA_BLT_NREGS

static VEBRA_BLT_t vebra_blt;
static int vebra_dc_video_written = FALSE;     /* the CPU has written DC_VIDEO since power-on */

/* the RAM of the blitter: the word at waddr, and the byte lanes of a write */
static uint32_t vebra_ram_read32(void *ctx, uint32_t waddr)
{
    ULONG a = ((ULONG)waddr << 2) & 0x1FFFCu;

    (void)ctx;
    if (a >= VEBRA_TOP_BASE)
        return (uint32_t)vebra_top[a - VEBRA_TOP_BASE] |
               (uint32_t)vebra_top[a - VEBRA_TOP_BASE + 1] << 8 |
               (uint32_t)vebra_top[a - VEBRA_TOP_BASE + 2] << 16 |
               (uint32_t)vebra_top[a - VEBRA_TOP_BASE + 3] << 24;
    return (uint32_t)vera_vram[a] | (uint32_t)vera_vram[a + 1] << 8 |
           (uint32_t)vera_vram[a + 2] << 16 | (uint32_t)vera_vram[a + 3] << 24;
}

static void vebra_ram_write(void *ctx, uint32_t waddr, unsigned lanes, uint8_t data)
{
    ULONG a = ((ULONG)waddr << 2) & 0x1FFFCu;
    unsigned i;

    (void)ctx;
    if (a >= VEBRA_TOP_BASE)            /* under the palette and the sprite attributes: not the picture */
    {
        for (i = 0; i < 4; i++)
            if (lanes & (1u << i))
                vebra_top[a - VEBRA_TOP_BASE + i] = data;
        return;
    }
    if (VERA_VIDEO_VramWrite(a, a + 3u))        /* the picture changes: the renderer is told first */
        vera_video_version++;
    for (i = 0; i < 4; i++)
        if (lanes & (1u << i))
            vera_vram[a + i] = data;
}

/* The desktop is painted: layer 0 and the VGA output on, unless the CPU set DC_VIDEO itself. */
static void vebra_boot_finished(void)
{
    if (vebra_dc_video_written)
        return;
    vera_dc[0][0] = (UBYTE)((vera_dc[0][0] & 0x6Cu) | 0x10u | 0x01u);
    vera_video_version++;
}

/* Bring the blitter up to the time of the VERA clock (25 MHz, from the CPU cycles). */
static void vebra_sync(void)
{
    unsigned ev;

    vera_time_sync();
    ev = VEBRA_BLT_Run(&vebra_blt, vera_time_now);
    if (ev & VEBRA_BLT_EV_BOOT)
        vebra_boot_finished();
    if (ev & VEBRA_BLT_EV_DONE)         /* blit done: ISR / IEN bit 3 */
    {
        vera_isr |= 0x08u;
        vera_update_irq();
    }
}

/* FPGA power-on: the registers of the blitter, and the desktop starts */
static void vebra_power_on(void)
{
    VEBRA_BLT_mem_t mem;

    mem.ctx = NULL;
    mem.read32 = vebra_ram_read32;
    mem.write = vebra_ram_write;
    memset(vebra_top, 0, sizeof(vebra_top));
    vebra_dc_video_written = FALSE;
    vera_time_sync();
    VEBRA_BLT_Init(&vebra_blt, &mem, vera_time_now);
}

/* Reads of $09-$0C by DCSEL and of the blitter window; returns FALSE for what is as in the
 * VeraX16.  The FX registers do not exist: DCSEL 2 has FX_CTRL (three bits) and the release, every
 * other DCSEL not listed reads the release 'V', major, minor, build (top.v). */
static int vebra_read_reg(int offset, int no_side_effects, UBYTE *out)
{
    int dcsel = (vera_ctrl >> 1) & 0x3F;

    if (offset >= 0x09 && offset <= 0x0C)
    {
        switch (dcsel)
        {
        case 0x00:
        case 0x01:
            *out = vera_dc[dcsel][offset - 0x09];
            return TRUE;
        case 0x02:
            if (offset == 0x09)
            {
                *out = (UBYTE)((fx_transparency_enabled << 7) | (fx_16bit_hop << 3) | (fx_4bit_mode << 2));
                return TRUE;
            }
            break;
        case 0x3E:                      /* the family: 'B', 'L', 'I', 'T' */
            *out = (UBYTE)"BLIT"[offset - 0x09];
            return TRUE;
        case 0x3D:                      /* the blitter: interface, capabilities, registers, 0 */
            *out = (offset == 0x09) ? VEBRA_BLIT_IFACE :
                   (offset == 0x0A) ? VEBRA_BLIT_CAPS :
                   (offset == 0x0B) ? VEBRA_BLIT_NREGS : 0x00u;
            return TRUE;
        default:
            break;
        }
        *out = (offset == 0x09) ? (UBYTE)'V' :
               (offset == 0x0A) ? (UBYTE)VEBRA_VERSION_MAJOR :
               (offset == 0x0B) ? (UBYTE)VEBRA_VERSION_MINOR : (UBYTE)VEBRA_VERSION_BUILD;
        return TRUE;
    }
    if (offset >= 0x1B && offset <= 0x1D)
    {
        uint8_t saved = vebra_blt.idx;

        *out = VEBRA_BLT_Read(&vebra_blt, (unsigned)offset);
        if (no_side_effects)            /* a debugger read does not step the index */
            vebra_blt.idx = saved;
        return TRUE;
    }
    return FALSE;
}

/* Writes of $09-$0C by DCSEL, of the layers and of the blitter window */
static int vebra_write_reg(int offset, UBYTE byte, int dcsel)
{
    if (offset >= 0x09 && offset <= 0x0C)
    {
        switch (dcsel)
        {
        case 0x00:
            if (offset == 0x09)
            {
                vera_dc[0][0] = byte & 0x73u;           /* sprites, layers 1 and 0, output mode */
                vebra_dc_video_written = TRUE;
            }
            else
                vera_dc[0][offset - 0x09] = byte;
            break;
        case 0x01:
            vera_dc[1][offset - 0x09] = byte;
            break;
        case 0x02:
            if (offset == 0x09)                         /* FX_CTRL: transparent writes, 16-bit hop, 4-bit mode */
            {
                fx_transparency_enabled = (byte >> 7) & 1;
                fx_16bit_hop = (byte >> 3) & 1;
                fx_4bit_mode = (byte >> 2) & 1;
            }
            break;
        default:
            break;                                      /* no other register exists */
        }
        return TRUE;
    }
    if (offset >= 0x0D && offset <= 0x1A)
    {
        UBYTE *layer = offset >= 0x14 ? vera_l1 : vera_l0;
        int r = (offset >= 0x14 ? offset - 0x14 : offset - 0x0D);

        layer[r] = (r == 4 || r == 6) ? (UBYTE)(byte & 0x0Fu) : byte;   /* the high bits of the scrolls */
        return TRUE;
    }
    if (offset >= 0x1B && offset <= 0x1D)
    {
        VEBRA_BLT_Write(&vebra_blt, (unsigned)offset, byte);
        return TRUE;
    }
    return FALSE;
}

/* One 25 MHz clock for everything (top.v: clk = clk25). VGA (DC_VIDEO
 * output mode 0, 1, video_vga.v): 800 clocks x 525 lines, 59.52 Hz. NTSC
 * composite / S-Video (mode 2, 3, video_composite.v): 1588 clocks per line,
 * a field of 262.5 lines (59.97 Hz), 263 in 240p (DC_VIDEO bit 3, 59.86
 * Hz); composer.v counts its lines by 2 from the field parity, so the
 * line of the field is the scanline / 2. */
#define VERA_SCANLINES_PER_FRAME 525u
#define VERA_LINE_RATE_X100 3125000u            /* VGA: 25 MHz / 800, x100 */
#define VERA_NTSC_LINE_RATE_X100 1574307u       /* 25 MHz / 1588, x100 */
#define VERA_COMPOSITE() ((vera_dc[0][0] & 0x02u) != 0)

/* host line rate (x100): the calls of vera_core_host_line() per second */
static unsigned int atari_line_rate_x100(void)
{
    return vera_host_line_rate_x100;
}
#define VERA_SCANLINE_CLAMP_START 512u
#define VERA_SCANLINE_CLAMP_VALUE 0x01FFu
#define VERA_MIDLINE_X_SCALE 256
#define VERA_MIDLINE_DATA_STEP_8BPP (1 * VERA_MIDLINE_X_SCALE)
#define VERA_MIDLINE_DATA_STEP_4BPP (1 * VERA_MIDLINE_X_SCALE)
#define VERA_MIDLINE_LAYER_STEP (9 * VERA_MIDLINE_X_SCALE)
#define VERA_MIDLINE_DC_STEP (12 * VERA_MIDLINE_X_SCALE)
#define VERA_MIDLINE_FX_STEP (1 * VERA_MIDLINE_X_SCALE)

/* composer.v: SCANLINE is y_counter_r, the line being RENDERED (shown + 1, + 2
   interlaced), 9 bits (0 while line 511 is shown), pegged at 511 from line 512 on */
static UWORD vera_scanline_read_value(void)
{
    if (vera_scanline_raw >= VERA_SCANLINE_CLAMP_START)
        return VERA_SCANLINE_CLAMP_VALUE;
    return (UWORD)((vera_scanline_raw + (VERA_COMPOSITE() ? 2u : 1u)) & 0x1FFu);
}

/* ------------------------------------------------------------------ */
/* VERAQD: the qd-0.1 bitstream                                         */
/* ------------------------------------------------------------------ */

static VERAQD_t veraqd;

/* the RAM of the engine and of its blitter is the whole VRAM (no palette, no sprite RAM) */
static uint32_t veraqd_ram_read32(void *ctx, uint32_t waddr)
{
    ULONG a = ((ULONG)waddr << 2) & 0x1FFFCu;

    (void)ctx;
    return (uint32_t)vera_vram[a] | (uint32_t)vera_vram[a + 1] << 8 |
           (uint32_t)vera_vram[a + 2] << 16 | (uint32_t)vera_vram[a + 3] << 24;
}

static void veraqd_ram_write(void *ctx, uint32_t waddr, unsigned lanes, uint8_t data)
{
    ULONG a = ((ULONG)waddr << 2) & 0x1FFFCu;
    unsigned i;

    (void)ctx;
    for (i = 0; i < 4; i++)
        if (lanes & (1u << i))
            vera_vram[a + i] = data;
}

/* The firmware of the QDE: the one built in, or the hex file of tools/qdasm.py (-veraqd-fw / VERAQD_FW) */
static void veraqd_load_firmware(void)
{
    unsigned i;

    for (i = 0; i < VERAQD_PM_SIZE; i++)
        veraqd_pm[i] = veraqd_fw[i];
    if (veraqd_fw_filename[0] != '\0')
    {
        FILE *f = fopen(veraqd_fw_filename, "r");
        unsigned v, n = 0;
        uint16_t tmp[VERAQD_PM_SIZE];

        memset(tmp, 0, sizeof(tmp));
        if (f != NULL)
        {
            while (n < VERAQD_PM_SIZE && fscanf(f, "%x", &v) == 1)
                tmp[n++] = (uint16_t)v;
            fclose(f);
        }
        if (n >= 16)
        {
            memcpy(veraqd_pm, tmp, sizeof(veraqd_pm));
            VERAX16_LOG(1, "VERAQD: firmware loaded from %s (%u words)", veraqd_fw_filename, n);
        }
        else
        {
            fprintf(stderr, "VERAQD: WARNING - cannot read the firmware '%s': using the built-in one\n",
                    veraqd_fw_filename);
        }
    }
}

/* the engine and its blitter up to the time of the VERA clock (25 MHz, from the CPU cycles) */
static void veraqd_sync(void)
{
    unsigned ev;

    vera_time_sync();
    veraqd.scan = vera_scanline_read_value();
    ev = VERAQD_Run(&veraqd, vera_time_now);
    if (ev & VERAQD_EV_VCTL)            /* OUT VCTL: the video output mode of DC_VIDEO */
    {
        vera_dc[0][0] = (UBYTE)(veraqd.vctl & 0x03);
        veraqd.vctl_we = 0;
        vera_video_version++;
    }
    if (ev & VERAQD_EV_IRQ)             /* the engine became idle (or ran OUT IRQ): ISR / IEN bit 3 */
    {
        vera_isr |= 0x08u;
        vera_update_irq();
    }
}

/* FPGA power-on: the engine starts at 0 and paints the gray desktop */
static void veraqd_power_on(void)
{
    VEBRA_BLT_mem_t mem;

    mem.ctx = NULL;
    mem.read32 = veraqd_ram_read32;
    mem.write = veraqd_ram_write;
    vera_time_sync();
    VERAQD_Init(&veraqd, &mem, veraqd_pm, vera_time_now, 0);
}

/* Reads of $09-$0C by DCSEL, and of $0D-$1D (the engine); returns FALSE for what is as in the VeraX16
 * (top.v of the bitstream decodes $09-$0C by DCSEL 0, 2, 61, 62 and the rest reads the release). */
static int veraqd_read_reg(int offset, int no_side_effects, UBYTE *out)
{
    int dcsel = (vera_ctrl >> 1) & 0x3F;

    if (offset >= 0x09 && offset <= 0x0C)
    {
        int col = offset - 0x09;

        if (dcsel == 0x00 && col == 0)
            *out = (UBYTE)(vera_dc[0][0] & 0x03u);              /* the video output mode only */
        else
        if (dcsel == 0x02 && col == 0)
            *out = (UBYTE)((fx_transparency_enabled << 7) | (fx_16bit_hop << 3) | (fx_4bit_mode << 2));
        else
        if (dcsel == 0x3E)                                      /* the family: 'Q', 'D', 'R', 'W' */
            *out = (UBYTE)"QDRW"[col];
        else
        if (dcsel == 0x3D)                                      /* the engine: interface, capabilities, 0, 0 */
            *out = (col == 0) ? (UBYTE)VERAQD_IFACE : (col == 1) ? (UBYTE)VERAQD_CAPS : 0x00u;
        else
            *out = (col == 0) ? (UBYTE)'V' : (col == 1) ? (UBYTE)VERAQD_VERSION_MAJOR :
                   (col == 2) ? (UBYTE)VERAQD_VERSION_MINOR : (UBYTE)VERAQD_VERSION_BUILD;
        return TRUE;
    }
    if (offset == 0x07)
    {
        *out = (UBYTE)(vera_isr & 0x0Bu);                       /* QDE, LINE, VSYNC: no AFLOW, no collisions */
        return TRUE;
    }
    if (offset >= 0x0D && offset <= 0x1D)
    {
        *out = (offset == 0x1A) ? 0x00u : VERAQD_Read(&veraqd, (unsigned)offset, no_side_effects);
        return TRUE;
    }
    return FALSE;
}

/* Writes of $09-$0C, and $0D-$1D (the engine) */
static int veraqd_write_reg(int offset, UBYTE byte, int dcsel)
{
    if (offset >= 0x09 && offset <= 0x0C)
    {
        if (dcsel == 0x00 && offset == 0x09)                    /* DC_VIDEO: the video output mode */
        {
            vera_dc[0][0] = (UBYTE)(byte & 0x03u);
            vera_video_version++;
        }
        else
        if (dcsel == 0x02 && offset == 0x09)                    /* FX_CTRL: transparent writes, 16-bit hop, 4-bit mode */
        {
            fx_transparency_enabled = (byte >> 7) & 1;
            fx_16bit_hop = (byte >> 3) & 1;
            fx_4bit_mode = (byte >> 2) & 1;
        }
        return TRUE;                                            /* no other register exists */
    }
    if (offset >= 0x0D && offset <= 0x1D)
    {
        if (offset != 0x1A)
            VERAQD_Write(&veraqd, (unsigned)offset, byte);
        vera_video_version++;                                   /* the cursor, the colours: the picture */
        return TRUE;
    }
    return FALSE;
}

static int vera_midline_write_cost(int offset, int dcsel)
{
    if (offset == 0x03 || offset == 0x04)
    {
        if (fx_addr1_mode == FX_MODE_LINE_DRAW ||
            fx_addr1_mode == FX_MODE_POLY_FILL ||
            fx_addr1_mode == FX_MODE_AFFINE ||
            fx_cache_write_enabled || fx_cache_fill_enabled)
            return VERA_MIDLINE_FX_STEP;
        return fx_4bit_mode ? VERA_MIDLINE_DATA_STEP_4BPP : VERA_MIDLINE_DATA_STEP_8BPP;
    }

    if (offset >= 0x09 && offset <= 0x0C)
        return (dcsel >= 0x02 && dcsel <= 0x06) ? VERA_MIDLINE_FX_STEP : VERA_MIDLINE_DC_STEP;
    if (offset >= 0x0D && offset <= 0x1A)
        return VERA_MIDLINE_LAYER_STEP;

    return VERA_MIDLINE_DATA_STEP_8BPP;
}

/* The real VERA renders layers and sprites into a double line buffer one
 * line ahead, so register and VRAM writes made during a line take effect
 * from the next line: the line-start render already covers them.  Only what
 * is read at pixel output time shows up mid-line: the palette, the border
 * colour, DC_VIDEO (output mode, layer/sprite enables), DC_HSCALE (the
 * composer scales while reading the line buffer, frac_x_incr in composer.v)
 * and the horizontal active window.  Those are the only writes that
 * re-render the line tail. */
#define VERA_MIDLINE_NONE    0
#define VERA_MIDLINE_RECOLOR 1   /* palette/border: redo colour lookup only */
#define VERA_MIDLINE_FULL    2   /* output mode/enables/window: re-render tail */

static int vera_midline_affects_video(int offset, int dcsel)
{
    if (offset == 0x09)
        return (dcsel == 0x00 || dcsel == 0x01) ? VERA_MIDLINE_FULL : VERA_MIDLINE_NONE;  /* DC_VIDEO, DC_HSTART */
    if (offset == 0x0A)
        return (dcsel == 0x00 || dcsel == 0x01) ? VERA_MIDLINE_FULL : VERA_MIDLINE_NONE;  /* DC_HSCALE, DC_HSTOP */
    if (offset == 0x0C)
        return (dcsel == 0x00) ? VERA_MIDLINE_RECOLOR : VERA_MIDLINE_NONE;                /* DC_BORDER */
    return VERA_MIDLINE_NONE;
}

/* TRUE if a VRAM write at addr lands in the palette ($1FA00-$1FBFF).
 * FX cache writes cover addr & $1FFFC .. +3, which stays inside the same
 * 512-byte block. */
static int vera_midline_palette_hit(ULONG addr)
{
    return (((addr & 0x1FFFFu) >> 9) == 0xFDu) ? VERA_MIDLINE_RECOLOR : VERA_MIDLINE_NONE;
}

static void vera_midline_sync_cursor(void)
{
    int base_x_fp;

    if (vera_host_line_rate_x100 == 0)
        return;

    base_x_fp = (int)(((unsigned long)vera_scanline_accum * 640u * VERA_MIDLINE_X_SCALE) /
                      atari_line_rate_x100());
    if (base_x_fp < 0)
        base_x_fp = 0;
    if (base_x_fp > 640 * VERA_MIDLINE_X_SCALE)
        base_x_fp = 640 * VERA_MIDLINE_X_SCALE;
    if (vera_midline_x_fp < base_x_fp)
        vera_midline_x_fp = base_x_fp;
}

static void vera_midline_rerender_tail(int offset, int dcsel, int mode)
{
    int cost;
    int x;

    if (vera_scanline_raw >= 480u)
        return;

    vera_midline_sync_cursor();

    if (vera_midline_x_fp < 0)
        vera_midline_x_fp = 0;
    if (vera_midline_x_fp > 640 * VERA_MIDLINE_X_SCALE)
        vera_midline_x_fp = 640 * VERA_MIDLINE_X_SCALE;

    x = (vera_midline_x_fp + (VERA_MIDLINE_X_SCALE / 2)) / VERA_MIDLINE_X_SCALE;
    if (x < 0)
        x = 0;
    if (x > 640)
        x = 640;

    if (mode == VERA_MIDLINE_FULL)
        VERA_VIDEO_Midline(vera_scanline_raw, (UWORD)x);
    else
        VERA_VIDEO_Recolor(vera_scanline_raw, (UWORD)x);

    cost = vera_midline_write_cost(offset, dcsel);
    vera_midline_x_fp += cost;
    if (vera_midline_x_fp > 640 * VERA_MIDLINE_X_SCALE)
        vera_midline_x_fp = 640 * VERA_MIDLINE_X_SCALE;
}

static void vera_maybe_trigger_line_irq(void)
{
    if (vera_scanline_raw > 0x01FFu)
        return;

    /* composer.v: interlaced = video_output_mode[1] (DC_VIDEO bit 1) */
    if (!MONO_BOARD && (vera_dc[0][0] & 0x02u) != 0)
    {
        if ((vera_scanline_raw >> 1) == (vera_irqline >> 1))
            vera_isr |= 0x02u;
    }
    else
    if (vera_scanline_raw == vera_irqline)
    {
        vera_isr |= 0x02u;
    }
}

static UBYTE vera_compute_sprite_line_collisions(UWORD py)
{
    /* sprite_renderer.v: the collision is checked on every opaque pixel (x < 640)
       of a sprite with a mask, but a sprite's mask goes into the line buffer only
       where its pixel is written (opaque and above what is there), and only the
       pixels the 798-clock render time reaches are drawn at all */
    UBYTE sprite_line_mask[640u];
    UBYTE sprite_line_z[640u];
    UBYTE draw_n[128];
    UBYTE collisions = 0;
    ULONG i;
    int line_y;

    if (py >= 480u)
        return 0;
    if ((vera_dc[0][0] & 0x40u) == 0 || vera_dc[0][2] == 0)
        return 0;
    /* no enabled sprite with a collision mask: nothing can collide (most
       programs), skip the per-pixel pass */
    for (i = 0; i < 128u; i++)
    {
        UBYTE attr6 = vera_vram[0x1FC06u + i * 8u];
        if ((attr6 & 0xF0u) != 0u && (attr6 & 0x0Cu) != 0u)
            break;
    }
    if (i == 128u)
        return 0;
    /* sprites live in the scaled layer coordinates (as vera_video.c) */
    line_y = VERA_VIDEO_SourceLine((int)py);    /* composer.v counter */

    memset(sprite_line_mask, 0, sizeof(sprite_line_mask));
    memset(sprite_line_z, 0, sizeof(sprite_line_z));
    VERA_VIDEO_SpriteDrawCounts(vera_vram, line_y, draw_n);
    for (i = 0; i < 128u; i++)
    {
        ULONG base = 0x1FC00u + i * 8u;
        UBYTE attr0 = vera_vram[base];
        UBYTE attr1 = vera_vram[base + 1u];
        int x = (int)vera_vram[base + 2u] | (((int)vera_vram[base + 3u] & 0x03) << 8);
        int y = (int)vera_vram[base + 4u] | (((int)vera_vram[base + 5u] & 0x03) << 8);
        UBYTE attr6 = vera_vram[base + 6u];
        UBYTE attr7 = vera_vram[base + 7u];
        UBYTE coll_mask = attr6 & 0xF0u;
        int z_depth = (attr6 >> 2) & 0x03;
        int width_log2 = ((attr7 >> 4) & 0x03) + 3;
        int height_log2 = (attr7 >> 6) + 3;
        int width = 1 << width_log2;
        int height = 1 << height_log2;
        int hflip = attr6 & 0x01;
        int vflip = (attr6 >> 1) & 0x01;
        int color_mode = (attr1 >> 7) & 0x01;
        ULONG sprite_addr = ((ULONG)attr0 << 5) | ((ULONG)(attr1 & 0x0Fu) << 13);
        int sy;
        int eff_sy;
        ULONG row_addr;
        int sx;

        if (z_depth == 0)
            continue;
        if (x >= 0x400 - width) x -= 0x400;
        if (y >= 0x400 - height) y -= 0x400;
        if (line_y < y || line_y >= y + height)
            continue;
        if (x >= 640 || x + width <= 0)
            continue;

        sy = line_y - y;
        eff_sy = vflip ? (height - 1 - sy) : sy;
        row_addr = sprite_addr + ((ULONG)eff_sy << (width_log2 - (1 - color_mode)));

        for (sx = 0; sx < width; sx++)
        {
            int px = x + sx;
            int eff_sx;
            UBYTE color_idx;
            ULONG pixel_addr;

            if (sx >= draw_n[i])
                break;                           /* render time over */
            if (px < 0 || px >= 640)
                continue;

            eff_sx = hflip ? (width - 1 - sx) : sx;
            if (color_mode == 0)
            {
                UBYTE packed;

                pixel_addr = row_addr + ((ULONG)eff_sx >> 1);
                packed = vera_vram[pixel_addr & 0x1FFFFu];
                color_idx = (eff_sx & 1) ? (packed & 0x0Fu) : (packed >> 4);
            }
            else
            {
                pixel_addr = row_addr + (ULONG)eff_sx;
                color_idx = vera_vram[pixel_addr & 0x1FFFFu];
            }

            if (color_idx == 0u)
                continue;

            if (coll_mask != 0u)
                collisions |= sprite_line_mask[px] & coll_mask;
            if (z_depth > sprite_line_z[px])     /* render_pixel: written */
            {
                sprite_line_z[px] = (UBYTE)z_depth;
                sprite_line_mask[px] |= coll_mask;
            }
        }
    }

    return collisions;
}

static void vera_update_isr_and_coll(int vsync)
{
    if (vsync)
    {
        if (vera_sprite_frame_collisions != 0u)
            vera_isr |= 0x04u;
        vera_isr = (vera_isr & 0x0Fu) | vera_sprite_frame_collisions;
        vera_sprite_frame_collisions = 0u;
        vera_isr |= 0x01u;
    }
}

static void vera_advance_scanline_once(void)
{
    int vsync;

    vera_pcm_sync();                    /* AFLOW (and its IRQ) without register accesses */

    if (vera_scanline_raw < 480u)
        vera_sprite_frame_collisions |= vera_compute_sprite_line_collisions(vera_scanline_raw);

    if (VERA_COMPOSITE())
    {
        /* the fields alternate 263 and 262 lines (262.5), 263 in 240p; the
         * VSYNC IRQ and the picture come at the end of every field */
        unsigned int lines = (vera_dc[0][0] & 0x08u) ? 263u : 262u + vera_current_field;

        vsync = (vera_scanline_raw >> 1) + 1u >= lines;
        if (vsync)
        {
            vera_current_field ^= 1u;
            vera_scanline_raw = vera_current_field;
        }
        else
        {
            vera_scanline_raw += 2u;
        }
    }
    else
    {
        if (vera_scanline_raw + 1u >= VERA_SCANLINES_PER_FRAME)
        {
            vera_scanline_raw = 0;
            vera_current_field ^= 1u;
        }
        else
        {
            vera_scanline_raw++;
        }
        vsync = vera_scanline_raw == 480u;
    }

    vera_update_isr_and_coll(vsync);
    vera_maybe_trigger_line_irq();
    vera_update_irq();
    vera_midline_x_fp = 0;
    VERA_VIDEO_Scanline(vera_scanline_raw);
    if (vsync)
        VERA_VIDEO_Frame();
}

static void vera_audio_reset_state(void)
{
    int i;

    vera_pcm_fifo_read = 0;
    vera_pcm_fifo_write = 0;
    vera_pcm_fifo_count = 0;
    vera_pcm_current_left = 0;
    vera_pcm_current_right = 0;
    vera_pcm_current_valid = FALSE;
    memset(vera_pcm_fifo, 0, sizeof(vera_pcm_fifo));
    vera_time_sync();
    vera_pcm_done = vera_time_now;
    vera_pcm_acc = 0;
    vera_pcm_ring_wr = vera_pcm_ring_cnt = 0;
    vera_pcm_out_phase = 0.0;
    vera_pcm_out_left = vera_pcm_out_right = 0;

    memset(vera_psg_state, 0, sizeof(vera_psg_state));
    for (i = 0; i < VERA_PSG_VOICE_COUNT; i++)
        vera_psg_state[i].noiseval = 0;
    vera_psg_noise_state = 1;
    vera_psg_phase = 0.0;
    vera_psg_last_left = 0;
    vera_psg_last_right = 0;
}

static int vera_pcm_read_byte(UBYTE *byte)
{
    if (vera_pcm_fifo_count == 0u)
        return FALSE;

    *byte = vera_pcm_fifo[vera_pcm_fifo_read];
    vera_pcm_fifo_read = (vera_pcm_fifo_read + 1u) & VERA_AUDIO_FIFO_MASK;
    vera_pcm_fifo_count--;
    vera_audio_update_aflow();
    return TRUE;
}

static void vera_pcm_reset_fifo(void)
{
    vera_pcm_fifo_read = 0;
    vera_pcm_fifo_write = 0;
    vera_pcm_fifo_count = 0;
    vera_pcm_current_left = 0;
    vera_pcm_current_right = 0;
    vera_pcm_current_valid = FALSE;
    memset(vera_pcm_fifo, 0, sizeof(vera_pcm_fifo));
    vera_audio_update_aflow();
}

static UBYTE vera_audio_ctrl_read(void)
{
    UBYTE ctrl = vera_audio_ctrl & 0x3Fu;

    if (vera_pcm_fifo_count == 0u)
        ctrl |= 0x40u;
    if (vera_pcm_fifo_count >= VERA_AUDIO_FIFO_CAPACITY)
        ctrl |= 0x80u;
    return ctrl;
}

static void vera_audio_ctrl_write(UBYTE byte)
{
    int old_format = vera_audio_ctrl & 0x30u;

    /* top.v: bit 7 = FIFO reset; bit 6 (restart/loop) does not exist */
    if (byte & 0x80u)
        vera_pcm_reset_fifo();

    vera_audio_ctrl = byte & 0x3Fu;
    if ((old_format ^ vera_audio_ctrl) & 0x30u)
        vera_pcm_current_valid = FALSE;
}

static void vera_audio_data_write(UBYTE byte)
{
    if (vera_pcm_fifo_count >= VERA_AUDIO_FIFO_CAPACITY)
        return;

    vera_pcm_fifo[vera_pcm_fifo_write] = byte;
    vera_pcm_fifo_write = (vera_pcm_fifo_write + 1u) & VERA_AUDIO_FIFO_MASK;
    vera_pcm_fifo_count++;
    vera_audio_update_aflow();
}

static int vera_pcm_load_current_sample(void)
{
    UBYTE raw[4];

    if (vera_audio_ctrl & 0x20u)
    {
        if (vera_audio_ctrl & 0x10u)
        {
            if (vera_pcm_fifo_count < 4u)
            {
                if (vera_pcm_fifo_count < 4u)
                {
                    vera_pcm_fifo_count = 0;
                    vera_pcm_fifo_read = vera_pcm_fifo_write;
                    vera_audio_update_aflow();
                    return FALSE;
                }
            }
            if (!vera_pcm_read_byte(&raw[0]) || !vera_pcm_read_byte(&raw[1]) ||
                !vera_pcm_read_byte(&raw[2]) || !vera_pcm_read_byte(&raw[3]))
                return FALSE;
            vera_pcm_current_left = (int)(SWORD)((UWORD)raw[0] | ((UWORD)raw[1] << 8));
            vera_pcm_current_right = (int)(SWORD)((UWORD)raw[2] | ((UWORD)raw[3] << 8));
        }
        else
        {
            SWORD mono;
            if (vera_pcm_fifo_count < 2u)
            {
                if (vera_pcm_fifo_count < 2u)
                {
                    vera_pcm_fifo_count = 0;
                    vera_pcm_fifo_read = vera_pcm_fifo_write;
                    vera_audio_update_aflow();
                    return FALSE;
                }
            }
            if (!vera_pcm_read_byte(&raw[0]) || !vera_pcm_read_byte(&raw[1]))
                return FALSE;
            mono = (SWORD)((UWORD)raw[0] | ((UWORD)raw[1] << 8));
            vera_pcm_current_left = (int)mono;
            vera_pcm_current_right = (int)mono;
        }
    }
    else
    {
        if (vera_audio_ctrl & 0x10u)
        {
            if (vera_pcm_fifo_count < 2u)
            {
                if (vera_pcm_fifo_count < 2u)
                {
                    vera_pcm_fifo_count = 0;
                    vera_pcm_fifo_read = vera_pcm_fifo_write;
                    vera_audio_update_aflow();
                    return FALSE;
                }
            }
            if (!vera_pcm_read_byte(&raw[0]) || !vera_pcm_read_byte(&raw[1]))
                return FALSE;
            vera_pcm_current_left = (int)(SWORD)((UWORD)raw[0] << 8);
            vera_pcm_current_right = (int)(SWORD)((UWORD)raw[1] << 8);
        }
        else
        {
            int mono;
            if (vera_pcm_fifo_count < 1u)
            {
                if (vera_pcm_fifo_count < 1u)
                    return FALSE;
            }
            if (!vera_pcm_read_byte(&raw[0]))
                return FALSE;
            mono = (int)(SWORD)((UWORD)raw[0] << 8);
            vera_pcm_current_left = mono;
            vera_pcm_current_right = mono;
        }
    }


    vera_pcm_current_valid = TRUE;
    return TRUE;
}

/* one DAC sample (pcm.v): the rate accumulator steps by AUDIO_RATE as written; a
   carry into bit 7 fetches the next sample from the FIFO; with the FIFO empty the
   output is 0 */
static void vera_pcm_dac_tick(void)
{
    UBYTE old = vera_pcm_acc;
    UBYTE volume = vera_pcm_volume_lut[vera_audio_ctrl & 0x0Fu];
    int *out = vera_pcm_ring[vera_pcm_ring_wr];

    vera_pcm_acc = (UBYTE)(vera_pcm_acc + vera_audio_rate_raw);
    if (((old ^ vera_pcm_acc) & 0x80u) && !vera_pcm_load_current_sample())
    {
        vera_pcm_current_left = 0;
        vera_pcm_current_right = 0;
    }
    if (vera_pcm_fifo_count == 0u)
    {
        out[0] = out[1] = 0;
    }
    else
    {
        out[0] = (int)(((double)((long)vera_pcm_current_left * (long)volume) / 64.0) * VERA_PCM_MIX_SCALE);
        out[1] = (int)(((double)((long)vera_pcm_current_right * (long)volume) / 64.0) * VERA_PCM_MIX_SCALE);
    }
    vera_pcm_ring_wr = (vera_pcm_ring_wr + 1u) % VERA_PCM_RING;
    if (vera_pcm_ring_cnt < VERA_PCM_RING)
        vera_pcm_ring_cnt++;            /* else the oldest is overwritten */
}

static void vera_pcm_sync(void)
{
    if (vebra_mode)                     /* no audio: this is where the blitter catches up with the time */
    {
        vebra_sync();
        return;
    }
    if (veraqd_mode)                    /* no audio: this is where the engine catches up with the time */
    {
        veraqd_sync();
        return;
    }
    vera_time_sync();
    if (vera_time_now - vera_pcm_done > 512ull * 100000u)
        vera_pcm_done = vera_time_now - 512ull * 100000u;   /* at most ~2 s at once */
    while (vera_time_now - vera_pcm_done >= 512u)
    {
        vera_pcm_done += 512u;
        vera_pcm_dac_tick();
    }
}

/* the mixer's PCM: the DAC-rate samples VERA time made, at the host rate */
static void vera_pcm_mix_sample(int *left, int *right)
{
    vera_pcm_out_phase += VERA_DAC_RATE / (double)vera_host_playback_freq;
    while (vera_pcm_out_phase >= 1.0 && vera_pcm_ring_cnt > 0u)
    {
        unsigned int rd = (vera_pcm_ring_wr + VERA_PCM_RING - vera_pcm_ring_cnt) % VERA_PCM_RING;

        vera_pcm_out_phase -= 1.0;
        vera_pcm_out_left = vera_pcm_ring[rd][0];
        vera_pcm_out_right = vera_pcm_ring[rd][1];
        vera_pcm_ring_cnt--;
    }
    if (vera_pcm_out_phase >= 1.0)
        vera_pcm_out_phase = 1.0;       /* ahead of VERA time: hold the last one */
    *left = vera_pcm_out_left;
    *right = vera_pcm_out_right;
}

/* Soft reset: registers to defaults, VRAM contents preserved */
static void vera_chip_reset(const char *caller)
{
    vera_video_version++;
    VERAX16_LOG(1, "VeraX16: VERA chip soft-reset called by: %s", caller);
    memset(vera_addr_l, 0, sizeof(vera_addr_l));
    memset(vera_addr_m, 0, sizeof(vera_addr_m));
    memset(vera_addr_h, 0, sizeof(vera_addr_h));
    memset(vera_rddata, 0, sizeof(vera_rddata));
    vera_ctrl     = 0;
    vera_ien      = 0;
    vera_isr      = 0;
    vera_irqline  = 0;
    vera_scanline_raw = 0;
    vera_current_field = 0;
    vera_scanline_accum = 0;
    vera_midline_x_fp = 0;
    vera_sprite_frame_collisions = 0;

    /* DC defaults */
    memset(vera_dc, 0, sizeof(vera_dc));
    vera_dc[0][0] = MONO_BOARD ? 0x00 : 0x08;   /* DC_VIDEO: line_interlace_mode resets to 1 (top.v); VEBRA: video off until the desktop is painted */
    vera_dc[0][1] = 128;    /* DC_HSCALE = 128 (1:1) */
    vera_dc[0][2] = 128;    /* DC_VSCALE = 128 (1:1) */
    /* DC secondary defaults (DCSEL=1 bank) */
    vera_dc[1][1] = 160;    /* DC_HSTOP  = 160 (640 / 4) */
    vera_dc[1][3] = 240;    /* DC_VSTOP  = 240 (480 / 2) */

    /* FX state reset */
    fx_pixel_pos_x = 256;
    fx_pixel_pos_y = 256;
    fx_pixel_incr_x = 0;
    fx_pixel_incr_y = 0;
    fx_pixel_incr_x_times_32 = FALSE;
    fx_pixel_incr_y_times_32 = FALSE;
    fx_addr1_mode = 0;
    fx_4bit_mode = FALSE;
    fx_16bit_hop = FALSE;
    fx_transparency_enabled = FALSE;
    fx_cache_write_enabled = FALSE;
    fx_cache_fill_enabled = FALSE;
    fx_one_byte_cache_cycling = FALSE;
    fx_tiledata_base_address = 0;
    fx_map_base_address = 0;
    fx_map_size = 0;
    fx_apply_clip = FALSE;
    fx_2bit_polygon_pixels = FALSE;
    ib_cache32 = 0;
    fx_cache_byte_index = 0;
    fx_cache_nibble_index = 0;
    fx_cache_increment_mode = 0;
    fx_mult_enabled = FALSE;
    fx_add_or_sub = 0;
    fx_accumulate = FALSE;
    fx_mult_accumulator = 0;

    memset(vera_l0, 0, sizeof(vera_l0));
    memset(vera_l1, 0, sizeof(vera_l1));
    if (vebra_mode)
    {
        vera_l0[0] = 0x04;              /* layer 0: bitmap, 1 bpp (top.v) */
        vera_l0[2] = 0x01;              /* tile base 0, 640 pixels wide */
    }

    vera_audio_ctrl = 0;
    vera_audio_rate = 0;
    vera_audio_rate_raw = 0;
    vera_audio_reset_state();
    vera_spi_data   = 0x00;             /* rx_shift_r resets to 0 */
    vera_spi_ctrl   = 0;
    vera_spi_tx     = 0x00;
    vera_spi_ss     = FALSE;
    vera_spi_busy   = FALSE;
    vera_spi_autotx = FALSE;
    vera_spi_miso   = 0xFF;
    vera_spi_bitcnt = 0;
    vera_spi_div    = 0;
    vera_spi_sck    = FALSE;
    vera_time_sync();
    vera_spi_done   = vera_time_now;
    vera_sd_reset_protocol();

    VERA_VIDEO_Reset();
    vera_refresh_prefetch(0);
    vera_refresh_prefetch(1);
    VERA_VIDEO_Scanline(0);
    /* AFLOW is a live signal (FIFO < 1/4): empty FIFO after reset -> 1 */
    vera_audio_update_aflow();

    VERAX16_LOG(1, "VeraX16: VERA chip soft-reset");
}

/* Dead-bus window after FPGA (re)configuration, in host lines.
 * The iCE40 reloads its bitstream from flash (~100 ms); during that time
 * the VERA does not drive the data bus and ignores writes. */
#define VERA_CONFIG_DEAD_MS 100u
static unsigned int vera_dead_lines = 0;

/* The power-on configuration time is the host's (vera_core_power_on); a
 * reconfigure triggered by CTRL bit 7 always uses VERA_CONFIG_DEAD_MS. */

static void vera_start_config_delay(unsigned int ms)
{
    unsigned int lines_per_sec = vera_host_line_rate_x100 / 100u;
    vera_dead_lines = (lines_per_sec * ms) / 1000u;
}

/* Hardware power-on / FPGA reconfigure (CTRL bit 7): everything is lost,
 * VRAM included, palette is reloaded from the bitstream defaults. */
static void vera_power_on(const char *caller, unsigned int config_ms)
{
    memset(vera_vram, 0, sizeof(vera_vram));

    /* Pre-load the standard Commander X16 default palette.
     * Format: byte0 = GGGGBBBB, byte1 = 0000RRRR  (12-bit colour). */
    {
        static const UWORD default_palette[256] = {
            0x000,0xfff,0x800,0xafe,0xc4c,0x0c5,0x00a,0xee7,0xd85,0x640,0xf77,0x333,0x777,0xaf6,0x08f,0xbbb,
            0x000,0x111,0x222,0x333,0x444,0x555,0x666,0x777,0x888,0x999,0xaaa,0xbbb,0xccc,0xddd,0xeee,0xfff,
            0x211,0x433,0x644,0x866,0xa88,0xc99,0xfbb,0x211,0x422,0x633,0x844,0xa55,0xc66,0xf77,0x200,0x411,
            0x611,0x822,0xa22,0xc33,0xf33,0x200,0x400,0x600,0x800,0xa00,0xc00,0xf00,0x221,0x443,0x664,0x886,
            0xaa8,0xcc9,0xfeb,0x211,0x432,0x653,0x874,0xa95,0xcb6,0xfd7,0x210,0x431,0x651,0x862,0xa82,0xca3,
            0xfc3,0x210,0x430,0x640,0x860,0xa80,0xc90,0xfb0,0x121,0x343,0x564,0x786,0x9a8,0xbc9,0xdfb,0x121,
            0x342,0x463,0x684,0x8a5,0x9c6,0xbf7,0x120,0x241,0x461,0x582,0x6a2,0x8c3,0x9f3,0x120,0x240,0x360,
            0x480,0x5a0,0x6c0,0x7f0,0x121,0x343,0x465,0x686,0x8a8,0x9ca,0xbfc,0x121,0x242,0x364,0x485,0x5a6,
            0x6c8,0x7f9,0x020,0x141,0x162,0x283,0x2a4,0x3c5,0x3f6,0x020,0x041,0x061,0x082,0x0a2,0x0c3,0x0f3,
            0x122,0x344,0x466,0x688,0x8aa,0x9cc,0xbff,0x122,0x244,0x366,0x488,0x5aa,0x6cc,0x7ff,0x022,0x144,
            0x166,0x288,0x2aa,0x3cc,0x3ff,0x022,0x044,0x066,0x088,0x0aa,0x0cc,0x0ff,0x112,0x334,0x456,0x668,
            0x88a,0x9ac,0xbcf,0x112,0x224,0x346,0x458,0x56a,0x68c,0x79f,0x002,0x114,0x126,0x238,0x24a,0x35c,
            0x36f,0x002,0x014,0x016,0x028,0x02a,0x03c,0x03f,0x112,0x334,0x546,0x768,0x98a,0xb9c,0xdbf,0x112,
            0x324,0x436,0x648,0x85a,0x96c,0xb7f,0x102,0x214,0x416,0x528,0x62a,0x83c,0x93f,0x102,0x204,0x306,
            0x408,0x50a,0x60c,0x70f,0x212,0x434,0x646,0x868,0xa8a,0xc9c,0xfbe,0x211,0x423,0x635,0x847,0xa59,
            0xc6b,0xf7d,0x201,0x413,0x615,0x826,0xa28,0xc3a,0xf3c,0x201,0x403,0x604,0x806,0xa08,0xc09,0xf0b
        };
        unsigned int i;

        for (i = 0; i < 256u; i++)
        {
            UWORD entry = default_palette[i];
            vera_vram[0x1FA00u + i * 2u] = (UBYTE)(entry & 0xFFu);
            vera_vram[0x1FA00u + i * 2u + 1u] = (UBYTE)(entry >> 8);
        }
    }

    if (veraqd_mode)
        memset(vera_vram, 0, sizeof(vera_vram));        /* no palette RAM: the whole VRAM is the engine's */
    vera_chip_reset(caller);
    if (vebra_mode)
        vebra_power_on();
    if (veraqd_mode)
    {
        veraqd_load_firmware();
        veraqd_power_on();
    }
    vera_start_config_delay(config_ms);

    /* a new chip: IRQ_N released, whatever the host did with the line */
    vera_irq_out = 0;
    vera_host_set_irq(0);
}

static UBYTE vera_ien_read(void)
{
    return (UBYTE)(((vera_irqline >> 8) & 0x01u) << 7) |
           (UBYTE)(((vera_scanline_read_value() >> 8) & 0x01u) << 6) |
           (vera_ien & 0x0Fu);
}

static UBYTE vera_isr_read(void)
{
    return vera_isr;
}

static UBYTE vera_dc_video_read(void)
{
    return (UBYTE)((vera_current_field << 7) | (vera_dc[0][0] & 0x7Fu));
}

static UBYTE vera_spi_ctrl_read(void)
{
    /* HDL: {busy, 4'b0, autotx, slow, select} */
    vera_spi_sync();
    return (UBYTE)((vera_spi_busy ? 0x80u : 0x00u) |
                   (vera_spi_autotx ? 0x04u : 0x00u) |
                   (vera_spi_ctrl & 0x02u) |
                   (vera_spi_ss ? 0x01u : 0x00u));
}

/* ------------------------------------------------------------------ */
/* VERA register read/write                                             */
/* ------------------------------------------------------------------ */

static UBYTE vera_read_reg(int offset, int no_side_effects)
{
    int addrsel = vera_ctrl & 0x01;
    int dcsel   = (vera_ctrl >> 1) & 0x3F;

    if (vebra_mode)
    {
        UBYTE value;

        vebra_sync();                   /* the blitter up to now: BUSY, ISR bit 3, the RAM */
        if (vebra_read_reg(offset, no_side_effects, &value))
            return value;
    }
    if (veraqd_mode)
    {
        UBYTE value;

        veraqd_sync();                  /* the engine up to now: BUSY, the answers, ISR bit 3, the RAM */
        if (veraqd_read_reg(offset, no_side_effects, &value))
            return value;
    }
    if (offset == 0x07 || (offset >= 0x1B && offset <= 0x1D))
        vera_pcm_sync();                /* ISR AFLOW, FIFO status as of now */

    switch (offset)
    {
    case 0x00:
        return vera_addr_l[addrsel];
    case 0x01:
        return vera_addr_m[addrsel];
    case 0x02:
        return vera_addr_h[addrsel];
    case 0x03:  /* DATA0 — VRAM read through port 0 */
        {
            UBYTE value = vera_rddata[0];
            if (!no_side_effects)
            {
                int addr_nibble = vera_fx_addr_nibble(0);
                vera_advance(0);
                vera_refresh_prefetch(0);
                vera_fx_cache_fill_push(value, addr_nibble);
                if (fx_addr1_mode == FX_MODE_POLY_FILL)
                {
                    fx_pixel_pos_x += (int32_t)fx_pixel_incr_x << (fx_pixel_incr_x_times_32 ? 5 : 0);
                    fx_pixel_pos_y += (int32_t)fx_pixel_incr_y << (fx_pixel_incr_y_times_32 ? 5 : 0);
                    if (fx_one_byte_cache_cycling && !fx_cache_fill_enabled)
                    {
                        if (fx_cache_increment_mode)
                            fx_cache_byte_index = (fx_cache_byte_index & 0x02u) | ((fx_cache_byte_index + 1u) & 0x01u);
                        else
                            fx_cache_byte_index = (fx_cache_byte_index + 1u) & 0x03u;
                    }
                }
            }
            return value;
        }
    case 0x04:  /* DATA1 — VRAM read through port 1 */
        {
            UBYTE value = vera_rddata[1];
            if (!no_side_effects)
            {
                int addr_nibble = vera_fx_addr_nibble(1);
                if (fx_addr1_mode == FX_MODE_AFFINE)
                {
                    fx_pixel_pos_x += (int32_t)fx_pixel_incr_x << (fx_pixel_incr_x_times_32 ? 5 : 0);
                    fx_pixel_pos_y += (int32_t)fx_pixel_incr_y << (fx_pixel_incr_y_times_32 ? 5 : 0);
                    vera_fx_affine_prefetch();
                }
                else
                if (fx_addr1_mode == FX_MODE_POLY_FILL)
                {
                    fx_pixel_pos_x += (int32_t)fx_pixel_incr_x << (fx_pixel_incr_x_times_32 ? 5 : 0);
                    fx_pixel_pos_y += (int32_t)fx_pixel_incr_y << (fx_pixel_incr_y_times_32 ? 5 : 0);
                    if (fx_4bit_mode)
                    {
                        vera_set_full_addr(1, (VERA_FULL_ADDR(0) + ((ULONG)(fx_pixel_pos_x >> 10) & 0x1FFFFu)) & 0x1FFFFu);
                        vera_fx_set_addr_nibble(1, (fx_pixel_pos_x >> 9) & 1);
                    }
                    else
                    {
                        vera_set_full_addr(1, (VERA_FULL_ADDR(0) + ((ULONG)(fx_pixel_pos_x >> 9) & 0x1FFFFu)) & 0x1FFFFu);
                    }
                    vera_refresh_prefetch(1);
                }
                else
                {
                    vera_advance(1);
                    vera_refresh_prefetch(1);
                }
                vera_fx_cache_fill_push(value, addr_nibble);
            }
            return value;
        }
    case 0x05:  /* CTRL — RESET bit always reads 0 */
        return vera_ctrl & 0x7Fu;
    case 0x06:
        return vera_ien_read();
    case 0x07:
        return vera_isr_read();
    case 0x08:
        return (UBYTE)(vera_scanline_read_value() & 0xFFu);
    default:
        /* DCSEL-muxed: offsets 0x09-0x0C */
        if (offset >= 0x09 && offset <= 0x0C)
        {
            switch (dcsel)
            {
            case 0x00:
                if (offset == 0x09)
                    return vera_dc_video_read();
                return vera_dc[0][offset - 0x09];
            case 0x01:
                return vera_dc[1][offset - 0x09];
            case 0x02:
                /* FX_CTRL */
                if (offset == 0x09)
                    return (UBYTE)((fx_transparency_enabled << 7) |
                                   (fx_cache_write_enabled << 6) |
                                   (fx_cache_fill_enabled << 5) |
                                   (fx_one_byte_cache_cycling << 4) |
                                   (fx_16bit_hop << 3) |
                                   (fx_4bit_mode << 2) |
                                   (fx_addr1_mode & 0x03u));
                /* FX_TILEBASE/MAPBASE/MULT are write-only on hardware */
                return vera_version_byte_for_offset(offset);
            case 0x03:    /* FX_X/Y_INCR: write-only */
            case 0x04:    /* FX_X/Y_POS : write-only */
                return vera_version_byte_for_offset(offset);
            case 0x05:
                /* FX_X/Y_POS_S — subpixel fraction bytes (bits[-1:-8]), at pos bits[8:1] */
                if (offset == 0x09 || offset == 0x0A)
                    return vera_version_byte_for_offset(offset);   /* POS_S write-only */
                if (offset == 0x0B)
                {
                    /* FX_POLY_FILL_L */
                    uint16_t flen = (uint16_t)((fx_pixel_pos_y >> 9) - (fx_pixel_pos_x >> 9)) & 0x3FF;
                    int overflow = (flen >> 8) == 3;
                    int poly_fill_2bit = (fx_addr1_mode == FX_MODE_POLY_FILL) && fx_4bit_mode && fx_2bit_polygon_pixels;
                    UBYTE res = 0;
                    if (poly_fill_2bit && (fx_pixel_pos_x & 0x100)) res |= 0x01;
                    if (!overflow && (flen & 0x01)) res |= 0x02;
                    if (!overflow && (flen & 0x02)) res |= 0x04;
                    if (!overflow && (flen & 0x04)) res |= 0x08;
                    if (!overflow)
                    {
                        if (!fx_4bit_mode && (flen & 0x08))
                            res |= 0x10;
                        else
                        if (fx_4bit_mode && (fx_pixel_pos_x & 0x800))
                            res |= 0x10;
                    }
                    if (!overflow && (fx_pixel_pos_x & 0x200)) res |= 0x20;
                    if (!overflow && (fx_pixel_pos_x & 0x400)) res |= 0x40;
                    if ((!fx_4bit_mode && flen > 15) ||
                        (!poly_fill_2bit && fx_4bit_mode && flen > 7) ||
                        (poly_fill_2bit && (fx_pixel_pos_y & 0x100))) res |= 0x80;
                    return res;
                }
                if (offset == 0x0C)
                {
                    /* FX_POLY_FILL_H */
                    uint16_t flen = (uint16_t)((fx_pixel_pos_y >> 9) - (fx_pixel_pos_x >> 9)) & 0x3FF;
                    return (UBYTE)((flen >> 3) << 1);
                }
                return vera_version_byte_for_offset(offset);
            case 0x06:
                /* Reading FX_ACCUM_RESET ($D109) resets the accumulator (side effect).
                 * Reading FX_ACCUM ($D10A) triggers an accumulate step (side effect).
                 * Reads return the hardware identity bytes (cache is write-only). */
                if (offset == 0x09)
                {
                    if (!no_side_effects)
                        fx_mult_accumulator = 0;
                    return vera_version_byte_for_offset(offset);
                }
                if (offset == 0x0A)
                {
                    if (!no_side_effects)
                        vera_fx_accumulate_step();
                    return vera_version_byte_for_offset(offset);
                }
                /* cache bytes are write-only */
                return vera_version_byte_for_offset(offset);
            case 0x3F:
                return vera_version_byte_for_offset(offset);
            }
            return vera_version_byte_for_offset(offset);
        }
        /* Layer 0 fixed: offsets 0x0D-0x13 */
        if (offset >= 0x0D && offset <= 0x13)
            return vera_l0[offset - 0x0D];
        /* Layer 1 fixed: offsets 0x14-0x1A */
        if (offset >= 0x14 && offset <= 0x1A)
            return vera_l1[offset - 0x14];
        if (offset == 0x1B) return vera_audio_ctrl_read();
        if (offset == 0x1C) return vera_audio_rate_raw;
        if (offset == 0x1D) return 0x00;    /* AUDIO_DATA write-only */
        if (offset == 0x1E)
        {
            UBYTE value;

            vera_spi_sync();
            value = vera_spi_data;
            if (!no_side_effects && vera_spi_autotx)   /* auto-tx: select not needed */
                vera_spi_begin_transfer(0xFFu);
            return value;
        }
        if (offset == 0x1F) return vera_spi_ctrl_read();
        return 0xFF;
    }
}

/* TRUE if a register write can change the picture: a new version re-renders
 * every line.  Not the PSG voice registers ($1F9C0-$1F9FF, a music player
 * writes them every frame) nor the FX registers ($09-$0C with DCSEL >= 2).
 * A VRAM data write is TRUE only for tile data, palette and sprites; a write
 * to a map or bitmap row marks just the lines that show it (vera_video.c). */
static int vera_write_changes_picture(int offset)
{
    if (offset == 0x03 || offset == 0x04)
    {
        int port = (offset == 0x04 ||
                    (fx_2bit_poke_mode && fx_addr1_mode != FX_MODE_NORMAL)) ? 1 : 0;
        ULONG addr = VERA_FULL_ADDR(port);

        if (!MONO_BOARD && (addr & ~0x3Fu) == VERA_PSG_REG_BASE)
            return FALSE;
        /* FX writes reach at most the aligned 32-bit word (cache write) */
        addr &= 0x1FFFCu;
        return VERA_VIDEO_VramWrite(addr, addr + 3u);
    }
    if (offset >= 0x09 && offset <= 0x0C)
        return ((vera_ctrl >> 1) & 0x3F) < 2;
    return offset >= 0x0D && offset <= 0x1A;
}

static void vera_write_reg(int offset, UBYTE byte)
{
    if (vebra_mode)
        vebra_sync();                   /* the blitter up to now, with the old registers */
    if (veraqd_mode)
        veraqd_sync();                  /* the engine up to now, with the old registers */
    if (offset >= 0x1B && offset <= 0x1D)
        vera_pcm_sync();                /* the audio up to now, with the old settings */
    if (vera_write_changes_picture(offset))
        vera_video_version++;
    int addrsel = vera_ctrl & 0x01;
    int dcsel   = (vera_ctrl >> 1) & 0x3F;
    int rerender_midline = VERA_MIDLINE_NONE;

    switch (offset)
    {
    case 0x00:
        if (fx_2bit_polygon_pixels && fx_4bit_mode && fx_addr1_mode == FX_MODE_POLY_FILL && addrsel == 1)
        {
            fx_2bit_poke_mode = TRUE;
            vera_addr_l[1] = (vera_addr_l[1] & 0xFCu) | (byte & 0x03u);
        }
        else
        {
            fx_2bit_poke_mode = FALSE;
            vera_addr_l[addrsel] = byte;
            if (addrsel == 1)
                fx_16bit_hop_start_index = byte & 0x03u;
        }
        vera_refresh_prefetch(addrsel);
        break;
    case 0x01:
        vera_addr_m[addrsel] = byte;
        vera_refresh_prefetch(addrsel);
        break;
    case 0x02:
        vera_addr_h[addrsel] = byte;
        vera_refresh_prefetch(addrsel);
        break;
    case 0x03:  /* DATA0 — VRAM write through port 0 */
        if (fx_2bit_poke_mode && fx_addr1_mode != FX_MODE_NORMAL)
        {
            rerender_midline = vera_midline_palette_hit(VERA_FULL_ADDR(1));
            vera_fx_2bit_poke(byte);
            break;
        }
        rerender_midline = vera_midline_palette_hit(VERA_FULL_ADDR(0));
        vera_fx_write_data(VERA_FULL_ADDR(0), vera_fx_addr_nibble(0), byte);
        vera_advance(0);
        vera_refresh_prefetch(0);
        break;
    case 0x04:  /* DATA1 — VRAM write through port 1 */
        if (fx_2bit_poke_mode && fx_addr1_mode != FX_MODE_NORMAL)
        {
            rerender_midline = vera_midline_palette_hit(VERA_FULL_ADDR(1));
            vera_fx_2bit_poke(byte);
            break;
        }
        rerender_midline = vera_midline_palette_hit(VERA_FULL_ADDR(1));
        vera_fx_write_data(VERA_FULL_ADDR(1), vera_fx_addr_nibble(1), byte);
        if (fx_addr1_mode == FX_MODE_LINE_DRAW)
        {
            int step0 = vera_step_lut[vera_fx_increment_index(0)];
            int index0 = vera_fx_increment_index(0);
            int32_t dx = (int32_t)fx_pixel_incr_x << (fx_pixel_incr_x_times_32 ? 6 : 11);

            fx_pixel_pos_x += dx;
            if (fx_pixel_pos_x & 0x100000) { /* overflow */
                if (fx_4bit_mode && vera_fx_nibble_increment(0))
                {
                    ULONG addr1 = VERA_FULL_ADDR(1);

                    if (vera_fx_addr_nibble(1))
                    {
                        if ((index0 & 1) == 0)
                            addr1 = (addr1 + 1u) & 0x1FFFFu;
                        vera_fx_set_addr_nibble(1, 0);
                    }
                    else
                    {
                        if (index0 & 1)
                            addr1 = (addr1 - 1u) & 0x1FFFFu;
                        vera_fx_set_addr_nibble(1, 1);
                    }
                    vera_set_full_addr(1, addr1);
                }
                vera_advance_custom(1, step0);
                fx_pixel_pos_x &= ~0x100000;
            }
        }
        else
        if (fx_addr1_mode == FX_MODE_POLY_FILL)
        {
            vera_advance(1);
        }
        else
        if (fx_addr1_mode == FX_MODE_AFFINE)
        {
            fx_pixel_pos_x += (int32_t)fx_pixel_incr_x << (fx_pixel_incr_x_times_32 ? 5 : 0);
            fx_pixel_pos_y += (int32_t)fx_pixel_incr_y << (fx_pixel_incr_y_times_32 ? 5 : 0);
            vera_fx_affine_prefetch();
        }
        else
        {
            vera_advance(1);
        }
        vera_refresh_prefetch(1);
        break;
    case 0x05:  /* CTRL */
        if (byte & 0x80u)
        {
            vera_power_on("CTRL_REG_RECONFIGURE", VERA_CONFIG_DEAD_MS);     /* bit 7 = FPGA reconfigure on real HW */
        }
        else
        {
            vera_ctrl = byte & 0x7Fu;   /* keep ADDRSEL + DCSEL (6 bits) */
        }
        break;
    case 0x06:
        vera_irqline = (vera_irqline & 0x00FFu) | (UWORD)((byte & 0x80u) << 1);
        vera_ien = byte & (veraqd_mode ? 0x0Bu : 0x0Fu);        /* VERAQD: QDE, LINE, VSYNC */
        vera_update_irq();
        break;
    case 0x07:  /* ISR — writing 1 clears VSYNC/LINE/SPRCOL only (HDL: bits 2:0);
                 * AFLOW (bit 3) and the collision bits (7:4) are not clearable */
        vera_isr &= (UBYTE)~(byte & (MONO_BOARD ? 0x0Fu : 0x07u));   /* VEBRA, VERAQD: bit 3 is the blitter's / the engine's and clears */
        vera_update_irq();
        break;
    case 0x08:
        vera_irqline = (vera_irqline & 0x0100u) | byte;
        break;
    default:
        if (vebra_mode && vebra_write_reg(offset, byte, dcsel))
            break;
        if (veraqd_mode && veraqd_write_reg(offset, byte, dcsel))
            break;
        /* DCSEL-muxed: offsets 0x09-0x0C */
        if (offset >= 0x09 && offset <= 0x0C)
        {
            vera_dc[dcsel][offset - 0x09] = byte;
            switch (dcsel)
            {
            case 0x00:
                if (offset == 0x09)
                    vera_dc[0][0] = byte & 0x7Fu;
                break;
            case 0x02:
                if (offset == 0x09)
                {
                    fx_transparency_enabled = (byte >> 7) & 1;
                    fx_cache_write_enabled = (byte >> 6) & 1;
                    fx_cache_fill_enabled = (byte >> 5) & 1;
                    fx_one_byte_cache_cycling = (byte >> 4) & 1;
                    fx_16bit_hop = (byte >> 3) & 1;
                    fx_4bit_mode = (byte >> 2) & 1;
                    fx_addr1_mode = byte & 3;
                }
                else
                if (offset == 0x0A)
                {
                    fx_tiledata_base_address = byte >> 2;
                    fx_apply_clip = (byte >> 1) & 1;
                    fx_2bit_polygon_pixels = byte & 1;
                }
                else
                if (offset == 0x0B)
                {
                    fx_map_base_address = byte >> 2;
                    fx_map_size = byte & 3;
                }
                else
                if (offset == 0x0C)
                {
                    fx_add_or_sub = (byte >> 5) & 1;
                    fx_mult_enabled = (byte >> 4) & 1;
                    fx_accumulate = (byte >> 6) & 1;
                    fx_cache_byte_index = (byte >> 2) & 3;
                    fx_cache_nibble_index = (byte >> 1) & 1;
                    fx_cache_increment_mode = byte & 1;
                    if (byte & 0x40)
                        vera_fx_accumulate_step();
                    if (byte & 0x80)
                        fx_mult_accumulator = 0;
                }
                break;
            case 0x03:
                if (offset == 0x09)
                    fx_pixel_incr_x = (fx_pixel_incr_x & 0x7F00) | byte;
                else
                if (offset == 0x0A)
                {
                    fx_pixel_incr_x = (fx_pixel_incr_x & 0x00FF) | ((byte & 0x7F) << 8);
                    fx_pixel_incr_x_times_32 = (byte >> 7) & 1;
                    if (fx_addr1_mode == FX_MODE_LINE_DRAW || fx_addr1_mode == FX_MODE_POLY_FILL)
                        fx_pixel_pos_x = (fx_pixel_pos_x & ~0x1FF) | 256;
                    if (fx_addr1_mode == FX_MODE_LINE_DRAW) fx_pixel_pos_x &= ~(1 << 9);
                }
                else
                if (offset == 0x0B)
                    fx_pixel_incr_y = (fx_pixel_incr_y & 0x7F00) | byte;
                else
                if (offset == 0x0C)
                {
                    fx_pixel_incr_y = (fx_pixel_incr_y & 0x00FF) | ((byte & 0x7F) << 8);
                    fx_pixel_incr_y_times_32 = (byte >> 7) & 1;
                    if (fx_addr1_mode == FX_MODE_LINE_DRAW || fx_addr1_mode == FX_MODE_POLY_FILL)
                        fx_pixel_pos_y = (fx_pixel_pos_y & ~0x1FF) | 256;
                }
                break;
            case 0x04:
                if (offset == 0x09)
                    fx_pixel_pos_x = (fx_pixel_pos_x & 0x0E01FF) | (byte << 9);
                else
                if (offset == 0x0A)
                    fx_pixel_pos_x = (fx_pixel_pos_x & 0x01FE00) | ((byte & 7) << 17) | (byte >> 7);
                else
                if (offset == 0x0B)
                    fx_pixel_pos_y = (fx_pixel_pos_y & 0x0E01FF) | (byte << 9);
                else
                if (offset == 0x0C)
                    fx_pixel_pos_y = (fx_pixel_pos_y & 0x01FE00) | ((byte & 7) << 17) | (byte >> 7);
                break;
            case 0x05:
                if (offset == 0x09)
                    fx_pixel_pos_x = (fx_pixel_pos_x & ~0x1FE) | (byte << 1);
                else
                if (offset == 0x0A)
                    fx_pixel_pos_y = (fx_pixel_pos_y & ~0x1FE) | (byte << 1);
                break;
            case 0x06:
                if (offset == 0x09)
                    ib_cache32 = (ib_cache32 & 0xFFFFFF00) | byte;
                else
                if (offset == 0x0A)
                    ib_cache32 = (ib_cache32 & 0xFFFF00FF) | (byte << 8);
                else
                if (offset == 0x0B)
                    ib_cache32 = (ib_cache32 & 0xFF00FFFF) | (byte << 16);
                else
                if (offset == 0x0C)
                    ib_cache32 = (ib_cache32 & 0x00FFFFFF) | (byte << 24);
                break;
            }
        }
        /* Layer 0 fixed: offsets 0x0D-0x13 */
        else
        if (offset >= 0x0D && offset <= 0x13)
        {
            vera_l0[offset - 0x0D] = byte;
        }
        /* Layer 1 fixed: offsets 0x14-0x1A */
        else
        if (offset >= 0x14 && offset <= 0x1A)
        {
            vera_l1[offset - 0x14] = byte;
        }
        else
        if (offset == 0x1B)
        {
            vera_audio_ctrl_write(byte);
        }
        else
        if (offset == 0x1C)
        {
            vera_audio_rate_raw = byte;
            /* pcm.v: 8-bit accumulator, a sample on every bit-7 toggle, so
             * x > 128 plays like 256-x */
            vera_audio_rate = (byte > 128u) ? (UBYTE)(256u - (unsigned int)byte) : byte;
            vera_audio_update_aflow();
        }
        else
        if (offset == 0x1D)
        {
            vera_audio_data_write(byte);
        }
        else
        if (offset == 0x1E)
        {
            vera_spi_sync();
            vera_spi_begin_transfer(byte);
        }
        else
        if (offset == 0x1F)
        {
            vera_spi_sync();
            vera_spi_ctrl = byte & 0x07u;
            vera_spi_autotx = (byte & 0x04u) != 0u;
            if (vera_spi_ss != ((byte & 0x01u) != 0u))
            {
                vera_spi_ss = (byte & 0x01u) != 0u;
                vera_sd_select(vera_spi_ss);
                /* spictrl.v: deselecting does not touch rx data or a
                 * transfer in progress */
            }
        }
        break;
    }

    {
        int m = vera_midline_affects_video(offset, dcsel);

        if (m > rerender_midline)
            rerender_midline = m;
    }

    if (rerender_midline != VERA_MIDLINE_NONE)
        vera_midline_rerender_tail(offset, dcsel, rerender_midline);
}

/* ------------------------------------------------------------------ */
/* Host interface (vera_core.h)                                         */
/* ------------------------------------------------------------------ */

void vera_core_power_on(const char *caller, unsigned int config_ms)
{
    vera_power_on(caller, config_ms);
}

/* The bitstream of the board: 0 = VERA 48.0.1, 1 = VEBRA (blit-0.1), 2 = VERAQD (qd-0.1).
 * The host sets it before vera_core_power_on(). */
void vera_core_set_vebra(int vebra)
{
    vebra_mode = vebra ? TRUE : FALSE;
    if (vebra_mode)
        veraqd_mode = FALSE;            /* two bitstreams of the same board: one at a time */
}

int vera_core_is_vebra(void)
{
    return vebra_mode;
}

void vera_core_set_veraqd(int qd)
{
    veraqd_mode = qd ? TRUE : FALSE;
    if (veraqd_mode)
        vebra_mode = FALSE;
}

int vera_core_is_veraqd(void)
{
    return veraqd_mode;
}

/* another firmware for the engine of the VERAQD: the hex file of tools/qdasm.py (NULL or "": the one built in) */
void vera_core_set_veraqd_firmware(const char *filename)
{
    snprintf(veraqd_fw_filename, sizeof(veraqd_fw_filename), "%s", filename != NULL ? filename : "");
}

UBYTE vera_core_read(int offset, int no_side_effects)
{
    UBYTE val;

    if (offset < 0 || offset >= VERA_CORE_REG_COUNT)
        return 0xFF;
    if (vera_dead_lines)
        return 0xFF;    /* bus not driven while FPGA configures */
    val = vera_read_reg(offset, no_side_effects);
    VERAX16_LOG(2, "VERA read: %02X -> %02X", offset, val);
    return val;
}

void vera_core_write(int offset, UBYTE byte)
{
    if (offset < 0 || offset >= VERA_CORE_REG_COUNT)
        return;
    if (vera_dead_lines)
        return;
    VERAX16_LOG(2, "VERA write: %02X <- %02X", offset, byte);
    vera_write_reg(offset, byte);
}

void vera_core_set_host_line_rate(unsigned int line_rate_x100)
{
    vera_host_line_rate_x100 = line_rate_x100;
}

void vera_core_host_line(void)
{
    if (!vera_core_enabled || vera_host_line_rate_x100 == 0)
        return;

    if (vera_dead_lines)
    {
        vera_dead_lines--;
        return;
    }

    /* VERA runs free at its own line rate (VGA or composite), asynchronous
     * to the host: advance it by the ratio of line rates. */
    vera_scanline_accum += VERA_COMPOSITE() ? VERA_NTSC_LINE_RATE_X100 : VERA_LINE_RATE_X100;
    while (vera_scanline_accum >= vera_host_line_rate_x100)
    {
        vera_advance_scanline_once();
        vera_scanline_accum -= vera_host_line_rate_x100;
    }
    vera_midline_sync_cursor();
}

void vera_core_set_debuglevel(int level)
{
    verax16_debuglevel = level;
}

void vera_core_set_psg_volume(int percent)
{
    if (percent >= 0 && percent <= 400)
        verax16_psg_volume = percent;
}

int vera_core_sdcard_attach(const char *filename)
{
    vera_sdcard_detach();
    verax16_sdcard_filename[0] = '\0';
    if (filename == NULL || filename[0] == '\0')
        return 0;
    strncpy(verax16_sdcard_filename, filename, sizeof(verax16_sdcard_filename) - 1);
    verax16_sdcard_filename[sizeof(verax16_sdcard_filename) - 1] = '\0';
    return vera_sdcard_attach() ? 0 : -1;
}

void vera_core_sdcard_detach(void)
{
    vera_sdcard_detach();
}

void vera_core_shutdown(void)
{
    VERA_VIDEO_Exit();
    vera_sdcard_detach();
    vera_core_enabled = FALSE;
}

/* ------------------------------------------------------------------ */
/* Direct VRAM access for state inspection / save-state                */
/* ------------------------------------------------------------------ */

UBYTE vera_core_get_vram(ULONG addr)
{
    return vera_vram[addr & 0x1FFFFu];
}

void vera_core_put_vram(ULONG addr, UBYTE byte)
{
    vera_video_version++;
    vera_vram[addr & 0x1FFFFu] = byte;
}

/* ------------------------------------------------------------------ */
/* Register snapshot + VRAM pointer for the renderer (vera_video.c)    */
/* ------------------------------------------------------------------ */

void vera_core_get_regsnap(VERA_RegSnap *s)
{
    memcpy(s->dc, vera_dc, sizeof(s->dc));
    memcpy(s->l0,  vera_l0,    7);
    memcpy(s->l1,  vera_l1,    7);
    if (MONO_BOARD && (s->dc[0][0] & 0x03u) != 0x01u)
        s->dc[0][0] &= (UBYTE)~0x03u;   /* the VGA is the only output: any other mode is video off */
}

/* The picture of the VERAQD: what mono_video.v shows (the cursor signed, the words of VRAM) */
void vera_core_get_qd_view(VERA_QDView *v)
{
    v->mode    = (UBYTE)(vera_dc[0][0] & 0x03u);
    v->cur_en  = veraqd.cur_en;
    v->cur_x   = (int)(veraqd.cur_x & 0x400u) ? (int)veraqd.cur_x - 0x800 : (int)veraqd.cur_x;
    v->cur_y   = (int)(veraqd.cur_y & 0x400u) ? (int)veraqd.cur_y - 0x800 : (int)veraqd.cur_y;
    v->cur_ptr = veraqd.cur_ptr;
    v->col0    = veraqd.col0;
    v->col1    = veraqd.col1;
    v->fb_base = veraqd.fb_base;
}

const UBYTE *vera_core_get_vram_ptr(void)
{
    return vera_vram;
}

void vera_core_sound_init(unsigned int playback_freq, unsigned int channels)
{
    vera_host_playback_freq = playback_freq;
    vera_host_channels = channels;
    vera_host_sample_size = 2;
}

typedef struct {
    UWORD freq;
    UBYTE vol_route;
    UBYTE wave_pulse;
} VERA_PSGVoice;

/* One PSG step at the VERA DAC rate (25 MHz / 512) */
static void vera_psg_tick(const VERA_PSGVoice *voices, int *left, int *right)
{
    int voice;
    int mix_left = 0;
    int mix_right = 0;

    for (voice = 0; voice < VERA_PSG_VOICE_COUNT; voice++)
    {
        VERA_PSGState *state = &vera_psg_state[voice];
        UBYTE vol = voices[voice].vol_route & 0x3Fu;
        UBYTE waveform = (UBYTE)(voices[voice].wave_pulse >> 6);
        UBYTE pulse_width = voices[voice].wave_pulse & 0x3Fu;
        UWORD volume = vera_psg_volume_lut[vol];
        uint32_t new_phase;
        uint32_t v = 0;
        int16_t sv;
        int16_t val;

        vera_psg_noise_state = (UWORD)((vera_psg_noise_state << 1) |
                             (((vera_psg_noise_state >> 1) ^
                               (vera_psg_noise_state >> 2) ^
                               (vera_psg_noise_state >> 4) ^
                               (vera_psg_noise_state >> 15)) & 1u));

        new_phase = (voices[voice].vol_route & 0xC0u) ?
                    ((state->phase + voices[voice].freq) & 0x1FFFFu) : 0u;
        if ((state->phase & 0x10000u) && !(new_phase & 0x10000u))
            state->noiseval = (UWORD)((vera_psg_noise_state >> 1) & 0x3Fu);
        state->phase = new_phase;

        switch (waveform & 0x03u)
        {
        case 0:
            v = ((state->phase >> 10) > pulse_width) ? 0u : 0x3Fu;
            break;
        case 1:
            v = (state->phase >> 11) ^ ((pulse_width ^ 0x3Fu) & 0x3Fu);
            break;
        case 2:
            v = ((state->phase & 0x10000u) ?
                 (~(state->phase >> 10) & 0x3Fu) :
                 ((state->phase >> 10) & 0x3Fu)) ^ ((pulse_width ^ 0x3Fu) & 0x3Fu);
            break;
        default:
            v = state->noiseval & 0x3Fu;
            break;
        }

        sv = (int16_t)(v ^ 0x20u);
        if (sv & 0x20)
            sv |= (int16_t)0xFFC0u;
        val = (int16_t)(sv * (int16_t)volume);

        if (voices[voice].vol_route & 0x40u)
            mix_left += val >> 3;
        if (voices[voice].vol_route & 0x80u)
            mix_right += val >> 3;
    }

    *left = mix_left;
    *right = mix_right;
}

static void vera_sound_mix(void *buffer, int sndn, unsigned int channels, int sample_size)
{
    VERA_PSGVoice voices[VERA_PSG_VOICE_COUNT];
    int frames;
    int frame;
    int voice;
    double psg_step;
    double psg_gain;
    double master;
    UBYTE *buffer8;
    SWORD *buffer16;

    if (!vera_core_enabled || buffer == NULL || sndn <= 0 || channels == 0u ||
        vera_host_playback_freq == 0u || (sample_size != 1 && sample_size != 2))
        return;

    if (vera_host_channels != 0u)
        channels = vera_host_channels;
    if (vera_host_sample_size == 1 || vera_host_sample_size == 2)
        sample_size = vera_host_sample_size;

    frames = sndn / (int)channels;
    if (frames <= 0)
        return;

    vera_pcm_sync();
    {   /* after turbo or a pause the ring holds a backlog: keep ~2 buffers */
        unsigned int keep = (unsigned int)(frames * (VERA_DAC_RATE / (double)vera_host_playback_freq)) * 2u + 64u;
        if (vera_pcm_ring_cnt > keep)
            vera_pcm_ring_cnt = keep;
    }

    for (voice = 0; voice < VERA_PSG_VOICE_COUNT; voice++)
    {
        ULONG base = VERA_PSG_REG_BASE + (ULONG)voice * 4u;
        voices[voice].freq = (UWORD)((UWORD)vera_vram[base] | ((UWORD)vera_vram[base + 1u] << 8));
        voices[voice].vol_route = vera_vram[base + 2u];
        voices[voice].wave_pulse = vera_vram[base + 3u];
    }

    /* The PSG runs at the DAC rate, not at the host rate: average the PSG
       steps that fall in each host sample (hold the last one if none) */
    psg_step = VERA_DAC_RATE / (double)vera_host_playback_freq;
    psg_gain = VERA_PSG_POKEY_MATCH * (double)verax16_psg_volume / 100.0;
    /* the master volume is the host's */
    master = 1.0;

    buffer8 = (UBYTE *)buffer;
    buffer16 = (SWORD *)buffer;

    for (frame = 0; frame < frames; frame++)
    {
        int pcm_left = 0;
        int pcm_right = 0;
        int mix_left;
        int mix_right;
        int ticks = 0;
        long sum_left = 0;
        long sum_right = 0;

        vera_pcm_mix_sample(&pcm_left, &pcm_right);

        vera_psg_phase += psg_step;
        while (vera_psg_phase >= 1.0)
        {
            int l, r;
            vera_psg_phase -= 1.0;
            vera_psg_tick(voices, &l, &r);
            sum_left += l;
            sum_right += r;
            ticks++;
        }
        if (ticks > 0)
        {
            vera_psg_last_left = (int)(sum_left / ticks);
            vera_psg_last_right = (int)(sum_right / ticks);
        }

        mix_left = (int)(((double)vera_psg_last_left * psg_gain + (double)pcm_left) * master);
        mix_right = (int)(((double)vera_psg_last_right * psg_gain + (double)pcm_right) * master);

        if (sample_size == 2)
        {
            int index = frame * (int)channels;
            if (channels == 1u)
            {
                int mono = (mix_left + mix_right) / 2;
                int mixed = (int)buffer16[index] + mono;
                if (mixed > 32767) mixed = 32767;
                else if (mixed < -32768) mixed = -32768;
                buffer16[index] = (SWORD)mixed;
            }
            else
            {
                int mixed_left = (int)buffer16[index] + mix_left;
                int mixed_right = (int)buffer16[index + 1] + mix_right;
                if (mixed_left > 32767)
                    mixed_left = 32767;
                else
                if (mixed_left < -32768)
                    mixed_left = -32768;
                if (mixed_right > 32767)
                    mixed_right = 32767;
                else
                if (mixed_right < -32768)
                    mixed_right = -32768;
                buffer16[index] = (SWORD)mixed_left;
                buffer16[index + 1] = (SWORD)mixed_right;
            }
        }
        else
        {
            int index = frame * (int)channels;
            if (channels == 1u)
            {
                int mono = (mix_left + mix_right) / 2;
                int mixed = (((int)buffer8[index] - 128) << 8) + mono;
                if (mixed > 32767)
                    mixed = 32767;
                else
                if (mixed < -32768)
                    mixed = -32768;
                buffer8[index] = (UBYTE)((mixed >> 8) + 128);
            }
            else
            {
                int mixed_left = (((int)buffer8[index] - 128) << 8) + mix_left;
                int mixed_right = (((int)buffer8[index + 1] - 128) << 8) + mix_right;
                if (mixed_left > 32767)
                    mixed_left = 32767;
                else
                if (mixed_left < -32768)
                    mixed_left = -32768;
                if (mixed_right > 32767)
                    mixed_right = 32767;
                else
                if (mixed_right < -32768)
                    mixed_right = -32768;
                buffer8[index] = (UBYTE)((mixed_left >> 8) + 128);
                buffer8[index + 1] = (UBYTE)((mixed_right >> 8) + 128);
            }
        }
    }
}


/*
vim:ts=4:sw=4:
*/

void vera_core_sound_mix(int16_t *buffer, int frames, unsigned int channels)
{
    if (MONO_BOARD)                     /* no audio: the codec pins are driven, silent */
        return;
    vera_sound_mix(buffer, frames * (int)channels, channels, 2);
}

/* ------------------------------------------------------------------ */
/* State for the snapshots of the host                                  */
/* ------------------------------------------------------------------ */

/* The state is a flat little endian byte stream: the same function walks
 * it to save (buf written), to load (buf read) or to size it (buf NULL).
 * The SD card image itself is the host's; a command in flight on the SPI
 * bus is dropped on load. */

#define VERA_STATE_MAGIC   0x56455241u     /* "VERA" */
#define VERA_STATE_VERSION 3u     /* 2: the VEBRA mode, its RAM under the palette and its blitter; 3: the VERAQD mode and its engine */

typedef struct {
    UBYTE *buf;         /* NULL: only count */
    size_t pos;
    size_t len;         /* bytes of buf (load) */
    int load;
    int error;
} VERA_StateIO;

static void vera_state_bytes(VERA_StateIO *io, void *data, size_t n)
{
    if (io->buf != NULL) {
        if (io->load) {
            if (io->pos + n > io->len) {
                io->error = TRUE;
                return;
            }
            memcpy(data, io->buf + io->pos, n);
        } else {
            memcpy(io->buf + io->pos, data, n);
        }
    }
    io->pos += n;
}

static void vera_state_u32(VERA_StateIO *io, uint32_t *v)
{
    UBYTE b[4];

    b[0] = (UBYTE)*v; b[1] = (UBYTE)(*v >> 8); b[2] = (UBYTE)(*v >> 16); b[3] = (UBYTE)(*v >> 24);
    vera_state_bytes(io, b, 4);
    if (io->load && !io->error)
        *v = (uint32_t)b[0] | ((uint32_t)b[1] << 8) | ((uint32_t)b[2] << 16) | ((uint32_t)b[3] << 24);
}

#define VERA_STATE_INT(io, var) do { \
        uint32_t v_ = (uint32_t)(var); \
        vera_state_u32((io), &v_); \
        if ((io)->load) (var) = (int)(int32_t)v_; \
    } while (0)
#define VERA_STATE_UINT(io, var, type) do { \
        uint32_t v_ = (uint32_t)(var); \
        vera_state_u32((io), &v_); \
        if ((io)->load) (var) = (type)v_; \
    } while (0)
#define VERA_STATE_SINT(io, var, type) do { \
        uint32_t v_ = (uint32_t)(int32_t)(var); \
        vera_state_u32((io), &v_); \
        if ((io)->load) (var) = (type)(int32_t)v_; \
    } while (0)
/* the phases in millionths: enough for the audio, independent of the host */
#define VERA_STATE_PHASE(io, var) do { \
        uint32_t v_ = (uint32_t)((var) * 1000000.0); \
        vera_state_u32((io), &v_); \
        if ((io)->load) (var) = (double)v_ / 1000000.0; \
    } while (0)

/* the registers and the state of the blitter (the time is not saved) */
static void vera_state_blt(VERA_StateIO *io, VEBRA_BLT_t *b)
{

    vera_state_bytes(io, &b->idx, 1);
    vera_state_u32(io, &b->dst);
    vera_state_u32(io, &b->src);
    vera_state_bytes(io, &b->dbit, 1);
    vera_state_bytes(io, &b->sbit, 1);
    VERA_STATE_UINT(io, b->dpitch, uint16_t);
    VERA_STATE_UINT(io, b->spitch, uint16_t);
    VERA_STATE_UINT(io, b->wm1, uint16_t);
    VERA_STATE_UINT(io, b->hm1, uint16_t);
    vera_state_bytes(io, &b->rop, 1);
    vera_state_bytes(io, &b->smode, 1);
    vera_state_bytes(io, &b->rev, 1);
    vera_state_bytes(io, &b->line, 1);
    vera_state_bytes(io, &b->ymaj, 1);
    vera_state_bytes(io, &b->k, 1);
    vera_state_bytes(io, &b->phase, 1);
    vera_state_u32(io, &b->pat);
    VERA_STATE_INT(io, b->state);
    vera_state_u32(io, &b->da);
    vera_state_u32(io, &b->sa);
    VERA_STATE_UINT(io, b->tot, uint16_t);
    vera_state_bytes(io, &b->shamt, 1);
    vera_state_bytes(io, &b->neg, 1);
    VERA_STATE_UINT(io, b->nrm1, uint16_t);
    vera_state_bytes(io, &b->lmask, 1);
    vera_state_bytes(io, &b->rmask, 1);
    VERA_STATE_UINT(io, b->cnt, uint16_t);
    VERA_STATE_UINT(io, b->rows, uint16_t);
    vera_state_bytes(io, &b->prow, 1);
    vera_state_bytes(io, &b->first, 1);
    vera_state_bytes(io, &b->prime, 1);
    vera_state_bytes(io, &b->fun, 1);
    vera_state_bytes(io, &b->m_cur, 1);
    vera_state_bytes(io, &b->need_dst, 1);
    vera_state_bytes(io, &b->fast, 1);
    vera_state_bytes(io, &b->rowdone, 1);
    vera_state_bytes(io, &b->wdata, 1);
    VERA_STATE_UINT(io, b->lp, uint16_t);
    vera_state_bytes(io, &b->lgo, 1);
    vera_state_bytes(io, &b->lend, 1);
    vera_state_bytes(io, &b->lact, 1);
    vera_state_bytes(io, &b->minor, 1);
    vera_state_bytes(io, &b->lb, 1);
    vera_state_bytes(io, &b->held, 1);
    vera_state_bytes(io, &b->nbyte, 1);
    VERA_STATE_UINT(io, b->err, uint16_t);
    vera_state_u32(io, &b->baddr);
    vera_state_u32(io, &b->rdword);
    vera_state_bytes(io, &b->done_pulse, 1);
    VERA_STATE_INT(io, b->boot);
}

/* the engine of the VERAQD (veraqd.h): its processor, FIFOs and I/O unit, the cursor and colours, its blitter;
 * the time is not saved and the RAM is the machine's (see vera_core_state_load) */
static void vera_state_qd(VERA_StateIO *io, VERAQD_t *q)
{
    unsigned i;

    vera_state_blt(io, &q->blt);
    for (i = 0; i < VERAQD_PM_SIZE; i++)
        VERA_STATE_UINT(io, q->pm[i], uint16_t);
    for (i = 0; i < VERAQD_DM_SIZE; i++)
        VERA_STATE_UINT(io, q->dm[i], uint16_t);
    for (i = 0; i < 16; i++)
        VERA_STATE_UINT(io, q->r[i], uint16_t);
    for (i = 0; i < 8; i++)
        VERA_STATE_UINT(io, q->stk[i], uint16_t);
    VERA_STATE_UINT(io, q->pc, uint16_t);
    VERA_STATE_UINT(io, q->mh, uint16_t);
    VERA_STATE_INT(io, q->sp);
    VERA_STATE_INT(io, q->z);
    VERA_STATE_INT(io, q->n);
    VERA_STATE_INT(io, q->c);
    VERA_STATE_INT(io, q->v);
    VERA_STATE_INT(io, q->halt);
    VERA_STATE_INT(io, q->asleep);
    VERA_STATE_INT(io, q->idle);
    VERA_STATE_INT(io, q->nodesk);
    VERA_STATE_UINT(io, q->fw_addr, unsigned);
    VERA_STATE_UINT(io, q->fw_lo, unsigned);
    vera_state_bytes(io, q->cmd, sizeof(q->cmd));
    vera_state_bytes(io, q->res, sizeof(q->res));
    VERA_STATE_UINT(io, q->cmd_wr, unsigned);
    VERA_STATE_UINT(io, q->cmd_rd, unsigned);
    VERA_STATE_UINT(io, q->res_wr, unsigned);
    VERA_STATE_UINT(io, q->res_rd, unsigned);
    vera_state_u32(io, &q->va);
    VERA_STATE_INT(io, q->vinc);
    vera_state_u32(io, &q->sa);
    vera_state_u32(io, &q->ra);
    VERA_STATE_UINT(io, q->sn, uint16_t);
    VERA_STATE_UINT(io, q->rn, uint16_t);
    VERA_STATE_UINT(io, q->rlim, uint16_t);
    VERA_STATE_INT(io, q->rec);
    VERA_STATE_INT(io, q->rov);
    VERA_STATE_UINT(io, q->bidx, unsigned);
    VERA_STATE_UINT(io, q->scan, uint16_t);
    VERA_STATE_INT(io, q->cur_en);
    VERA_STATE_UINT(io, q->cur_x, unsigned);
    VERA_STATE_UINT(io, q->cur_y, unsigned);
    vera_state_u32(io, &q->cur_ptr);
    VERA_STATE_UINT(io, q->col0, uint16_t);
    VERA_STATE_UINT(io, q->col1, uint16_t);
    vera_state_u32(io, &q->fb_base);
    VERA_STATE_INT(io, q->vctl);
    VERA_STATE_INT(io, q->vctl_we);
}

static void vera_state_walk(VERA_StateIO *io)
{
    uint32_t magic = VERA_STATE_MAGIC;
    uint32_t version = VERA_STATE_VERSION;
    int i;

    vera_state_u32(io, &magic);
    vera_state_u32(io, &version);
    if (io->load && (magic != VERA_STATE_MAGIC || version != VERA_STATE_VERSION)) {
        io->error = TRUE;
        return;
    }

    vera_state_bytes(io, vera_vram, sizeof(vera_vram));
    vera_state_bytes(io, vera_addr_l, sizeof(vera_addr_l));
    vera_state_bytes(io, vera_addr_m, sizeof(vera_addr_m));
    vera_state_bytes(io, vera_addr_h, sizeof(vera_addr_h));
    vera_state_bytes(io, vera_rddata, sizeof(vera_rddata));
    vera_state_bytes(io, &vera_ctrl, 1);
    vera_state_bytes(io, &vera_ien, 1);
    vera_state_bytes(io, &vera_isr, 1);
    VERA_STATE_UINT(io, vera_irqline, UWORD);
    VERA_STATE_UINT(io, vera_scanline_raw, UWORD);
    vera_state_bytes(io, &vera_current_field, 1);
    VERA_STATE_UINT(io, vera_scanline_accum, unsigned int);
    VERA_STATE_INT(io, vera_midline_x_fp);
    vera_state_bytes(io, &vera_sprite_frame_collisions, 1);
    vera_state_bytes(io, vera_dc, sizeof(vera_dc));
    vera_state_bytes(io, vera_l0, sizeof(vera_l0));
    vera_state_bytes(io, vera_l1, sizeof(vera_l1));
    VERA_STATE_UINT(io, vera_dead_lines, unsigned int);

    /* FX */
    VERA_STATE_SINT(io, fx_pixel_pos_x, int32_t);
    VERA_STATE_SINT(io, fx_pixel_pos_y, int32_t);
    VERA_STATE_SINT(io, fx_pixel_incr_x, int16_t);
    VERA_STATE_SINT(io, fx_pixel_incr_y, int16_t);
    VERA_STATE_INT(io, fx_pixel_incr_x_times_32);
    VERA_STATE_INT(io, fx_pixel_incr_y_times_32);
    vera_state_bytes(io, &fx_addr1_mode, 1);
    VERA_STATE_INT(io, fx_4bit_mode);
    VERA_STATE_INT(io, fx_16bit_hop);
    VERA_STATE_INT(io, fx_transparency_enabled);
    VERA_STATE_INT(io, fx_cache_write_enabled);
    VERA_STATE_INT(io, fx_cache_fill_enabled);
    VERA_STATE_INT(io, fx_one_byte_cache_cycling);
    vera_state_bytes(io, &fx_tiledata_base_address, 1);
    vera_state_bytes(io, &fx_map_base_address, 1);
    vera_state_bytes(io, &fx_map_size, 1);
    VERA_STATE_INT(io, fx_apply_clip);
    VERA_STATE_INT(io, fx_2bit_polygon_pixels);
    vera_state_u32(io, &ib_cache32);
    vera_state_bytes(io, &fx_cache_byte_index, 1);
    vera_state_bytes(io, &fx_cache_nibble_index, 1);
    VERA_STATE_INT(io, fx_cache_increment_mode);
    VERA_STATE_INT(io, fx_mult_enabled);
    VERA_STATE_INT(io, fx_add_or_sub);
    VERA_STATE_INT(io, fx_accumulate);
    VERA_STATE_SINT(io, fx_mult_accumulator, int32_t);
    VERA_STATE_INT(io, fx_2bit_poke_mode);
    vera_state_bytes(io, &fx_16bit_hop_start_index, 1);

    /* audio */
    vera_state_bytes(io, &vera_audio_ctrl, 1);
    vera_state_bytes(io, &vera_audio_rate, 1);
    vera_state_bytes(io, &vera_audio_rate_raw, 1);
    vera_state_bytes(io, vera_pcm_fifo, sizeof(vera_pcm_fifo));
    VERA_STATE_UINT(io, vera_pcm_fifo_read, unsigned int);
    VERA_STATE_UINT(io, vera_pcm_fifo_write, unsigned int);
    VERA_STATE_UINT(io, vera_pcm_fifo_count, unsigned int);
    {   /* pcm.v rate accumulator, in the slot the old PCM phase had (same size) */
        uint32_t acc = vera_pcm_acc;
        vera_state_u32(io, &acc);
        if (io->load) vera_pcm_acc = (UBYTE)acc;
    }
    VERA_STATE_INT(io, vera_pcm_current_left);
    VERA_STATE_INT(io, vera_pcm_current_right);
    VERA_STATE_INT(io, vera_pcm_current_valid);
    for (i = 0; i < VERA_PSG_VOICE_COUNT; i++) {
        VERA_STATE_UINT(io, vera_psg_state[i].noiseval, UWORD);
        vera_state_u32(io, &vera_psg_state[i].phase);
    }
    VERA_STATE_UINT(io, vera_psg_noise_state, UWORD);
    VERA_STATE_PHASE(io, vera_psg_phase);

    /* SPI and the SD card protocol */
    vera_state_bytes(io, &vera_spi_data, 1);
    vera_state_bytes(io, &vera_spi_ctrl, 1);
    vera_state_bytes(io, &vera_spi_tx, 1);
    VERA_STATE_INT(io, vera_spi_ss);
    VERA_STATE_INT(io, vera_spi_autotx);
    VERA_STATE_UINT(io, vera_sd_lba, ULONG);
    vera_state_bytes(io, &vera_sd_last_cmd, 1);
    VERA_STATE_INT(io, vera_sd_is_acmd);
    VERA_STATE_INT(io, vera_sd_is_idle);
    VERA_STATE_INT(io, vera_sd_is_initialized);
    VERA_STATE_INT(io, vera_sd_selected);

    /* VEBRA: the mode itself, the RAM under the palette and the sprite attributes, and the
     * blitter with the power-on desktop.  The time of the blitter is not saved: it goes on
     * from the VERA clock of the machine that loads the state. */
    VERA_STATE_INT(io, vebra_mode);
    VERA_STATE_INT(io, vebra_dc_video_written);
    vera_state_bytes(io, vebra_top, sizeof(vebra_top));
    vera_state_blt(io, &vebra_blt);

    /* VERAQD: the mode and the engine */
    VERA_STATE_INT(io, veraqd_mode);
    vera_state_qd(io, &veraqd);
}

size_t vera_core_state_size(void)
{
    VERA_StateIO io;

    memset(&io, 0, sizeof(io));
    vera_state_walk(&io);
    return io.pos;
}

void vera_core_state_save(UBYTE *buf)
{
    VERA_StateIO io;

    memset(&io, 0, sizeof(io));
    io.buf = buf;
    vera_state_walk(&io);
}

int vera_core_state_load(const UBYTE *buf, size_t len)
{
    VERA_StateIO io;

    if (len != vera_core_state_size())
        return -1;
    memset(&io, 0, sizeof(io));
    io.buf = (UBYTE *)buf;
    io.len = len;
    io.load = TRUE;
    vera_state_walk(&io);
    if (io.error)
        return -1;

    /* nothing in flight on the SPI bus; SPI and PCM go on from the CPU's clock now */
    vera_spi_busy = FALSE;
    vera_spi_bitcnt = 0;
    vera_spi_sck = FALSE;
    vera_time_sync();
    vera_spi_done = vera_time_now;
    vera_pcm_done = vera_time_now;
    vera_pcm_ring_wr = vera_pcm_ring_cnt = 0;
    vera_sd_rxbuf_idx = 0;
    vera_sd_ongoing_multiblock_read = FALSE;
    vera_sd_clear_response();
    vera_psg_last_left = 0;
    vera_psg_last_right = 0;

    /* VEBRA: the blitter goes on from now, on the RAM of this machine */
    if (vebra_mode)
    {
        vebra_blt.mem.ctx = NULL;
        vebra_blt.mem.read32 = vebra_ram_read32;
        vebra_blt.mem.write = vebra_ram_write;
        vebra_blt.now = vera_time_now;
    }

    /* VERAQD: the engine and its blitter go on from now, on the RAM of this machine */
    if (veraqd_mode)
    {
        veraqd.blt.mem.ctx = NULL;
        veraqd.blt.mem.read32 = veraqd_ram_read32;
        veraqd.blt.mem.write = veraqd_ram_write;
        veraqd.mem = veraqd.blt.mem;
        veraqd.blt.now = vera_time_now;
        veraqd.now = vera_time_now;
    }

    /* the picture is all new, the IRQ line follows ISR & IEN */
    vera_video_version++;
    vera_irq_out = (vera_isr & vera_ien & 0x0Fu) != 0;
    vera_host_set_irq(vera_irq_out);
    return 0;
}
