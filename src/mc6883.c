/* Motorola SN74LS783/MC6883 Synchronous Address Multiplexer.
 *
 * Copyright 2003-2026 Ciaran Anscomb
 *
 * This file is part of XRoar, a Dragon/Tandy CoCo emulator.
 *
 * XRoar is free software; you can redistribute it and/or modify it under the
 * terms of the GNU General Public License as published by the Free Software
 * Foundation, either version 3 of the License, or (at your option) any later
 * version.
 *
 * See COPYING.GPL for redistribution conditions.
 */

/* Sources
 *
 * - MC6883/SN74LS783 and SN74LS785 data sheets, Motorola
 *
 * - Prerelease SAM schematic from 1979, made public November 2026 [moto79]
 *
 * This code reflects the implementation in the SAMx4 SAM reproduction,
 * including later adjustments from [moto79].
 *
 * Research into how SAM VDG mode transitions affect addressing and the various
 * associated "glitches" by Stewart Orchard.  These glitches are caused by
 * propagation delays in the gating of dividers within the SAM.
 */

#include "top-config.h"

#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include "array.h"
#include "delegate.h"

#include "events.h"
#include "mc6883.h"
#include "part.h"
#include "serialise.h"

// Constants for address multiplexer
// SAM Data Sheet,
//   Figure 6 - Signal routing for address multiplexer
// Index 4 is used to represent 16Kx4 configuration for the '785.

static uint16_t const ram_row_masks[5] = { 0x7f, 0x7f, 0xff, 0xff, 0xff };
static uint8_t const ram_col_shifts[5] = { 6, 7, 8, 8, 7 };
static uint16_t const ram_col_masks[5] = { 0x3f, 0x7f, 0xff, 0xff, 0x7f };
static uint16_t const ram_ras1_bits[5] = { 0x1000, 0x4000, 0, 0, 0x4000 };

// - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - -

struct MC6883_private {
	struct MC6883 public;

	// SAM control register
	unsigned reg;

	// -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- --
	// -- Registers

        // V: VDG addressing mode
        // Mode         Division        Bits cleared on HS#
        // V2 V1 V0     X   Y
        //  0  0  0     1  12           B1-B4
        //  0  0  1     3   1           B1-B3
        //  0  1  0     1   3           B1-B4
        //  0  1  1     2   1           B1-B3
        //  1  0  0     1   2           B1-B4
        //  1  0  1     1   1           B1-B3
        //  1  1  0     1   1           B1-B4
        //  1  1  1     1   1           None (DMA MODE)
	unsigned V;

	// F: VDG address offset.  Specifies bits 15 downto 9 of the video RAM
	// base address.
	uint16_t F;

	// P: Page bit.
	bool P;

        // R: MPU rate.
        unsigned R;

        // M: Memory type.
        unsigned M;

	// TY: Map type.  0 selects 32K RAM, 32K ROM.  1 selects 64K RAM.
	bool TY;

	// -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- --
	// -- Timing

	bool mpu_rate_fast;
	bool mpu_rate_ad;
	bool running_fast;
	bool extend_slow_cycle;

	// -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- --
	// -- Address multiplexer

	uint16_t ram_row_mask;
	uint8_t ram_col_shift;
	uint16_t ram_col_mask;
	uint16_t ram_ras1_bit;
	uint16_t ram_ras1;
	uint16_t ram_page_bit;

	// -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- --
	// -- VDG

	// Counters, dividers

	bool hr;  // horizontal reset
	bool vr;  // vertical reset

	// Address counter (B) divided into three sections
	unsigned b15_5;
	unsigned b4;
	unsigned b3_0;

	// X dividers
	unsigned xdiv3;
	bool xdiv3_out;
	unsigned xdiv2;
	bool xdiv2_out;

	// Logic to clock B4
	bool clock_b4_001;
	bool clock_b4_011;
	bool clock_b4;

	// Y dividers
	unsigned ydiv12;  // actually a ÷4
	bool ydiv12_out;  // clocked from the ÷3
	unsigned ydiv3;
	bool ydiv3_out;
	unsigned ydiv2;
	bool ydiv2_out;

	// Logic to clock B5
	bool clock_b5_000;
	bool clock_b5_010;
	bool clock_b5_100;
	bool clock_b5;

	// -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- --
	// -- Variant

	bool want_785;

};

#define MC6883_SER_Z             (2)
#define MC6883_SER_V             (3)
#define MC6883_SER_REG           (5)
#define MC6883_SER_RAM_ROW_MASK  (7)
#define MC6883_SER_RAM_COL_SHIFT (8)
#define MC6883_SER_RAM_COL_MASK  (9)
#define MC6883_SER_RAM_RAS1_BIT  (10)
#define MC6883_SER_RAM_RAS1      (11)
#define MC6883_SER_OLD_P         (12)
#define MC6883_SER_OLD_CLR_MODE  (19)
#define MC6883_SER_OLD_VC_B15_5  (20)
#define MC6883_SER_OLD_VC_B4     (21)
#define MC6883_SER_OLD_VC_B3_0   (22)
#define MC6883_SER_OLD_VC_YDIV4  (23)
#define MC6883_SER_OLD_VC_YDIV3  (24)
#define MC6883_SER_OLD_VC_YDIV2  (25)
#define MC6883_SER_OLD_VC_XDIV3  (26)
#define MC6883_SER_OLD_VC_XDIV2  (27)
#define MC6883_SER_OLD_VPREV     (36)

static struct ser_struct ser_struct_mc6883[] = {
	// Old values translated on read:
	SER_ID_STRUCT_UNHANDLED(MC6883_SER_Z),
	SER_ID_STRUCT_UNHANDLED(MC6883_SER_V),
	SER_ID_STRUCT_UNHANDLED(MC6883_SER_REG),
	SER_ID_STRUCT_UNHANDLED(MC6883_SER_OLD_CLR_MODE),
	SER_ID_STRUCT_UNHANDLED(MC6883_SER_OLD_VC_B15_5),
	SER_ID_STRUCT_UNHANDLED(MC6883_SER_OLD_VC_B4),
	SER_ID_STRUCT_UNHANDLED(MC6883_SER_OLD_VC_B3_0),
	SER_ID_STRUCT_UNHANDLED(MC6883_SER_OLD_VC_YDIV4),
	SER_ID_STRUCT_UNHANDLED(MC6883_SER_OLD_VC_YDIV3),
	SER_ID_STRUCT_UNHANDLED(MC6883_SER_OLD_VC_YDIV2),
	SER_ID_STRUCT_UNHANDLED(MC6883_SER_OLD_VC_XDIV3),
	SER_ID_STRUCT_UNHANDLED(MC6883_SER_OLD_VC_XDIV2),
	SER_ID_STRUCT_UNHANDLED(MC6883_SER_OLD_VPREV),

	// Deprecated:
	SER_ID_STRUCT_UNHANDLED(MC6883_SER_RAM_ROW_MASK),
	SER_ID_STRUCT_UNHANDLED(MC6883_SER_RAM_COL_SHIFT),
	SER_ID_STRUCT_UNHANDLED(MC6883_SER_RAM_COL_MASK),
	SER_ID_STRUCT_UNHANDLED(MC6883_SER_RAM_RAS1_BIT),
	SER_ID_STRUCT_UNHANDLED(MC6883_SER_RAM_RAS1),
	SER_ID_STRUCT_UNHANDLED(MC6883_SER_OLD_P),

	SER_ID_STRUCT_ELEM(1, struct MC6883, S),
	SER_ID_STRUCT_ELEM(32, struct MC6883, Zrow),
	SER_ID_STRUCT_ELEM(33, struct MC6883, Zcol),
	SER_ID_STRUCT_ELEM(34, struct MC6883, Vrow),
	SER_ID_STRUCT_ELEM(35, struct MC6883, Vcol),
	SER_ID_STRUCT_ELEM(37, struct MC6883, nWE),
	SER_ID_STRUCT_ELEM(4, struct MC6883, RAS0),
	SER_ID_STRUCT_ELEM(31, struct MC6883, RAS1),

	SER_ID_STRUCT_ELEM(13, struct MC6883_private, mpu_rate_fast),
	SER_ID_STRUCT_ELEM(14, struct MC6883_private, mpu_rate_ad),
	SER_ID_STRUCT_ELEM(15, struct MC6883_private, running_fast),
	SER_ID_STRUCT_ELEM(16, struct MC6883_private, extend_slow_cycle),

	SER_ID_STRUCT_ELEM(17, struct MC6883_private, V),
	SER_ID_STRUCT_ELEM(18, struct MC6883_private, F),
	SER_ID_STRUCT_ELEM(28, struct MC6883_private, P),
	SER_ID_STRUCT_ELEM(29, struct MC6883_private, R),
	SER_ID_STRUCT_ELEM(30, struct MC6883_private, M),
	SER_ID_STRUCT_ELEM(6, struct MC6883_private, TY),

	// 39 reserved
	SER_ID_STRUCT_ELEM(40, struct MC6883_private, b15_5),
	SER_ID_STRUCT_ELEM(41, struct MC6883_private, b4),
	SER_ID_STRUCT_ELEM(42, struct MC6883_private, b3_0),
	SER_ID_STRUCT_ELEM(43, struct MC6883_private, xdiv3),
	SER_ID_STRUCT_ELEM(44, struct MC6883_private, xdiv3_out),
	SER_ID_STRUCT_ELEM(45, struct MC6883_private, xdiv2),
	SER_ID_STRUCT_ELEM(46, struct MC6883_private, xdiv2_out),
	SER_ID_STRUCT_ELEM(47, struct MC6883_private, clock_b4_001),
	SER_ID_STRUCT_ELEM(48, struct MC6883_private, clock_b4_011),
	SER_ID_STRUCT_ELEM(49, struct MC6883_private, clock_b4),
	SER_ID_STRUCT_ELEM(50, struct MC6883_private, ydiv12),
	SER_ID_STRUCT_ELEM(51, struct MC6883_private, ydiv12_out),
	SER_ID_STRUCT_ELEM(52, struct MC6883_private, ydiv3),
	SER_ID_STRUCT_ELEM(53, struct MC6883_private, ydiv3_out),
	SER_ID_STRUCT_ELEM(54, struct MC6883_private, ydiv2),
	SER_ID_STRUCT_ELEM(55, struct MC6883_private, ydiv2_out),
	SER_ID_STRUCT_ELEM(56, struct MC6883_private, clock_b5_000),
	SER_ID_STRUCT_ELEM(57, struct MC6883_private, clock_b5_010),
	SER_ID_STRUCT_ELEM(58, struct MC6883_private, clock_b5_100),
	SER_ID_STRUCT_ELEM(59, struct MC6883_private, clock_b5),

	SER_ID_STRUCT_ELEM(38, struct MC6883_private, want_785),
};

static bool mc6883_read_elem(void *sptr, struct ser_handle *sh, int tag);
static bool mc6883_write_elem(void *sptr, struct ser_handle *sh, int tag);

static const struct ser_struct_data mc6883_ser_struct_data = {
	.elems = ser_struct_mc6883,
	.num_elems = ARRAY_N_ELEMENTS(ser_struct_mc6883),
	.read_elem = mc6883_read_elem,
	.write_elem = mc6883_write_elem,
};

static void update_from_register(struct MC6883_private *);

// - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - -

// SAM part creation

static struct part *mc6883_allocate(void);
static bool mc6883_finish(struct part *p);

static void mc6883_reset(struct MC6883 *);
static int mc6883_mem_cycle(void *, bool RnW, uint16_t A);
static unsigned mc6883_decode(struct MC6883 *, bool RnW, uint16_t A);
static void mc6883_vdg_hsync(struct MC6883 *, bool level);
static void mc6883_vdg_fsync(struct MC6883 *, bool level);
static int mc6883_vdg_bytes(struct MC6883 *, int nbytes);

static const struct partdb_entry_funcs mc6883_funcs = {
	.allocate = mc6883_allocate,
	.finish = mc6883_finish,

	.ser_struct_data = &mc6883_ser_struct_data,

	.is_a = mc6883_is_a,
};

const struct partdb_entry mc6883_part = { .name = "SN74LS783", .description = "Motorola | SN74LS783/MC6883 SAM", .funcs = &mc6883_funcs };

const struct partdb_entry sn74ls785_part = { .name = "SN74LS785", .description = "Motorola | SN74LS785 SAM", .funcs = &mc6883_funcs };

static const struct debug_feature mc6883_feature;
static const struct debug_feature *features[] = { &mc6883_feature };
static uint32_t mc6883_get_register(void *sptr, int n);
static void mc6883_set_register(void *sptr, int n, uint32_t v);

static struct part *mc6883_allocate(void) {
	struct MC6883_private *sam = part_new(sizeof(*sam));
	struct MC6883 *samp = &sam->public;
	struct part *p = &samp->part;

	*sam = (struct MC6883_private){0};

	sam->public.vdg_update = DELEGATE_DEFAULT0(void);

	samp->reset = mc6883_reset;
	samp->mem_cycle = mc6883_mem_cycle;
	samp->decode = mc6883_decode;
	samp->vdg_hsync = mc6883_vdg_hsync;
	samp->vdg_fsync = mc6883_vdg_fsync;
	samp->vdg_bytes = mc6883_vdg_bytes;

	samp->debug.part.nfeatures = ARRAY_N_ELEMENTS(features);
	samp->debug.part.feature = features;
	samp->debug.part.get_register = DELEGATE_AS1(uint32, int, mc6883_get_register, sam);
	samp->debug.part.set_register = DELEGATE_AS2(void, int, uint32, mc6883_set_register, sam);

	return p;
}

static bool mc6883_finish(struct part *p) {
	struct MC6883_private *sam = (struct MC6883_private *)p;
	sam->want_785 = part_is_a(p, "SN74LS785");
	update_from_register(sam);
	return 1;
}

bool mc6883_is_a(struct part *p, const char *name) {
	(void)p;
	return strcmp(name, "SN74LS783") == 0;
}

static bool mc6883_read_elem(void *sptr, struct ser_handle *sh, int tag) {
	struct MC6883_private *sam = sptr;
	switch (tag) {
	case MC6883_SER_REG:
		{
			uint16_t reg = ser_read_vuint32(sh);
			mc6883_set_register(&sam->public, 0, reg);
		}
		break;

	case MC6883_SER_Z:
		{
			uint16_t z = ser_read_vuint32(sh);
			sam->public.Zrow = z & 0xff;
			sam->public.Zcol = (z >> 8) & 0xff;
		}
		break;

	case MC6883_SER_V:
		{
			uint16_t z = ser_read_vuint32(sh);
			sam->public.Vrow = z & 0xff;
			sam->public.Vcol = (z >> 8) & 0xff;
		}
		break;

	case MC6883_SER_RAM_ROW_MASK:
	case MC6883_SER_RAM_COL_SHIFT:
	case MC6883_SER_RAM_COL_MASK:
	case MC6883_SER_RAM_RAS1_BIT:
	case MC6883_SER_RAM_RAS1:
	case MC6883_SER_OLD_P:
	case MC6883_SER_OLD_CLR_MODE:
	case MC6883_SER_OLD_VPREV:
		break;

	case MC6883_SER_OLD_VC_B15_5:
	case MC6883_SER_OLD_VC_B4:
	case MC6883_SER_OLD_VC_B3_0:
	case MC6883_SER_OLD_VC_YDIV4:
	case MC6883_SER_OLD_VC_YDIV3:
	case MC6883_SER_OLD_VC_YDIV2:
	case MC6883_SER_OLD_VC_XDIV3:
	case MC6883_SER_OLD_VC_XDIV2:
		// these used to be substructs, skip the whole thing:
		while (!ser_error(sh) && ser_read_tag(sh) > 0);
		return !ser_error(sh);

	default:
		return 0;
	}
	return 1;
}

static bool mc6883_write_elem(void *sptr, struct ser_handle *sh, int tag) {
	struct MC6883_private *sam = sptr;
	(void)sam;
	(void)sh;
	switch (tag) {
	case MC6883_SER_REG:
	case MC6883_SER_Z:
	case MC6883_SER_V:
	case MC6883_SER_RAM_ROW_MASK:
	case MC6883_SER_RAM_COL_SHIFT:
	case MC6883_SER_RAM_COL_MASK:
	case MC6883_SER_RAM_RAS1_BIT:
	case MC6883_SER_RAM_RAS1:
	case MC6883_SER_OLD_P:
	case MC6883_SER_OLD_CLR_MODE:
	case MC6883_SER_OLD_VC_B15_5:
	case MC6883_SER_OLD_VC_B4:
	case MC6883_SER_OLD_VC_B3_0:
	case MC6883_SER_OLD_VC_YDIV4:
	case MC6883_SER_OLD_VC_YDIV3:
	case MC6883_SER_OLD_VC_YDIV2:
	case MC6883_SER_OLD_VC_XDIV3:
	case MC6883_SER_OLD_VC_XDIV2:
	case MC6883_SER_OLD_VPREV:
		break;

	default:
		return 0;
	}
	return 1;
}

// - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - -

static void mc6883_reset(struct MC6883 *samp) {
	struct MC6883_private *sam = (struct MC6883_private *)samp;

	mc6883_set_register(sam, 0, 0);
	mc6883_vdg_fsync(samp, 1);
	sam->running_fast = 0;
	sam->extend_slow_cycle = 0;
}

#define VRAM_TRANSLATE_ROW(a) \
	( ((a) & sam->ram_row_mask) | \
	  (!((a) & sam->ram_ras1_bit) ? sam->ram_ras1 : 0) )

#define VRAM_TRANSLATE_COL(a) \
	( (((a) >> sam->ram_col_shift) & sam->ram_col_mask) | \
	  (!((a) & sam->ram_ras1_bit) ? sam->ram_ras1 : 0) )

#define RAM_TRANSLATE_ROW(a) (VRAM_TRANSLATE_ROW(a))
#define RAM_TRANSLATE_COL(a) (VRAM_TRANSLATE_COL(a) | sam->ram_page_bit)

// The primary function of the SAM: translates an address (A) plus Read/!Write
// flag (RnW) into an S value and RAM address (Z).  Writes to the SAM control
// register will update the internal configuration.  The CPU delegate is called
// with the number of (SAM) cycles elapsed, RnW flag and translated address.

static uint8_t const io_S[8] = { 4, 5, 6, 7, 7, 7, 7, 2 };
static uint8_t const data_S[8] = { 7, 7, 7, 7, 1, 2, 3, 3 };

static int mc6883_mem_cycle(void *sptr, bool RnW, uint16_t A) {
	struct MC6883 *samp = sptr;
	struct MC6883_private *sam = (struct MC6883_private *)samp;
	int ncycles;
	bool fast_cycle;
	bool want_register_update = 0;

	bool is_FFxx    = ((A >> 8) & 0xff) == 0xff;
	bool is_IO0     = is_FFxx && ((A >> 5) & 0x7) == 0x0;  // FF0x and FF1x
	bool is_IO1     = is_FFxx && ((A >> 5) & 0x7) == 0x1;  // FF2x and FF3x
	bool is_IO2     = is_FFxx && ((A >> 5) & 0x7) == 0x2;  // FF4x and FF5x
	bool is_SAM_REG = is_FFxx && ((A >> 5) & 0x7) == 0x6;  // FFCx and FFDx
	bool is_IRQ_VEC = is_FFxx && ((A >> 5) & 0x7) == 0x7;  // FFEx and FFFx

	bool is_8xxx = ((A >> 13) & 0x7) == 0x4;
	bool is_Axxx = ((A >> 13) & 0x7) == 0x5;
	bool is_Cxxx = ((A >> 14) & 0x3) == 0x3 && !is_FFxx;
	bool is_upper_32K = is_8xxx || is_Axxx || is_Cxxx;

	bool is_RAM = !(A & 0x8000) || (sam->TY && !is_FFxx);

	if (!sam->want_785) {
		// Regular '783 behaviour
		if (is_IO0) samp->S = 0x4;
		else if (is_IO1) samp->S = 0x5;
		else if (is_IO2) samp->S = 0x6;
		else if (is_IRQ_VEC) samp->S = 0x2;
		else if (is_FFxx) samp->S = 0x7;
		else if (is_upper_32K && sam->TY && RnW) samp->S = 0x0;
		else if (is_8xxx) samp->S = 0x1;
		else if (is_Axxx) samp->S = 0x2;
		else if (is_Cxxx) samp->S = 0x3;
		else if (RnW) samp->S = 0x0;
		else samp->S = 0x7;
	} else {
		// Variant '785 behaviour
		if (is_IO0) samp->S = 0x4;
		else if (is_IO1) samp->S = 0x5;
		else if (is_IO2) samp->S = 0x6;
		else if (is_IRQ_VEC && !RnW) samp->S = 0x7;
		else if (is_IRQ_VEC) samp->S = 0x2;
		else if (is_FFxx) samp->S = 0x7;
		else if (is_upper_32K && sam->TY && RnW) samp->S = 0x0;
		else if (is_upper_32K && sam->TY) samp->S = 0x7;
		else if (is_8xxx) samp->S = 0x1;
		else if (is_Axxx) samp->S = 0x2;
		else if (is_Cxxx) samp->S = 0x3;
		else if (RnW) samp->S = 0x0;
		else samp->S = 0x7;
	}

	samp->nWE = is_RAM ? RnW : 1;
	samp->RAS0 = samp->RAS1 = 0;

	fast_cycle = (sam->R & 0x2) || (sam->R == 0x1 && !(is_RAM || is_IO0));

	if (is_SAM_REG && !RnW) {
		if (A <= 0xffc5 || (A >= 0xffda && A <= 0xffdd)) {
			// might affect display, so update VDG
			DELEGATE_CALL(samp->vdg_update);
		}
		switch ((A >> 1) & 0xf) {
		default:
		case 0x0: sam->V = (sam->V & ~(1 <<  0)) | ((A & 0x1) <<  0); break;
		case 0x1: sam->V = (sam->V & ~(1 <<  1)) | ((A & 0x1) <<  1); break;
		case 0x2: sam->V = (sam->V & ~(1 <<  2)) | ((A & 0x1) <<  2); break;
		case 0x3: sam->F = (sam->F & ~(1 <<  9)) | ((A & 0x1) <<  9); break;
		case 0x4: sam->F = (sam->F & ~(1 << 10)) | ((A & 0x1) << 10); break;
		case 0x5: sam->F = (sam->F & ~(1 << 11)) | ((A & 0x1) << 11); break;
		case 0x6: sam->F = (sam->F & ~(1 << 12)) | ((A & 0x1) << 12); break;
		case 0x7: sam->F = (sam->F & ~(1 << 13)) | ((A & 0x1) << 13); break;
		case 0x8: sam->F = (sam->F & ~(1 << 14)) | ((A & 0x1) << 14); break;
		case 0x9: sam->F = (sam->F & ~(1 << 15)) | ((A & 0x1) << 15); break;
		case 0xa: sam->P = A & 0x1; break;
		case 0xb: sam->R = (sam->R & ~(1 <<  0)) | ((A & 0x1) <<  0); break;
		case 0xc: sam->R = (sam->R & ~(1 <<  1)) | ((A & 0x1) <<  1); break;
		case 0xd: sam->M = (sam->M & ~(1 <<  0)) | ((A & 0x1) <<  0); break;
		case 0xe: sam->M = (sam->M & ~(1 <<  1)) | ((A & 0x1) <<  1); break;
		case 0xf: sam->TY = A & 0x1; break;
		}
		want_register_update = 1;
	}

	if (is_RAM) {
		samp->RAS1 = sam->ram_ras1 && is_RAM && (A & sam->ram_ras1_bit);
		samp->RAS0 = is_RAM && !(A & sam->ram_ras1_bit);
		samp->Zrow = RAM_TRANSLATE_ROW(A);
		samp->Zcol = RAM_TRANSLATE_COL(A);
	}

	if (!sam->running_fast) {
		// Last cycle was slow
		if (!fast_cycle) {
			// Slow cycle
			ncycles = EVENT_TICKS_14M31818(16);
		} else {
			// Transition slow to fast
			ncycles = EVENT_TICKS_14M31818(15);
			sam->running_fast = 1;
		}
	} else {
		// Last cycle was fast
		if (!fast_cycle) {
			// Transition fast to slow
			if (!sam->extend_slow_cycle) {
				// Still interleaved
				ncycles = EVENT_TICKS_14M31818(17);
			} else {
				// Re-interleave
				ncycles = EVENT_TICKS_14M31818(25);
				sam->extend_slow_cycle = 0;
			}
			sam->running_fast = 0;
		} else {
			// Fast cycle, may become un-interleaved
			ncycles = EVENT_TICKS_14M31818(8);
			sam->extend_slow_cycle = !sam->extend_slow_cycle;
		}
	}

	if (want_register_update) {
		update_from_register(sam);
	}

	return ncycles;
}

// Just the address decode from mc6883_mem_cycle().  Used to verify that a
// breakpoint refers to ROM.

static unsigned mc6883_decode(struct MC6883 *samp, bool RnW, uint16_t A) {
	const struct MC6883_private *sam = (struct MC6883_private *)samp;
	if ((A >> 8) == 0xff) {
		// I/O area
		return io_S[(A >> 5) & 7];
	} else if ((A & 0x8000) && !sam->TY) {
		return data_S[A >> 13];
	}
	return RnW ? 0 : data_S[A >> 13];
}

// - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - -

// Video address clocking largely derived from [moto79], except where noted.

// B15..5 are reset to F (right padded with zeroes) during vertical reset.

static void vcounter_set_clock_b5(struct MC6883_private *sam, bool value) {
	bool old_clock_b5 = sam->clock_b5;

	sam->clock_b5 = value;

	if (sam->vr) {
		sam->b15_5 = sam->F >> 5;
	} else if (old_clock_b5 && !sam->clock_b5) {
		// Falling edge of clock input
		sam->b15_5 = (sam->b15_5 + 1) & 0x7ff;
	}
}

// B4 output is fed to:
//
// - Divide-by-12, output gated with V=0
// - Divide-by-3, output gated with V=2
// - Divide-by-2, output gated with V=4
// - Pass-through catch-all for other V
//
// A 4-input NAND combines the output of each to form a clock to B5.
//
// B4 is cleared during vertical reset, or during horizontal reset in even
// modes.
//
// The divide-by-12 is formed by chaining the divide-by-3 output through
// a divide-by-4.
//
// [moto79] does not show the divide-by-2, and suggests that the catch-all uses
// the B4 clock input.  These would have been corrected before release.

static void vcounter_set_clock_b4(struct MC6883_private *sam, bool value) {
	bool old_clock_b4 = sam->clock_b4;
	bool old_b4 = sam->b4;
	bool old_ydiv3_out = sam->ydiv3_out;

	sam->clock_b4 = value;

	if (sam->vr || (sam->hr && !(sam->V & 1))) {
		sam->b4 = 0;
	} else if (old_clock_b4 && !sam->clock_b4) {
		// Falling edge of clock input
		sam->b4 = !sam->b4;
	}

	if (sam->vr) {
		sam->ydiv12 = 0;
		sam->ydiv12_out = 0;
		sam->ydiv3 = 0;
		sam->ydiv3_out = 0;
		sam->ydiv2 = 0;
		sam->ydiv2_out = 0;
	} else {
		if (sam->b4 != old_b4) {
			if (++sam->ydiv2 >= 2) {
				sam->ydiv2 = 0;
				sam->ydiv2_out = !sam->ydiv2_out;
			}
			if (++sam->ydiv3 >= 3) {
				sam->ydiv3 = 0;
				sam->ydiv3_out = !sam->ydiv3_out;
			}
			if (sam->ydiv3_out != old_ydiv3_out) {
				++sam->ydiv12;
				if (sam->ydiv12 >= 4) {
					sam->ydiv12 = 0;
					sam->ydiv12_out = !sam->ydiv12_out;
				}
			}
		}
	}

	// Evaluate the signal forming the clock to B5 in two steps to simulate
	// propagation delays in the SAM that produce address 'glitches'.

	bool clock_b5_xxa = !(!(sam->V & 4) && !(sam->V & 1));
	bool clock_b5_xxb = !(sam->V == 4);
	bool clock_b5_xxx = !(sam->b4 && clock_b5_xxa && clock_b5_xxb);
	vcounter_set_clock_b5(sam, !(sam->clock_b5_000 && sam->clock_b5_010 && sam->clock_b5_100 && clock_b5_xxx));

	sam->clock_b5_000 = !(sam->ydiv12_out && sam->V == 0);
	sam->clock_b5_010 = !(sam->ydiv3_out && sam->V == 2);
	sam->clock_b5_100 = !(sam->ydiv2_out && sam->V == 4);
	vcounter_set_clock_b5(sam, !(sam->clock_b5_000 && sam->clock_b5_010 && sam->clock_b5_100 && clock_b5_xxx));
}

// B3 output is fed to:
//
// - Divide-by-3, gated with V=1
// - Divide-by-2, gated with V=3
// - Pass-through catch-all for other V
//
// A 3-input NAND combines the output of each to form a clock to B4.
//
// B3..1 are cleared during vertical reset, or during horizontal reset if not
// in "DMA" mode.  (Note: in a real system, B0 is passed through from DA0, here
// it is cleared too).

static void vcounter_set_b3_0(struct MC6883_private *sam, unsigned value) {
	bool old_b3 = !!(sam->b3_0 & 8);

	bool is_DMA = (sam->V == 7);

	if (sam->vr || (sam->hr && !is_DMA)) {
		sam->b3_0 = 0;
	} else {
		sam->b3_0 = value & 0xf;
	}

	bool b3 = !!(sam->b3_0 & 8);
	if (sam->vr) {
		sam->xdiv3 = 0;
		sam->xdiv3_out = 0;
		sam->xdiv2 = 0;
		sam->xdiv2_out = 0;
	} else if (b3 != old_b3) {
		if (++sam->xdiv3 >= 3) {
			sam->xdiv3 = 0;
			sam->xdiv3_out = !sam->xdiv3_out;
		}
		if (++sam->xdiv2 >= 2) {
			sam->xdiv2 = 0;
			sam->xdiv2_out = !sam->xdiv2_out;
		}
	}

	// Evaluate the signal forming the clock to B4 in two steps to simulate
	// propagation delays in the SAM that produce address 'glitches'.

	bool clock_b4_xxa = !(!(sam->V & 4) && (sam->V & 1));
	bool clock_b4_xxx = !(b3 && clock_b4_xxa);
	vcounter_set_clock_b4(sam, !(sam->clock_b4_001 && sam->clock_b4_011 && clock_b4_xxx));

	sam->clock_b4_001 = !(sam->xdiv3_out && sam->V == 1);
	sam->clock_b4_011 = !(sam->xdiv2_out && sam->V == 3);
	vcounter_set_clock_b4(sam, !(sam->clock_b4_001 && sam->clock_b4_011 && clock_b4_xxx));
}

static void mc6883_vdg_hsync(struct MC6883 *samp, bool level) {
	struct MC6883_private *sam = (struct MC6883_private *)samp;
	sam->hr = !level;
	vcounter_set_b3_0(sam, sam->b3_0);
}

static void mc6883_vdg_fsync(struct MC6883 *samp, bool level) {
	struct MC6883_private *sam = (struct MC6883_private *)samp;
	sam->vr = !level;
	vcounter_set_b3_0(sam, sam->b3_0);
}

// Called with the number of bytes of video data required.  Any one call will
// provide data up to a limit of the next 16-byte boundary, meaning multiple
// calls may be required.  Updates V to the translated base address of the
// available data, and returns the number of bytes available there.
//
// When the 16-byte boundary is reached, there is a falling edge on the input
// to the X divider (bit 3 transitions from 1 to 0), which may affect its
// output, thus advancing bit 4.  This in turn alters the input to the Y
// divider.

static int mc6883_vdg_bytes(struct MC6883 *samp, int nbytes) {
	struct MC6883_private *sam = (struct MC6883_private *)samp;

	// In fast mode, there's no time to latch video RAM, so just point at
	// whatever was being access by the CPU.  This won't be terribly
	// accurate, as this function is called a lot less frequently than the
	// CPU address changes.
	uint16_t b3_0 = sam->b3_0;
	uint32_t V = (sam->b15_5 << 5) | (sam->b4 << 4) | b3_0;
	if (sam->mpu_rate_fast) {
		samp->Vrow = samp->Zrow;
		samp->Vcol = samp->Zcol;
	} else {
		samp->Vrow = VRAM_TRANSLATE_ROW(V);
		samp->Vcol = VRAM_TRANSLATE_COL(V);
	}

	// Either way, need to advance the VDG address pointer.

	// Simple case is where nbytes takes us to below the next 16-byte
	// boundary.  Need to record any rising edge of bit 3 (as input to X
	// divisor), but it will never fall here, so don't need to check for
	// that.
	if ((b3_0 + nbytes) < 16) {
		vcounter_set_b3_0(sam, b3_0 + nbytes);
		return nbytes;
	}

	// Otherwise we have reached the boundary.  Bit 3 will always provide a
	// falling edge to the X divider, so work through how that affects
	// subsequent address bits.
	nbytes = 16 - b3_0;
	vcounter_set_b3_0(sam, 15);  // in case rising edge of b3 was skipped
	vcounter_set_b3_0(sam, 0);  // falling edge of b3
	return nbytes;
}

// - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - -

static void update_from_register(struct MC6883_private *sam) {
	vcounter_set_b3_0(sam, sam->b3_0);

	int msize = sam->M;
	if (sam->want_785 && msize == 1 && sam->P) {
		// Special-case 16Kx4 selection on '785
		msize = 4;
	}
	sam->ram_row_mask = ram_row_masks[msize];
	sam->ram_col_shift = ram_col_shifts[msize];
	sam->ram_col_mask = ram_col_masks[msize];
	sam->ram_ras1_bit = ram_ras1_bits[msize];
	switch (msize) {
	case 0: // 4K
	case 1: // 16K x 1
		sam->ram_page_bit = 0;
		sam->ram_ras1 = 0x80;
		break;
	default:
	case 2:
	case 3: // 64K
	case 4: // 16K x 4
		sam->ram_page_bit = sam->P ? 0x80 : 0;
		sam->ram_ras1 = 0;
		break;
	}

	sam->mpu_rate_fast = sam->R & 0x2;
	// XXX it isn't as simple as this
	sam->mpu_rate_ad = !sam->TY && (sam->R & 0x1);
}

// - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - -

static const struct debug_feature_field feature_type_mc6883_fields[] = {
	{ .name = "V", .start = 0, .end = 2, .type = &debug_feature_type_uint8 },
	{ .name = "F", .start = 3, .end = 9, .type = &debug_feature_type_uint8 },
	{ .name = "P1", .start = 10, .end = 10, .type = &debug_feature_type_uint8 },
	{ .name = "R", .start = 11, .end = 12, .type = &debug_feature_type_uint8 },
	{ .name = "M", .start = 13, .end = 14, .type = &debug_feature_type_uint8 },
	{ .name = "TY", .start = 15, .end = 15, .type = &debug_feature_type_uint8 },
};

static const struct debug_feature_type feature_type_mc6883 = {
	.type = debug_feature_base_type_struct,
	.id = "mc6883",
	.size = 2,
	.as_struct = {
		.nfields = ARRAY_N_ELEMENTS(feature_type_mc6883_fields),
		.field = feature_type_mc6883_fields
	}
};

static const struct debug_feature_type *feature_types[] = {
	&feature_type_mc6883,
};

static const struct debug_feature_reg feature_regs[] = {
	{ .name = "sam", .bitsize = 16, .type = &feature_type_mc6883, .group = "sam" },
};

static const struct debug_feature mc6883_feature = {
	"uk.org.6809.gdb.mc6883",
	.ntypes = ARRAY_N_ELEMENTS(feature_types), .type = feature_types,
	.nregs = ARRAY_N_ELEMENTS(feature_regs), .reg = feature_regs
};

static uint32_t mc6883_get_register(void *sptr, int n) {
	struct MC6883_private *sam = sptr;

	if (n != 0)
		return (uint32_t)-1;

	unsigned v = sam->V & 7;
	v |= (sam->F & 0xfe00) >> 6;
	v |= (sam->P ? 0x0400 : 0);
	v |= (sam->R << 11);
	v |= (sam->M << 13);
	v |= (sam->TY ? 0x8000 : 0);
	return v;
}

static void mc6883_set_register(void *sptr, int n, uint32_t v) {
	struct MC6883_private *sam = sptr;

	if (n != 0)
		return;

	sam->V = v & 7;
	sam->F = (v << 6) & 0xfe00;
	sam->P = (v >> 10) & 1;
	sam->R = (v >> 11) & 3;
	sam->M = (v >> 13) & 3;
	sam->TY = (v >> 15) & 1;
	update_from_register(sam);
}
