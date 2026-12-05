/* SAMx8 512K SRAM expansion.
 *
 * Copyright 2025-2026 Ciaran Anscomb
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
 * - SAMx8 VHDL 2.x code, Ciaran Anscomb
 *   Which in turn references the Motorola SAM documentation and prerelease SAM
 *   schematic [moto79].
 */

#include "top-config.h"

#include <assert.h>
#include <stdint.h>
#include <stdlib.h>

#include "array.h"
#include "delegate.h"

#include "events.h"
#include "logging.h"
#include "mc6883.h"
#include "part.h"
#include "ram.h"
#include "serialise.h"

// - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - -

struct SAMx8_private {
	struct MC6883 public;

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

	// F: VDG address offset.  Specifies bits 18 downto 5 of the video RAM
	// base address.
	uint32_t F;

	// TASK: Task selection.
	bool TASK;

        // R: MPU rate.
        bool R;

	// TY: Map type.  0 selects 32K RAM, 32K ROM.  1 selects 64K RAM.
	bool TY;

	// -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- --
	// -- Timing

	bool mpu_rate_fast;
	bool running_fast;
	bool extend_slow_cycle;

	// -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- --
	// -- VDG

	// Counters, dividers

        bool hr;  // horizontal reset
        bool vr;  // vertical reset

        // Address counter (B) divided into three sections
        unsigned b18_5;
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
	// SAMx8-specific stuff

	// COMMON flags
	// Bit 0: $f000--$feff, $ffe0--$ffff common
	// Bit 1: $e000--$efff common
	uint_fast8_t COMMON;

	// 2 * 4 banks of 16K
	uint8_t page_map[8];

};

#define SAMX8_SER_PAGE_MAP      (39)
#define SAMX8_SER_OLD_CLR_MODE  (19)
#define SAMX8_SER_OLD_VC_B15_5  (20)
#define SAMX8_SER_OLD_VC_B4     (21)
#define SAMX8_SER_OLD_VC_B3_0   (22)
#define SAMX8_SER_OLD_VC_YDIV4  (23)
#define SAMX8_SER_OLD_VC_YDIV3  (24)
#define SAMX8_SER_OLD_VC_YDIV2  (25)
#define SAMX8_SER_OLD_VC_XDIV3  (26)
#define SAMX8_SER_OLD_VC_XDIV2  (27)
#define SAMX8_SER_OLD_VPREV     (36)

static struct ser_struct ser_struct_samx8[] = {
	// Old values translated on read:
	SER_ID_STRUCT_UNHANDLED(SAMX8_SER_OLD_CLR_MODE),
	SER_ID_STRUCT_UNHANDLED(SAMX8_SER_OLD_VC_B15_5),
	SER_ID_STRUCT_UNHANDLED(SAMX8_SER_OLD_VC_B4),
	SER_ID_STRUCT_UNHANDLED(SAMX8_SER_OLD_VC_B3_0),
	SER_ID_STRUCT_UNHANDLED(SAMX8_SER_OLD_VC_YDIV4),
	SER_ID_STRUCT_UNHANDLED(SAMX8_SER_OLD_VC_YDIV3),
	SER_ID_STRUCT_UNHANDLED(SAMX8_SER_OLD_VC_YDIV2),
	SER_ID_STRUCT_UNHANDLED(SAMX8_SER_OLD_VC_XDIV3),
	SER_ID_STRUCT_UNHANDLED(SAMX8_SER_OLD_VC_XDIV2),
	SER_ID_STRUCT_UNHANDLED(SAMX8_SER_OLD_VPREV),

	SER_ID_STRUCT_ELEM(1, struct MC6883, S),
	SER_ID_STRUCT_ELEM(32, struct MC6883, Zrow),
	SER_ID_STRUCT_ELEM(33, struct MC6883, Zcol),
	SER_ID_STRUCT_ELEM(34, struct MC6883, Vrow),
	SER_ID_STRUCT_ELEM(35, struct MC6883, Vcol),
	SER_ID_STRUCT_ELEM(37, struct MC6883, nWE),
	SER_ID_STRUCT_ELEM(4, struct MC6883, RAS0),
	SER_ID_STRUCT_ELEM(31, struct MC6883, RAS1),

	SER_ID_STRUCT_ELEM(13, struct SAMx8_private, mpu_rate_fast),
	SER_ID_STRUCT_ELEM(15, struct SAMx8_private, running_fast),
	SER_ID_STRUCT_ELEM(16, struct SAMx8_private, extend_slow_cycle),

	SER_ID_STRUCT_ELEM(17, struct SAMx8_private, V),
	SER_ID_STRUCT_ELEM(18, struct SAMx8_private, F),
	SER_ID_STRUCT_ELEM(29, struct SAMx8_private, R),
	SER_ID_STRUCT_ELEM(6, struct SAMx8_private, TY),

	SER_ID_STRUCT_ELEM(40, struct SAMx8_private, b18_5),
	SER_ID_STRUCT_ELEM(41, struct SAMx8_private, b4),
	SER_ID_STRUCT_ELEM(42, struct SAMx8_private, b3_0),
	SER_ID_STRUCT_ELEM(43, struct SAMx8_private, xdiv3),
	SER_ID_STRUCT_ELEM(44, struct SAMx8_private, xdiv3_out),
	SER_ID_STRUCT_ELEM(45, struct SAMx8_private, xdiv2),
	SER_ID_STRUCT_ELEM(46, struct SAMx8_private, xdiv2_out),
	SER_ID_STRUCT_ELEM(47, struct SAMx8_private, clock_b4_001),
	SER_ID_STRUCT_ELEM(48, struct SAMx8_private, clock_b4_011),
	SER_ID_STRUCT_ELEM(49, struct SAMx8_private, clock_b4),
	SER_ID_STRUCT_ELEM(50, struct SAMx8_private, ydiv12),
	SER_ID_STRUCT_ELEM(51, struct SAMx8_private, ydiv12_out),
	SER_ID_STRUCT_ELEM(52, struct SAMx8_private, ydiv3),
	SER_ID_STRUCT_ELEM(53, struct SAMx8_private, ydiv3_out),
	SER_ID_STRUCT_ELEM(54, struct SAMx8_private, ydiv2),
	SER_ID_STRUCT_ELEM(55, struct SAMx8_private, ydiv2_out),
	SER_ID_STRUCT_ELEM(56, struct SAMx8_private, clock_b5_000),
	SER_ID_STRUCT_ELEM(57, struct SAMx8_private, clock_b5_010),
	SER_ID_STRUCT_ELEM(58, struct SAMx8_private, clock_b5_100),
	SER_ID_STRUCT_ELEM(59, struct SAMx8_private, clock_b5),

	SER_ID_STRUCT_ELEM(38, struct SAMx8_private, COMMON),
	SER_ID_STRUCT_UNHANDLED(SAMX8_SER_PAGE_MAP),
};

static bool samx8_read_elem(void *sptr, struct ser_handle *sh, int tag);
static bool samx8_write_elem(void *sptr, struct ser_handle *sh, int tag);

static const struct ser_struct_data samx8_ser_struct_data = {
	.elems = ser_struct_samx8,
	.num_elems = ARRAY_N_ELEMENTS(ser_struct_samx8),
	.read_elem = samx8_read_elem,
	.write_elem = samx8_write_elem,
};

static void update_from_register(struct SAMx8_private *);

// - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - -

// SAM part creation

static struct part *samx8_allocate(void);
static void samx8_initialise(struct part *p, void *options);
static bool samx8_finish(struct part *p);

static void samx8_reset(struct MC6883 *);
static int samx8_mem_cycle(void *, bool RnW, uint16_t A);
static unsigned samx8_decode(struct MC6883 *, bool RnW, uint16_t A);
static void samx8_vdg_hsync(struct MC6883 *, bool level);
static void samx8_vdg_fsync(struct MC6883 *, bool level);
static int samx8_vdg_bytes(struct MC6883 *, int nbytes);

static const struct partdb_entry_funcs samx8_funcs = {
	.allocate = samx8_allocate,
	.initialise = samx8_initialise,
	.finish = samx8_finish,

	.ser_struct_data = &samx8_ser_struct_data,

	.is_a = mc6883_is_a,
};

const struct partdb_entry samx8_part = { .name = "SAMx8", .description = "Teipen Mwnci | SAMx8", .funcs = &samx8_funcs };

// 0. SAM-equivalent register (16-bit)
// 1. SAMx8 struct (16-bit)
static const struct debug_feature samx8_feature;
static const struct debug_feature *features[] = { &samx8_feature };
static uint32_t samx8_get_register(void *sptr, int n);
static void samx8_set_register(void *sptr, int n, uint32_t v);
#ifdef WANT_GDB_TARGET
static int samx8_get_register_composite(void *sptr, int n, unsigned dsize, uint8_t *dest);
static int samx8_set_register_composite(void *sptr, int n, unsigned ssize, const uint8_t *src);
#endif

static struct part *samx8_allocate(void) {
	struct SAMx8_private *sam = part_new(sizeof(*sam));
	struct MC6883 *samp = &sam->public;
	struct part *p = &samp->part;

	*sam = (struct SAMx8_private){0};

	//sam->public.cpu_cycle = DELEGATE_DEFAULT3(void, int, bool, uint16);
	sam->public.vdg_update = DELEGATE_DEFAULT0(void);

	samp->reset = samx8_reset;
	samp->mem_cycle = samx8_mem_cycle;
	samp->decode = samx8_decode;
	samp->vdg_hsync = samx8_vdg_hsync;
	samp->vdg_fsync = samx8_vdg_fsync;
	samp->vdg_bytes = samx8_vdg_bytes;

	samp->debug.part.nfeatures = ARRAY_N_ELEMENTS(features);
	samp->debug.part.feature = features;
	samp->debug.part.get_register = DELEGATE_AS1(uint32, int, samx8_get_register, sam);
	samp->debug.part.set_register = DELEGATE_AS2(void, int, uint32, samx8_set_register, sam);
#ifdef WANT_GDB_TARGET
	samp->debug.part.get_register_composite = DELEGATE_AS3(int, int, unsigned, uint8p, samx8_get_register_composite, sam);
	samp->debug.part.set_register_composite = DELEGATE_AS3(int, int, unsigned, cuint8p, samx8_set_register_composite, sam);
#endif

	return p;
}

static void samx8_initialise(struct part *p, void *options) {
	(void)options;

	struct ram_config ram_config = {
		.d_width = 8,
		.organisation = RAM_ORG(19, 19, 0),
	};
	struct ram *ram = (struct ram *)part_create("ram", &ram_config);
	ram_add_bank(ram, 0);
	part_add_component(p, (struct part *)ram, "RAM");
}

static bool samx8_finish(struct part *p) {
	struct SAMx8_private *sam = (struct SAMx8_private *)p;

	// Find attached parts
	sam->public.RAM = (struct ram *)part_component_by_id_is_a(p, "RAM", "ram");

	if (sam->public.RAM == NULL) {
		return 0;
	}

	// RAM
	ram_report(sam->public.RAM, "samx8", "SRAM");

	update_from_register(sam);
	return 1;
}

// - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - -

static bool samx8_read_elem(void *sptr, struct ser_handle *sh, int tag) {
	struct SAMx8_private *sam = sptr;
	switch (tag) {
	case SAMX8_SER_PAGE_MAP:
		for (int i = 0; i < 8; ++i) {
			sam->page_map[i] = ser_read_uint8(sh);
		}
		break;

	case SAMX8_SER_OLD_CLR_MODE:
	case SAMX8_SER_OLD_VPREV:
		break;

	case SAMX8_SER_OLD_VC_B15_5:
	case SAMX8_SER_OLD_VC_B4:
	case SAMX8_SER_OLD_VC_B3_0:
	case SAMX8_SER_OLD_VC_YDIV4:
	case SAMX8_SER_OLD_VC_YDIV3:
	case SAMX8_SER_OLD_VC_YDIV2:
	case SAMX8_SER_OLD_VC_XDIV3:
	case SAMX8_SER_OLD_VC_XDIV2:
		// these used to be substructs, skip the whole thing:
		while (!ser_error(sh) && ser_read_tag(sh) > 0);
		return !ser_error(sh);

	default:
		return 0;
	}
	return 1;
}

static bool samx8_write_elem(void *sptr, struct ser_handle *sh, int tag) {
	struct SAMx8_private *sam = sptr;
	switch (tag) {
	case SAMX8_SER_PAGE_MAP:
		ser_write_tag(sh, tag, 8);
		for (int i = 0; i < 8; ++i) {
			ser_write_uint8_untagged(sh, sam->page_map[i]);
		}
		ser_write_close_tag(sh);
		break;

	case SAMX8_SER_OLD_CLR_MODE:
	case SAMX8_SER_OLD_VC_B15_5:
	case SAMX8_SER_OLD_VC_B4:
	case SAMX8_SER_OLD_VC_B3_0:
	case SAMX8_SER_OLD_VC_YDIV4:
	case SAMX8_SER_OLD_VC_YDIV3:
	case SAMX8_SER_OLD_VC_YDIV2:
	case SAMX8_SER_OLD_VC_XDIV3:
	case SAMX8_SER_OLD_VC_XDIV2:
	case SAMX8_SER_OLD_VPREV:
		break;

	default:
		return 0;
	}
	return 1;
}

// - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - -

void samx8_reset(struct MC6883 *samp) {
	struct SAMx8_private *sam = (struct SAMx8_private *)samp;

	sam->V = 0;
	sam->F = 0;
	sam->COMMON = 0;
	sam->R = 0;
	sam->TY = 0;
	samx8_vdg_fsync(samp, 1);
	sam->running_fast = 0;
	sam->extend_slow_cycle = 0;
	sam->page_map[0] = 0;
	sam->page_map[1] = 1;
	sam->page_map[2] = 2;
	sam->page_map[3] = 3;
	sam->page_map[4] = 2;
	sam->page_map[5] = 3;
	sam->page_map[6] = 2;
	sam->page_map[7] = 3;
}

// The primary function of the SAM: translates an address (A) plus Read/!Write
// flag (RnW) into an S value and RAM address (Z).  Writes to the SAM control
// register will update the internal configuration.  The CPU delegate is called
// with the number of (SAM) cycles elapsed, RnW flag and translated address.

static uint8_t const io_S[8] = { 4, 5, 6, 7, 7, 7, 7, 2 };
static uint8_t const data_S[8] = { 7, 7, 7, 7, 1, 2, 3, 3 };

static int samx8_mem_cycle(void *sptr, bool RnW, uint16_t A) {
	struct MC6883 *samp = sptr;
	struct SAMx8_private *sam = (struct SAMx8_private *)samp;
	int ncycles;
	bool fast_cycle;
	bool want_register_update = 0;

	bool is_FFxx    = ((A >> 8) & 0xff) == 0xff;
	bool is_IO0     = is_FFxx && ((A >> 5) & 0x7) == 0x0;  // FF0x and FF1x
	bool is_IO1     = is_FFxx && ((A >> 4) & 0xf) == 0x2;  // FF2x ONLY
	bool is_FF3x    = is_FFxx && ((A >> 4) & 0xf) == 0x3;  // FF3x ONLY
	bool is_IO2     = is_FFxx && ((A >> 5) & 0x7) == 0x2;  // FF4x and FF5x
	bool is_SAM_REG = is_FFxx && ((A >> 5) & 0x7) == 0x6;  // FFCx and FFDx
	bool is_IRQ_VEC = is_FFxx && ((A >> 5) & 0x7) == 0x7;  // FFEx and FFFx

	bool is_COMMON0 = (sam->COMMON & 1) && ((A >> 12) & 0xf) == 0xf;
	bool is_COMMON1 = (sam->COMMON & 2) && ((A >> 12) & 0xf) == 0xe;
	bool is_COMMON = (is_COMMON0 || is_COMMON1) && (is_IRQ_VEC || !is_FFxx);
	bool is_8xxx = ((A >> 13) & 0x7) == 0x4;
	bool is_Axxx = ((A >> 13) & 0x7) == 0x5;
	bool is_Cxxx = ((A >> 14) & 0x3) == 0x3 && !is_FFxx;

	bool is_ROM0 = !sam->TY && is_8xxx;
	bool is_ROM1 = !sam->TY && is_Axxx;
	bool is_ROM2 = !sam->TY && is_Cxxx;

	bool is_RAM = !(A & 0x8000) || (sam->TY && !is_FFxx);

	// IO, SAM registers, IRQ vectors
	if (is_IO0) samp->S = 0x4;
	else if (is_IO1) samp->S = 0x5;
	else if (is_IO2) samp->S = 0x6;
	// RAM for COMMON:
	else if (is_COMMON) samp->S = 0x0;
	// ROM1 for IRQ vectors:
	else if (is_IRQ_VEC) samp->S = 0x2;
	else if (is_FFxx) samp->S = 0x7;
	// Upper 32K in map type 0:
	else if (is_ROM0) samp->S = 0x1;
	else if (is_ROM1) samp->S = 0x2;
	else if (is_ROM2) samp->S = 0x3;
	// RAM
	else samp->S = 0x0;

	samp->nWE = is_RAM ? RnW : 1;
	samp->RAS0 = samp->RAS1 = 0;

	fast_cycle = sam->R;

	if (is_SAM_REG && !RnW) {
		if (A <= 0xffc5) {
			// might affect display, so update VDG
			DELEGATE_CALL(samp->vdg_update);
		}
		switch ((A >> 1) & 0xf) {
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
		case 0xa: sam->TASK = A & 0x1; break;
		case 0xb: sam->R = A & 0x1; break;
		case 0xc: sam->R = A & 0x1; break;
		case 0xf: sam->TY = A & 0x1; break;
		default: break;
		}
		want_register_update = 1;
	}

	if (is_FF3x && !RnW) {
		if ((A & 15) < 8) {
			sam->page_map[A & 15] = *samp->CPUD & 0x1f;
		} else if ((A & 15) == 8) {
			sam->F = (sam->F & ~0x7e000) | ((*samp->CPUD & 0x3f) << 13);
		} else if ((A & 15) == 9) {
			sam->F = (sam->F & ~0x01fe0) | (*samp->CPUD << 5);
		} else if ((A & 15) == 15) {
			sam->COMMON = *samp->CPUD & 3;
		}
	}

	if (RnW && is_SAM_REG && ((A >> 1) & 0xf) == 0xa) {
		*samp->CPUD = (*samp->CPUD & ~1) | sam->TASK;
	}

	unsigned bank = (sam->TASK ? 4 : 0) | ((A >> 14) & 0x3);
	unsigned page;
	if (is_COMMON) {
		page = 31 << 14;
	} else {
		page = sam->page_map[bank] << 14;
	}
	samp->RAS0 = is_RAM || is_COMMON;
	samp->RAS1 = 0;
	samp->Zrow = page | (A & 0x3fff);
	samp->Zcol = 0;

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

// Just the address decode from samx8_mem_cycle().  Used to verify that a
// breakpoint refers to ROM.

unsigned samx8_decode(struct MC6883 *samp, bool RnW, uint16_t A) {
	const struct SAMx8_private *sam = (struct SAMx8_private *)samp;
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

// B18..5 are reset to F during vertical reset.

static void vcounter_set_clock_b5(struct SAMx8_private *sam, bool value) {
	bool old_clock_b5 = sam->clock_b5;

	sam->clock_b5 = value;

	if (sam->vr) {
		sam->b18_5 = sam->F >> 5;
	} else if (old_clock_b5 && !sam->clock_b5) {
		// Falling edge of clock input
		sam->b18_5 = (sam->b18_5 + 1) & 0x3fff;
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

static void vcounter_set_clock_b4(struct SAMx8_private *sam, bool value) {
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

static void vcounter_set_b3_0(struct SAMx8_private *sam, unsigned value) {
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

void samx8_vdg_hsync(struct MC6883 *samp, bool level) {
	struct SAMx8_private *sam = (struct SAMx8_private *)samp;
	sam->hr = !level;
	vcounter_set_b3_0(sam, sam->b3_0);
}

void samx8_vdg_fsync(struct MC6883 *samp, bool level) {
	struct SAMx8_private *sam = (struct SAMx8_private *)samp;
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

int samx8_vdg_bytes(struct MC6883 *samp, int nbytes) {
	struct SAMx8_private *sam = (struct SAMx8_private *)samp;

	// SAMx8 supports video in fast mode, so just set the video address
	// and done.
	uint16_t b3_0 = sam->b3_0;
	uint32_t V = (sam->b18_5 << 5) | (sam->b4 << 4) | b3_0;
	samp->Vrow = V;
	samp->Vcol = 0;

	// Need to advance the VDG address pointer.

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

static void update_from_register(struct SAMx8_private *sam) {
	vcounter_set_b3_0(sam, sam->b3_0);

	sam->mpu_rate_fast = sam->R;
}

// - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - -

// Replicate the supported aspects of the original SAM register

static const struct debug_feature_field feature_type_sam_fields[] = {
	{ .name = "V", .start = 0, .end = 2, .type = &debug_feature_type_uint8 },
	{ .name = "F", .start = 3, .end = 9, .type = &debug_feature_type_uint8 },
	{ .name = "TASK", .start = 10, .end = 10, .type = &debug_feature_type_uint8 },
	{ .name = "R", .start = 11, .end = 11, .type = &debug_feature_type_uint8 },
	{ .name = "TY", .start = 15, .end = 15, .type = &debug_feature_type_uint8 },
};

static const struct debug_feature_type feature_type_sam = {
        .type = debug_feature_base_type_struct,
        .id = "sam",
        .size = 2,
        .as_struct = {
                .nfields = ARRAY_N_ELEMENTS(feature_type_sam_fields),
                .field = feature_type_sam_fields
        }
};

static const struct debug_feature_type feature_type_page_bank = {
	.type = debug_feature_base_type_vector,
	.id = "page_bank",
	.size = 4,
	.as_vector = {
		.nelems = 4,
		.type = &debug_feature_type_uint8
	}
};

static const struct debug_feature_type feature_type_page = {
	.type = debug_feature_base_type_vector,
	.id = "page",
	.size = 8,
	.as_vector = {
		.nelems = 2,
		.type = &feature_type_page_bank
	}
};

static const struct debug_feature_type *samx8_feature_types[] = {
        &feature_type_sam,
	&feature_type_page_bank,
	&feature_type_page,
};

static const struct debug_feature_reg samx8_feature_regs[] = {
        { .name = "sam", .bitsize = 16, .type = &feature_type_sam, .group = "sam" },
        { .name = "page", .bitsize = 64, .type = &feature_type_page, .group = "sam" },
        { .name = "f", .bitsize = 16, .type = &debug_feature_type_uint16, .group = "sam" },
        { .name = "common", .bitsize = 8, .type = &debug_feature_type_uint8, .group = "sam" },
};

static const struct debug_feature samx8_feature = {
        "uk.org.6809.gdb.samx8",
        .ntypes = ARRAY_N_ELEMENTS(samx8_feature_types), .type = samx8_feature_types,
        .nregs = ARRAY_N_ELEMENTS(samx8_feature_regs), .reg = samx8_feature_regs
};

static uint32_t samx8_get_register(void *sptr, int n) {
	struct SAMx8_private *sam = sptr;

	uint32_t v = (uint32_t)-1;
	switch (n) {
	default:
		LOG_MOD_ERROR("samx8", "invalid simple register read: %d\n", n);
		break;
	case 0:
		// SAM-equivalent register
		v = sam->V & 7;
		v |= (sam->F & 0xfe00) >> 6;
		v |= (sam->TASK << 10);
		v |= (sam->R << 12);
		v |= (sam->TY << 15);
		break;
	case 2:
		// F
		v = (sam->F >> 5) & 0x3fff;
		break;
	case 3:
		// COMMON
		v = sam->COMMON & 3;
		break;
	}
	return v;
}

static void samx8_set_register(void *sptr, int n, uint32_t v) {
	struct SAMx8_private *sam = sptr;

	switch (n) {
	default:
		LOG_MOD_ERROR("samx8", "invalid simple register write: %d\n", n);
		exit(EXIT_FAILURE);
	case 0:
		// SAM-equivalent register
		sam->V = v & 7;
		sam->F = (sam->F & ~0xfe00) | (((v >> 3) & 0x7f) << 9);
		sam->TASK = (v >> 10) & 1;
		sam->R = (v >> 12) & 1;
		sam->TY = (v >> 15) & 1;
		update_from_register(sam);
		break;
	case 2:
		// F
		sam->F = (v & 0x3fff) << 5;
		break;
	case 3:
		// COMMON
		sam->COMMON = v & 3;
		break;
	}
}

#ifdef WANT_GDB_TARGET

static int samx8_get_register_composite(void *sptr, int n, unsigned dsize, uint8_t *dest) {
	struct SAMx8_private *sam = sptr;
	// error out for any register where get_register() should have been called
	switch (n) {
	default:
		LOG_MOD_ERROR("samx8", "invalid composite register read: %d\n", n);
		exit(EXIT_FAILURE);
	case 1:
		// PAGE
		assert(dsize >= 8);
		for (int i = 0; i < 8; ++i) {
			dest[i] = sam->page_map[i] & 0x1f;
		}
		return 8;
	}
}

static int samx8_set_register_composite(void *sptr, int n, unsigned ssize, const uint8_t *src) {
	struct SAMx8_private *sam = sptr;
	// error out for any register where set_register() should have been called
	switch (n) {
	default:
		LOG_MOD_ERROR("samx8", "invalid composite register write: %d\n", n);
		exit(EXIT_FAILURE);
	case 1:
		// PAGE
		assert(ssize >= 8);
		for (int i = 0; i < 8; ++i) {
			sam->page_map[i] = src[i] & 0x1f;
		}
		return 8;
	}
}

#endif
