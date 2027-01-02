/* CoCo SDC and SDC-2 cartridge.
 *
 * Copyright 2026 Ciaran Anscomb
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

/* Sources:
 *
 * - SDC-2 User Guide
 * - CoCo SDC User Guide
 */

#include "top-config.h"

#ifdef WINDOWS32
#include <direct.h>
#endif

#include <assert.h>
#include <ctype.h>
#include <dirent.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#include "array.h"
#include "blockdev.h"
#include "c-strcase.h"
#include "delegate.h"
#include "messenger.h"
#include "sds.h"
#include "xalloc.h"

#include "cart.h"
#include "logging.h"
#include "machine.h"
#include "part.h"
#include "rombank.h"
#include "romlist.h"
#include "serialise.h"
#include "ui.h"
#include "vdrive.h"
#include "vdisk.h"
#include "wd279x.h"
#include "xconfig.h"
#include "xroar.h"

#define COCOSDC_STATUS_BUSY (0x01)
#define COCOSDC_STATUS_READY (0x02)
#define COCOSDC_STATUS_INVALID (0x04)
#define COCOSDC_STATUS_HARDWARE (0x08)
#define COCOSDC_STATUS_NOT_FOUND (0x10)
#define COCOSDC_STATUS_IN_USE (0x20)
#define COCOSDC_STATUS_WRITE_PROTECT (0x40)
#define COCOSDC_STATUS_FAILED (0x80)

#define COCOSDC_COMMAND_MODE (0x43)
#define COCOSDC_COMMAND_MODE_DRAGON (0x0b)
enum cocosdc_phase {
	COCOSDC_PHASE_IDLE,
	COCOSDC_PHASE_DATA_IN,
	COCOSDC_PHASE_DATA_OUT,
};

struct cocosdc {
	struct cart cart;

	bool sdc2;
	bool dragon_addressing;
	bool command_mode;
	bool ser_mounts_cleared;
	bool ser_raw_mount[4];
	bool ser_restore_pending;
	char *ser_mounted_path[4];
	char *ser_ui_hd_filename[4];
	unsigned phase;
	uint8_t status;
	uint8_t command;
	uint8_t param[3];
	uint8_t version_reply[2];
	bool version_pending[2];
	uint8_t buffer[512];
	unsigned buffer_length;
	unsigned buffer_position;
	bool eight_bit_transfer;
	uint32_t stream_block;
	bool stream_final;
	bool stream_active;

	unsigned latch_old;
	unsigned latch_drive_select;
	bool latch_density;
	bool vdrive_ready;
	bool latch_nmi_enable;
	bool drq_flag;
	bool intrq_flag;
	bool halt_enable;
	unsigned rom_bank;
	uint8_t flash_data;
	int64_t rtc_offset;
	char *card_dir;
	char *card_cwd;
	char *disk_set_dir[4];
	unsigned disk_set_number[4];
	char *directory_pattern;
	bool directory_listing;
	uint8_t *directory_records;
	unsigned directory_count;
	unsigned directory_position;

	struct WD279X *fdc;
	struct vdrive_interface *vdrive_interface;
	struct blkdev *blockdev[4];
	struct vdisk *blockdev_fdc_view[4];
	char *mounted_name[4];
	char *mounted_path[4];
	char *ui_hd_filename[4];
	FILE *mounted_file[4];
	bool raw_mount[4];
	int msgr_client_id;
};

#define COCOSDC_SER_PARAM (13)
#define COCOSDC_SER_BUFFER (14)
#define COCOSDC_SER_RTC_OFFSET (20)
#define COCOSDC_SER_MOUNTED_PATH_0 (21)
#define COCOSDC_SER_MOUNTED_PATH_1 (22)
#define COCOSDC_SER_MOUNTED_PATH_2 (23)
#define COCOSDC_SER_MOUNTED_PATH_3 (24)
#define COCOSDC_SER_DISK_SET_DIR_0 (31)
#define COCOSDC_SER_DISK_SET_DIR_1 (32)
#define COCOSDC_SER_DISK_SET_DIR_2 (33)
#define COCOSDC_SER_DISK_SET_DIR_3 (34)
#define COCOSDC_SER_DIRECTORY_RESTORE (43)
#define COCOSDC_SER_STREAM_BLOCK (44)
#define COCOSDC_SER_UI_HD_FILENAME_0 (52)
#define COCOSDC_SER_UI_HD_FILENAME_1 (53)
#define COCOSDC_SER_UI_HD_FILENAME_2 (54)
#define COCOSDC_SER_UI_HD_FILENAME_3 (55)

static bool cocosdc_read_elem(void *sptr, struct ser_handle *sh, int tag);
static bool cocosdc_write_elem(void *sptr, struct ser_handle *sh, int tag);

static const struct ser_struct ser_struct_cocosdc[] = {
	SER_ID_STRUCT_NEST(1, &cart_ser_struct_data),
	SER_ID_STRUCT_ELEM(2, struct cocosdc, command_mode),
	SER_ID_STRUCT_ELEM(3, struct cocosdc, phase),
	SER_ID_STRUCT_ELEM(4, struct cocosdc, status),
	SER_ID_STRUCT_ELEM(5, struct cocosdc, command),
	SER_ID_STRUCT_ELEM(6, struct cocosdc, latch_drive_select),
	SER_ID_STRUCT_ELEM(7, struct cocosdc, latch_density),
	SER_ID_STRUCT_ELEM(8, struct cocosdc, latch_nmi_enable),
	SER_ID_STRUCT_ELEM(9, struct cocosdc, drq_flag),
	SER_ID_STRUCT_ELEM(10, struct cocosdc, intrq_flag),
	SER_ID_STRUCT_ELEM(11, struct cocosdc, halt_enable),
	SER_ID_STRUCT_ELEM(12, struct cocosdc, rom_bank),
	SER_ID_STRUCT_UNHANDLED(COCOSDC_SER_PARAM),
	SER_ID_STRUCT_UNHANDLED(COCOSDC_SER_BUFFER),
	SER_ID_STRUCT_ELEM(15, struct cocosdc, buffer_length),
	SER_ID_STRUCT_ELEM(16, struct cocosdc, buffer_position),
	SER_ID_STRUCT_ELEM(17, struct cocosdc, eight_bit_transfer),
	SER_ID_STRUCT_ELEM(18, struct cocosdc, flash_data),
	SER_ID_STRUCT_ELEM(19, struct cocosdc, sdc2),
	SER_ID_STRUCT_ELEM(47, struct cocosdc, version_reply[0]),
	SER_ID_STRUCT_ELEM(48, struct cocosdc, version_reply[1]),
	SER_ID_STRUCT_ELEM(49, struct cocosdc, version_pending[0]),
	SER_ID_STRUCT_ELEM(50, struct cocosdc, version_pending[1]),
	SER_ID_STRUCT_UNHANDLED(COCOSDC_SER_RTC_OFFSET),
	SER_ID_STRUCT_ELEM(25, struct cocosdc, card_dir),
	SER_ID_STRUCT_ELEM(26, struct cocosdc, card_cwd),
	SER_ID_STRUCT_ELEM(27, struct cocosdc, raw_mount[0]),
	SER_ID_STRUCT_ELEM(28, struct cocosdc, raw_mount[1]),
	SER_ID_STRUCT_ELEM(29, struct cocosdc, raw_mount[2]),
	SER_ID_STRUCT_ELEM(30, struct cocosdc, raw_mount[3]),
	SER_ID_STRUCT_UNHANDLED(COCOSDC_SER_MOUNTED_PATH_0),
	SER_ID_STRUCT_UNHANDLED(COCOSDC_SER_MOUNTED_PATH_1),
	SER_ID_STRUCT_UNHANDLED(COCOSDC_SER_MOUNTED_PATH_2),
	SER_ID_STRUCT_UNHANDLED(COCOSDC_SER_MOUNTED_PATH_3),
	SER_ID_STRUCT_UNHANDLED(COCOSDC_SER_DISK_SET_DIR_0),
	SER_ID_STRUCT_UNHANDLED(COCOSDC_SER_DISK_SET_DIR_1),
	SER_ID_STRUCT_UNHANDLED(COCOSDC_SER_DISK_SET_DIR_2),
	SER_ID_STRUCT_UNHANDLED(COCOSDC_SER_DISK_SET_DIR_3),
	SER_ID_STRUCT_ELEM(35, struct cocosdc, disk_set_number[0]),
	SER_ID_STRUCT_ELEM(36, struct cocosdc, disk_set_number[1]),
	SER_ID_STRUCT_ELEM(37, struct cocosdc, disk_set_number[2]),
	SER_ID_STRUCT_ELEM(38, struct cocosdc, disk_set_number[3]),
	SER_ID_STRUCT_ELEM(40, struct cocosdc, directory_pattern),
	SER_ID_STRUCT_ELEM(42, struct cocosdc, directory_listing),
	SER_ID_STRUCT_UNHANDLED(COCOSDC_SER_DIRECTORY_RESTORE),
	SER_ID_STRUCT_ELEM(41, struct cocosdc, directory_position),
	SER_ID_STRUCT_ELEM(COCOSDC_SER_STREAM_BLOCK, struct cocosdc, stream_block),
	SER_ID_STRUCT_ELEM(45, struct cocosdc, stream_final),
	SER_ID_STRUCT_ELEM(46, struct cocosdc, stream_active),
	SER_ID_STRUCT_ELEM(51, struct cocosdc, dragon_addressing),
	SER_ID_STRUCT_UNHANDLED(COCOSDC_SER_UI_HD_FILENAME_0),
	SER_ID_STRUCT_UNHANDLED(COCOSDC_SER_UI_HD_FILENAME_1),
	SER_ID_STRUCT_UNHANDLED(COCOSDC_SER_UI_HD_FILENAME_2),
	SER_ID_STRUCT_UNHANDLED(COCOSDC_SER_UI_HD_FILENAME_3),
};

static const struct ser_struct_data cocosdc_ser_struct_data = {
	.elems = ser_struct_cocosdc,
	.num_elems = ARRAY_N_ELEMENTS(ser_struct_cocosdc),
	.read_elem = cocosdc_read_elem,
	.write_elem = cocosdc_write_elem,
};

static struct xconfig_option const cocosdc_options[] = {
	{ XCO_SET_STRING("sdc-dir", struct cocosdc, card_dir) },
};

static const struct xconfig_set cocosdc_option_set = {
	ARRAY_N_ELEMENTS(cocosdc_options),
	cocosdc_options
};

// - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - -

static void cocosdc_config_complete(struct cart_config *cc);
static void cocosdc_load_startup_config(struct cocosdc *sdc);

/* Cart interface */
static uint8_t cocosdc_read(struct cart *c, uint16_t A, bool P2, bool R2, uint8_t D);
static uint8_t cocosdc_write(struct cart *c, uint16_t A, bool P2, bool R2, uint8_t D);
static void cocosdc_reset(struct cart *c, bool hard);
static void cocosdc_detach(struct cart *c);
static void cocosdc_connect_vdrive(struct cocosdc *sdc);
static void cocosdc_ui_set_hd_filename(void *sptr, int tag, void *smsg);
static struct vdisk *cocosdc_make_blockdev_fdc_view(struct cocosdc *sdc,
		unsigned drive, struct blkdev *bd);
static void command_rtc(struct cocosdc *sdc, uint8_t command);

/* Handle signals from WD279x */
static void set_drq(void *sptr, bool value);
static void set_intrq(void *sptr, bool value);

/* Latch and command protocol */
static void latch_write(struct cocosdc *sdc, unsigned D);
static void command_write(struct cocosdc *sdc, uint8_t command);
static uint8_t command_read(struct cocosdc *sdc, unsigned reg);
static uint32_t command_lsn(const struct cocosdc *sdc);
static bool command_read_raw_sector(struct cocosdc *sdc, unsigned drive);
static bool command_write_raw_sector(struct cocosdc *sdc, unsigned drive);
static void command_data_write(struct cocosdc *sdc, unsigned data_reg, uint8_t value);
static uint8_t command_data_read(struct cocosdc *sdc, unsigned data_reg);
static bool command_stream_block(struct cocosdc *sdc);
static sds cocosdc_card_filename(struct cocosdc *sdc, const char *leaf);
static sds cocosdc_card_path(struct cocosdc *sdc, const char *path);
static uint8_t cocosdc_mount_image(struct cocosdc *sdc, unsigned drive,
		const char *leaf, bool raw, bool expand);
static bool cocosdc_wildcard_match(const char *pattern, const char *name);
static void cocosdc_set_mounted_name(struct cocosdc *sdc, unsigned drive,
		const char *leaf);
static bool cocosdc_mount_disk_set_number(struct cocosdc *sdc,
		unsigned drive, unsigned requested);
static bool cocosdc_set_current_directory(struct cocosdc *sdc, const char *path);
static bool cocosdc_start_directory_listing(struct cocosdc *sdc, const char *path);
static bool cocosdc_write_directory_page(struct cocosdc *sdc);
static uint8_t cocosdc_create_directory(struct cocosdc *sdc, const char *path);
static uint8_t cocosdc_delete_path(struct cocosdc *sdc, const char *path);
static uint8_t cocosdc_rename_path(struct cocosdc *sdc, const char *oldpath,
		const char *newpath);
static void cocosdc_load_startup_config(struct cocosdc *sdc);
static void cocosdc_mount_ui_hd(struct cocosdc *sdc, unsigned drive,
		const char *filename);
static bool cocosdc_flush_fdc_view(struct cocosdc *sdc, unsigned drive);
static uint8_t cocosdc_create_and_mount_image(struct cocosdc *sdc,
		unsigned drive, const char *path);

// - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - -

// CoCo SDC/SDC-2 part creation

static struct part *cocosdc_allocate(void);
static void cocosdc_initialise(struct part *p, void *options);
static bool cocosdc_finish(struct part *p);
static void cocosdc_free(struct part *p);

static bool cocosdc_read_elem(void *sptr, struct ser_handle *sh, int tag) {
	struct cocosdc *sdc = sptr;
	uint8_t *dst = NULL;
	switch (tag) {
	case COCOSDC_SER_PARAM:
		dst = sdc->param;
		ser_read_array_uint8(sh, &dst, ARRAY_N_ELEMENTS(sdc->param));
		break;
	case COCOSDC_SER_BUFFER:
		dst = sdc->buffer;
		ser_read_array_uint8(sh, &dst, ARRAY_N_ELEMENTS(sdc->buffer));
		break;
	case COCOSDC_SER_RTC_OFFSET: {
		uint8_t data[8] = {0};
		uint8_t *p = data;
		ser_read_array_uint8(sh, &p, sizeof(data));
		uint64_t value = 0;
		for (unsigned i = 0; i < sizeof(data); i++) {
			value |= (uint64_t)data[i] << (i * 8);
		}
		sdc->rtc_offset = (int64_t)value;
		break;
	}
	case COCOSDC_SER_MOUNTED_PATH_0:
	case COCOSDC_SER_MOUNTED_PATH_1:
	case COCOSDC_SER_MOUNTED_PATH_2:
	case COCOSDC_SER_MOUNTED_PATH_3: {
		unsigned drive = tag - COCOSDC_SER_MOUNTED_PATH_0;
		// Defer reopening until finish(): the FDC subpart does
		// not exist yet while fields are being read, and
		// mounting now dereferences it.
		sdc->ser_restore_pending = 1;
		free(sdc->ser_mounted_path[drive]);
		sdc->ser_mounted_path[drive] = ser_read_string(sh);
		break;
	}
	case COCOSDC_SER_DISK_SET_DIR_0:
	case COCOSDC_SER_DISK_SET_DIR_1:
	case COCOSDC_SER_DISK_SET_DIR_2:
	case COCOSDC_SER_DISK_SET_DIR_3: {
		unsigned drive = tag - COCOSDC_SER_DISK_SET_DIR_0;
		free(sdc->disk_set_dir[drive]);
		sdc->disk_set_dir[drive] = ser_read_string(sh);
		break;
	}
	case COCOSDC_SER_UI_HD_FILENAME_0:
	case COCOSDC_SER_UI_HD_FILENAME_1:
	case COCOSDC_SER_UI_HD_FILENAME_2:
	case COCOSDC_SER_UI_HD_FILENAME_3: {
		unsigned drive = tag - COCOSDC_SER_UI_HD_FILENAME_0;
		sdc->ser_restore_pending = 1;
		free(sdc->ser_ui_hd_filename[drive]);
		sdc->ser_ui_hd_filename[drive] = ser_read_string(sh);
		break;
	}
	case COCOSDC_SER_DIRECTORY_RESTORE:
		(void)ser_read_uint8(sh);
		if (sdc->directory_listing && sdc->directory_pattern) {
			sdc->directory_listing = 0;
			(void)cocosdc_start_directory_listing(sdc,
					sdc->directory_pattern);
		}
		break;
	default:
		return 0;
	}
	return 1;
}

static bool cocosdc_write_elem(void *sptr, struct ser_handle *sh, int tag) {
	struct cocosdc *sdc = sptr;
	switch (tag) {
	case COCOSDC_SER_PARAM:
		ser_write_array_uint8(sh, tag, sdc->param, ARRAY_N_ELEMENTS(sdc->param));
		break;
	case COCOSDC_SER_BUFFER:
		ser_write_array_uint8(sh, tag, sdc->buffer, ARRAY_N_ELEMENTS(sdc->buffer));
		break;
	case COCOSDC_SER_RTC_OFFSET: {
		uint8_t data[8];
		uint64_t value = (uint64_t)sdc->rtc_offset;
		for (unsigned i = 0; i < sizeof(data); i++) {
			data[i] = value >> (i * 8);
		}
		ser_write_array_uint8(sh, tag, data, sizeof(data));
		break;
	}
	case COCOSDC_SER_MOUNTED_PATH_0:
	case COCOSDC_SER_MOUNTED_PATH_1:
	case COCOSDC_SER_MOUNTED_PATH_2:
	case COCOSDC_SER_MOUNTED_PATH_3: {
		unsigned drive = tag - COCOSDC_SER_MOUNTED_PATH_0;
		cocosdc_flush_fdc_view(sdc, drive);
		ser_write_string(sh, tag, sdc->mounted_path[drive]);
		break;
	}
	case COCOSDC_SER_DISK_SET_DIR_0:
	case COCOSDC_SER_DISK_SET_DIR_1:
	case COCOSDC_SER_DISK_SET_DIR_2:
	case COCOSDC_SER_DISK_SET_DIR_3: {
		unsigned drive = tag - COCOSDC_SER_DISK_SET_DIR_0;
		ser_write_string(sh, tag, sdc->disk_set_dir[drive]);
		break;
	}
	case COCOSDC_SER_UI_HD_FILENAME_0:
	case COCOSDC_SER_UI_HD_FILENAME_1:
	case COCOSDC_SER_UI_HD_FILENAME_2:
	case COCOSDC_SER_UI_HD_FILENAME_3: {
		unsigned drive = tag - COCOSDC_SER_UI_HD_FILENAME_0;
		ser_write_string(sh, tag, sdc->ui_hd_filename[drive]);
		break;
	}
	case COCOSDC_SER_DIRECTORY_RESTORE:
		ser_write_uint8(sh, tag, 0);
		break;
	default:
		return 0;
	}
	return 1;
}

static const struct partdb_entry_funcs cocosdc_funcs = {
	.allocate = cocosdc_allocate,
	.initialise = cocosdc_initialise,
	.finish = cocosdc_finish,
	.free = cocosdc_free,
	.ser_struct_data = &cocosdc_ser_struct_data,
	.is_a = dragon_cart_is_a,
};

const struct cart_partdb_entry cocosdc_part = { .partdb_entry = { .name = "cocosdc", .description = "Darren Atkinson | CoCo SDC", .funcs = &cocosdc_funcs }, .config_complete = cocosdc_config_complete };
const struct cart_partdb_entry sdc2_part = { .partdb_entry = { .name = "sdc2", .description = "Darren Atkinson | SDC-2", .funcs = &cocosdc_funcs }, .config_complete = cocosdc_config_complete };

static bool is_dragon_architecture(const char *architecture) {
	return architecture && strncmp(architecture, "dragon", 6) == 0;
}

static struct part *cocosdc_allocate(void) {
	struct cocosdc *sdc = part_new(sizeof(*sdc));
	struct cart *c = &sdc->cart;

	*sdc = (struct cocosdc){0};
	cart_rom_init(c);

	c->detach = cocosdc_detach;
	c->read = cocosdc_read;
	c->write = cocosdc_write;
	c->reset = cocosdc_reset;
	return &c->part;
}

static void cocosdc_initialise(struct part *p, void *options) {
	struct cocosdc *sdc = (struct cocosdc *)p;
	struct cart_config *cc = options;
	assert(cc != NULL);

	cart_rom_initialise(p, options);
	xconfig_parse_list_struct(&cocosdc_option_set, cc->opts, sdc);
	sdc->sdc2 = strcmp(p->partdb->name, "sdc2") == 0;
	sdc->dragon_addressing = is_dragon_architecture(
			xroar.machine_config ? xroar.machine_config->architecture : NULL);

	const char *fdc_name = sdc->dragon_addressing ? "WD2797" : "WD2793";
	char fdc_option[] = "WD2793";
	if (sdc->dragon_addressing) {
		strcpy(fdc_option, "WD2797");
	}
	part_add_component(p, part_create(fdc_name, fdc_option), "FDC");
}

static int load_rom_slot(struct rombank *rom, unsigned slot, const char *name) {
	if (!name) {
		return 0;
	}
	sds filename = romlist_find(name);
	int loaded = 0;
	if (filename) {
		loaded = rombank_load_image(rom, slot, filename, 0);
	}
	sdsfree(filename);
	return loaded;
}

static bool cocosdc_finish(struct part *p) {
	struct cocosdc *sdc = (struct cocosdc *)p;
	struct cart *c = &sdc->cart;

	const char *fdc_name = sdc->dragon_addressing ? "WD2797" : "WD2793";
	sdc->fdc = (struct WD279X *)part_component_by_id_is_a(p, "FDC", fdc_name);
	if (!sdc->fdc) {
		// Snapshot written before dragon_addressing was
		// serialized: derive it from the restored FDC type.
		sdc->fdc = (struct WD279X *)part_component_by_id_is_a(p,
				"FDC", sdc->dragon_addressing ? "WD2793" : "WD2797");
		if (sdc->fdc) {
			sdc->dragon_addressing = !sdc->dragon_addressing;
		}
	}
	if (!sdc->fdc) {
		return 0;
	}

	c->ROM = rombank_new(8, 16384, 8);
	struct cart_config *cc = c->config;
	if (cc->rom) {
		load_rom_slot(c->ROM, 0, cc->rom);
	} else {
		load_rom_slot(c->ROM, 0, sdc->sdc2 ? "@sdc2" : "@cocosdc");
	}
	if (cc->rom2) {
		load_rom_slot(c->ROM, 1, cc->rom2);
	} else {
		load_rom_slot(c->ROM, 1, "@rsdos");
	}
	if (sdc->dragon_addressing) {
		if (sdc->sdc2) {
			load_rom_slot(c->ROM, 2, "@dragondos_compat");
		} else {
			load_rom_slot(c->ROM, 4, "dplus-sdc");
			load_rom_slot(c->ROM, 5, "@dragondos_compat");
		}
	}

	rombank_report(c->ROM, "cocosdc", sdc->sdc2 ? "SDC-2 ROM" : "CoCo SDC ROM");
	sdc->msgr_client_id = messenger_client_register();
	ui_messenger_join_group(sdc->msgr_client_id, ui_tag_hd_filename,
			MESSENGER_NOTIFY_DELEGATE(cocosdc_ui_set_hd_filename, sdc));
	if (sdc->card_dir && *sdc->card_dir) {
		LOG_MOD_DEBUG(1, "cocosdc", "SD card root: %s\n", sdc->card_dir);
	}
	if (sdc->ser_restore_pending) {
		sdc->ser_restore_pending = 0;
		// Snapshot mounts replace any STARTUP.CFG mounts made
		// by a hard reset preceding the load.  Preserve the
		// restored disk-set state across the remounts.
		char *disk_set_dir[4];
		unsigned disk_set_number[4];
		bool raw_mount[4];
		for (unsigned i = 0; i < 4; i++) {
			disk_set_dir[i] = sdc->disk_set_dir[i];
			sdc->disk_set_dir[i] = NULL;
			disk_set_number[i] = sdc->disk_set_number[i];
			raw_mount[i] = sdc->raw_mount[i];
			(void)cocosdc_mount_image(sdc, i, "", 0, 0);
		}
		for (unsigned i = 0; i < 4; i++) {
			char *name = sdc->ser_mounted_path[i];
			sdc->ser_mounted_path[i] = NULL;
			if (name && *name &&
			    cocosdc_mount_image(sdc, i, name,
						raw_mount[i], 0) != 0) {
				LOG_MOD_WARN("cocosdc",
					"snapshot mount failed: %s\n", name);
			}
			free(name);
		}
		for (unsigned i = 0; i < 4; i++) {
			char *name = sdc->ser_ui_hd_filename[i];
			sdc->ser_ui_hd_filename[i] = NULL;
			if (name && *name) {
				cocosdc_mount_ui_hd(sdc, i, name);
				if (!sdc->ui_hd_filename[i]) {
					LOG_MOD_WARN("cocosdc",
						"snapshot UI mount failed: %s\n",
						name);
				}
			}
			free(name);
			free(sdc->disk_set_dir[i]);
			sdc->disk_set_dir[i] = disk_set_dir[i];
			sdc->disk_set_number[i] = disk_set_number[i];
		}
	}
	return cart_finish(p);
}

static void cocosdc_free(struct part *p) {
	struct cocosdc *sdc = (struct cocosdc *)p;
	// Detach first: cocosdc_detach() disconnects the vdrive
	// interface and FDC, so both must still be valid.
	cart_rom_free(p);
	for (unsigned i = 0; i < 4; i++) {
		cocosdc_flush_fdc_view(sdc, i);
		if (sdc->vdrive_interface && sdc->blockdev_fdc_view[i] ==
		    vdrive_disk_in_drive(sdc->vdrive_interface, i)) {
			vdrive_eject_disk(sdc->vdrive_interface, i);
		}
		if (sdc->blockdev[i]) {
			bd_close(sdc->blockdev[i]);
		}
		free(sdc->mounted_name[i]);
		free(sdc->mounted_path[i]);
		free(sdc->ui_hd_filename[i]);
		if (sdc->mounted_file[i]) {
			fclose(sdc->mounted_file[i]);
		}
		free(sdc->ser_mounted_path[i]);
		free(sdc->ser_ui_hd_filename[i]);
		free(sdc->disk_set_dir[i]);
	}
	free(sdc->directory_pattern);
	messenger_client_unregister(sdc->msgr_client_id);
	vdrive_interface_free(sdc->vdrive_interface);
	free(sdc->card_dir);
	free(sdc->card_cwd);
	free(sdc->directory_records);
}

// - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - -

static void cocosdc_config_complete(struct cart_config *cc) {
	if (!cc->rom_dfn && !cc->rom) {
		cc->rom = xstrdup(
				cc->type && strcmp(cc->type, "sdc2") == 0 ? "@sdc2" : "@cocosdc");
	}
	if (!cc->description) {
		cc->description = xstrdup(
				cc->type && strcmp(cc->type, "sdc2") == 0 ? "SDC-2" : "CoCo SDC");
	}
}

// Drive every output line this cartridge can assert back to false.
// Machine reset clears CPU state, but a cartridge reset or detach on
// its own, MPI per-slot masks, and CoCo 3 GIME IL0 are not covered
// by that, so deassert explicitly through our own delegates only.
static void cocosdc_deassert_signals(struct cocosdc *sdc) {
	DELEGATE_CALL((&sdc->cart)->signal_nmi, 0);
	DELEGATE_CALL((&sdc->cart)->signal_firq, 0);
	DELEGATE_CALL((&sdc->cart)->signal_halt, 0);
}

static void cocosdc_reset(struct cart *c, bool hard) {
	struct cocosdc *sdc = (struct cocosdc *)c;
	cart_rom_reset(c, hard);
	wd279x_reset(sdc->fdc);
	sdc->command_mode = 0;
	sdc->phase = COCOSDC_PHASE_IDLE;
	sdc->status = 0;
	sdc->buffer_position = sdc->buffer_length = 0;
	sdc->stream_active = 0;
	sdc->version_pending[0] = sdc->version_pending[1] = 0;
	sdc->rom_bank = !sdc->sdc2 && sdc->dragon_addressing ? 4 : 0;
	sdc->flash_data = 0;
	if (hard) {
		sdc->ser_mounts_cleared = 0;
		free(sdc->card_cwd);
		sdc->card_cwd = xstrdup("");
		free(sdc->directory_records);
		sdc->directory_records = NULL;
		free(sdc->directory_pattern);
		sdc->directory_pattern = NULL;
		sdc->directory_listing = 0;
		sdc->directory_count = 0;
		sdc->directory_position = 0;
		// Like the real controller at power-on, start with
		// nothing mounted except what STARTUP.CFG names.
		// Explicit UI hard-disk mounts (-load-hd) are host
		// configuration, not controller state, so they are
		// reapplied afterwards and win over STARTUP.CFG.
		char *ui_hd_filename[4];
		for (unsigned i = 0; i < 4; i++) {
			ui_hd_filename[i] = sdc->ui_hd_filename[i];
			sdc->ui_hd_filename[i] = NULL;
			(void)cocosdc_mount_image(sdc, i, "", 0, 0);
		}
		cocosdc_load_startup_config(sdc);
		for (unsigned i = 0; i < 4; i++) {
			if (ui_hd_filename[i]) {
				cocosdc_mount_ui_hd(sdc, i, ui_hd_filename[i]);
				free(ui_hd_filename[i]);
			}
		}
	}
	sdc->drq_flag = sdc->intrq_flag = 0;
	sdc->latch_old = -1;
	sdc->latch_drive_select = -1;
	latch_write(sdc, 0);
	cocosdc_deassert_signals(sdc);
}

static void cocosdc_detach(struct cart *c) {
	struct cocosdc *sdc = (struct cocosdc *)c;
	cocosdc_deassert_signals(sdc);
	vdrive_disconnect(sdc->vdrive_interface);
	wd279x_disconnect(sdc->fdc);
	cart_rom_detach(c);
}

static bool cocosdc_same_file(const char *a, const char *b) {
	struct stat sta, stb;
	if (!a || !b || stat(a, &sta) != 0 || stat(b, &stb) != 0) {
		return 0;
	}
	if (sta.st_ino && stb.st_ino) {
		return sta.st_dev == stb.st_dev && sta.st_ino == stb.st_ino;
	}
	return c_strcasecmp(a, b) == 0;
}

static bool cocosdc_file_in_use(struct cocosdc *sdc, unsigned drive,
		const char *filename) {
	for (unsigned other = 0; other < 4; other++) {
		if (other == drive) {
			continue;
		}
		if (cocosdc_same_file(filename, sdc->ui_hd_filename[other])) {
			return 1;
		}
		const char *mounted = sdc->mounted_path[other];
		if (mounted && *mounted) {
			sds other_filename = cocosdc_card_filename(sdc, mounted);
			bool same = other_filename &&
				cocosdc_same_file(filename, other_filename);
			sdsfree(other_filename);
			if (same) {
				return 1;
			}
		}
	}
	return 0;
}

// Retained handle for stream/raw file-byte access.  Streaming
// counts blocks from the start of the file, headers included
// (SDC-2 guide), so it must not go through logical disk reads;
// retaining the handle keeps the mounted file's identity if the
// path is later replaced or deleted.
static FILE *cocosdc_open_mounted_file(const char *filename) {
	FILE *f = fopen(filename, "r+b");
	if (!f) {
		f = fopen(filename, "rb");
	}
	return f;
}

static void cocosdc_mount_ui_hd(struct cocosdc *sdc, unsigned drive,
		const char *filename) {
	if (filename && cocosdc_file_in_use(sdc, drive, filename)) {
		LOG_MOD_WARN("cocosdc",
				"%s already in use in another drive\n",
				filename);
		return;
	}
	struct blkdev *bd = NULL;
	if (filename) {
		bd = bd_open(filename);
		if (!bd) {
			return;
		}
	}
	struct vdisk *view = bd ?
		cocosdc_make_blockdev_fdc_view(sdc, drive, bd) : NULL;
	FILE *file = bd ? cocosdc_open_mounted_file(filename) : NULL;
	cocosdc_flush_fdc_view(sdc, drive);
	if (sdc->blockdev[drive]) {
		bd_close(sdc->blockdev[drive]);
	}
	sdc->blockdev[drive] = bd;
	if (sdc->vdrive_interface && sdc->blockdev_fdc_view[drive] ==
	    vdrive_disk_in_drive(sdc->vdrive_interface, drive)) {
		vdrive_eject_disk(sdc->vdrive_interface, drive);
	}
	sdc->blockdev_fdc_view[drive] = view;
	if (view) {
		vdrive_insert_disk(sdc->vdrive_interface, drive, view);
		vdisk_unref(view);
	}
	cocosdc_set_mounted_name(sdc, drive, bd ? filename : NULL);
	free(sdc->mounted_path[drive]);
	sdc->mounted_path[drive] = NULL;
	free(sdc->ui_hd_filename[drive]);
	sdc->ui_hd_filename[drive] = bd ? xstrdup(filename) : NULL;
	if (sdc->mounted_file[drive]) {
		fclose(sdc->mounted_file[drive]);
	}
	sdc->mounted_file[drive] = file;
	sdc->raw_mount[drive] = 0;
}

static void cocosdc_ui_set_hd_filename(void *sptr, int tag, void *smsg) {
	struct cocosdc *sdc = sptr;
	struct ui_state_message *uimsg = smsg;
	assert(tag == ui_tag_hd_filename);
	int drive = uimsg->value;
	if (drive < 0 || drive >= (sdc->sdc2 ? 4 : 2)) {
		return;
	}
	if (!uimsg->data && !sdc->ui_hd_filename[drive] &&
	    sdc->mounted_path[drive]) {
		// Empty generic HD state (e.g. replayed after cartridge
		// insertion) must not eject a guest or STARTUP.CFG mount.
		return;
	}
	cocosdc_mount_ui_hd(sdc, drive, (const char *)uimsg->data);
}

// The command protocol uses 256-byte logical sectors.  A block device
// with 512-byte sectors (IMG/IDE) maps two logical sectors onto each
// physical sector; writes are read-modify-write so the other half is
// preserved.  Such images mount without an FDC view.
static uint32_t cocosdc_bd_logical_sectors(struct blkdev *bd) {
	return bd_num_sectors(bd) * (bd_sector_size(bd) / 256);
}

static bool cocosdc_bd_read_logical(struct blkdev *bd, uint32_t lsn,
		uint8_t *buffer) {
	if (lsn >= cocosdc_bd_logical_sectors(bd)) {
		return 0;
	}
	if (bd_sector_size(bd) == 256) {
		return bd_read_lsn(bd, lsn, buffer, 256);
	}
	uint8_t sector[512];
	if (!bd_read_lsn(bd, lsn / 2, sector, sizeof(sector))) {
		return 0;
	}
	memcpy(buffer, sector + (lsn & 1) * 256, 256);
	return 1;
}

static bool cocosdc_bd_write_logical(struct blkdev *bd, uint32_t lsn,
		uint8_t *buffer) {
	if (lsn >= cocosdc_bd_logical_sectors(bd)) {
		return 0;
	}
	bool ok;
	if (bd_sector_size(bd) == 256) {
		ok = bd_write_lsn(bd, lsn, buffer, 256);
	} else {
		uint8_t sector[512];
		if (!bd_read_lsn(bd, lsn / 2, sector, sizeof(sector))) {
			return 0;
		}
		memcpy(sector + (lsn & 1) * 256, buffer, 256);
		ok = bd_write_lsn(bd, lsn / 2, sector, sizeof(sector));
	}
	// Report physical write failure now, not at a later flush.
	return ok && fflush(bd->fd) == 0;
}

static struct vdisk *cocosdc_make_blockdev_fdc_view(struct cocosdc *sdc,
		unsigned drive, struct blkdev *bd) {
	if (!bd || bd_sector_size(bd) != 256) {
		return NULL;
	}
	cocosdc_connect_vdrive(sdc);

	struct vdisk *disk = vdisk_new(VDISK_TRACK_LENGTH_DD300);
	struct vdisk_ctx *ctx = vdisk_ctx_new(disk);
	bool ok = ctx && vdisk_format_disk(ctx, 1, 80, 1, 18, 1, 1);
	uint64_t num_sectors = bd_num_sectors(bd);
	unsigned copy_sectors = num_sectors < 80 * 18 ?
		(unsigned)num_sectors : 80 * 18;
	for (unsigned lsn = 0; ok && lsn < copy_sectors; lsn++) {
		unsigned cyl = lsn / 18;
		unsigned sector = (lsn % 18) + 1;
		uint8_t data[256];
		ok = bd_read_lsn(bd, lsn, data, sizeof(data)) &&
			vdisk_write_sector(ctx, cyl, 0, sector, sizeof(data), data);
	}
	if (ctx) {
		vdisk_ctx_free(ctx);
	}
	if (!ok) {
		vdisk_unref(disk);
		return NULL;
	}
	// Writable through the FDC, like the first 1,440 sectors
	// of a hard-disk image on real hardware.  Generic vdisk
	// save cannot persist this synthetic view, so write-back
	// stays off and cocosdc_flush_fdc_view() writes changed
	// sectors through the block device.
	disk->write_protect = 0;
	disk->write_back = 0;
	disk->dirty = 0;
	LOG_MOD_DEBUG(2, "cocosdc", "FDC view drive %u: 80 tracks, 18 sectors\n", drive);
	return disk;
}

// Write FDC-view sectors the guest changed back to the block
// device.  Called before the view is ejected or replaced, and
// before command-mode access to the same image, so the two
// views cannot disagree.

static bool cocosdc_flush_fdc_view(struct cocosdc *sdc, unsigned drive) {
	struct vdisk *view = sdc->blockdev_fdc_view[drive];
	struct blkdev *bd = sdc->blockdev[drive];
	if (!view || !bd || !view->dirty) {
		return 1;
	}
	struct vdisk_ctx *ctx = vdisk_ctx_new(view);
	if (!ctx) {
		return 0;
	}
	uint64_t num_sectors = bd_num_sectors(bd);
	unsigned flush_sectors = num_sectors < 80 * 18 ?
		(unsigned)num_sectors : 80 * 18;
	bool ok = 1;
	for (unsigned lsn = 0; lsn < flush_sectors; lsn++) {
		uint8_t view_data[256];
		uint8_t bd_data[256];
		if (!vdisk_read_sector(ctx, lsn / 18, 0, (lsn % 18) + 1,
				       sizeof(view_data), view_data) ||
		    !bd_read_lsn(bd, lsn, bd_data, sizeof(bd_data))) {
			ok = 0;
			continue;
		}
		if (memcmp(view_data, bd_data, sizeof(view_data)) != 0 &&
		    !bd_write_lsn(bd, lsn, view_data, sizeof(view_data))) {
			ok = 0;
		}
	}
	vdisk_ctx_free(ctx);
	// Block-device writes are buffered; flush so other handles
	// on the same file, notably the retained stream handle,
	// see the write-back before dirty is cleared.
	if (ok && fflush(bd->fd) != 0) {
		ok = 0;
	}
	if (ok) {
		view->dirty = 0;
	} else {
		LOG_MOD_WARN("cocosdc",
				"drive %u: could not write back FDC view\n",
				drive);
	}
	return ok;
}

static bool in_coco_sdc_region(uint16_t address) {
	return (address & 0xfff0) == 0xff40;
}

static unsigned latch_register(const struct cocosdc *sdc) {
	return sdc->dragon_addressing ? 8 : 0;
}

static unsigned controller_register(const struct cocosdc *sdc) {
	return sdc->dragon_addressing ? 0 : 8;
}

static uint8_t cocosdc_read(struct cart *c, uint16_t A, bool P2, bool R2, uint8_t D) {
	struct cocosdc *sdc = (struct cocosdc *)c;
	if (R2) {
		rombank_d8(c->ROM, (sdc->rom_bank << 14) | (A & 0x3fff), &D);
		return D;
	}
	if (!P2 || !in_coco_sdc_region(A)) {
		return D;
	}

	// Both CPLDs ignore A2, so FF44-FF4F mirror FF40-FF4B
	// (MAME coco_sdc, from CPLD programmer dumps).
	unsigned reg = A & 0x0b;
	unsigned latch = latch_register(sdc);
	if (reg == latch + 3) {
		return sdc->flash_data & 0x60;
	}
	unsigned controller = controller_register(sdc);
	if (!sdc->command_mode && !sdc->stream_active &&
	    reg >= controller + 2 && reg < controller + 4) {
		unsigned reply = reg - controller - 2;
		if (sdc->version_pending[reply]) {
			sdc->version_pending[reply] = 0;
			return sdc->version_reply[reply];
		}
	}
	if ((sdc->command_mode || sdc->stream_active) &&
	    reg >= controller && reg < controller + 4) {
		return command_read(sdc, reg - controller);
	}
	if (reg >= controller && reg < controller + 4) {
		return wd279x_read(sdc->fdc, reg - controller);
	}
	return D;
}

static uint8_t cocosdc_write(struct cart *c, uint16_t A, bool P2, bool R2, uint8_t D) {
	struct cocosdc *sdc = (struct cocosdc *)c;
	if (R2) {
		rombank_d8(c->ROM, (sdc->rom_bank << 14) | (A & 0x3fff), &D);
		return D;
	}
	if (!P2 || !in_coco_sdc_region(A)) {
		return D;
	}

	// Both CPLDs ignore A2, so FF44-FF4F mirror FF40-FF4B
	// (MAME coco_sdc, from CPLD programmer dumps).
	unsigned reg = A & 0x0b;
	unsigned latch = latch_register(sdc);
	if (reg == latch) {
		latch_write(sdc, D);
		return D;
	}
	if (reg == latch + 2) {
		sdc->flash_data = D;
		return D;
	}

	unsigned controller = controller_register(sdc);
	if (reg >= controller && reg < controller + 4) {
		unsigned creg = reg - controller;
		if (sdc->command_mode || sdc->stream_active) {
			if (creg == 0) {
				command_write(sdc, D);
			} else if (sdc->phase == COCOSDC_PHASE_DATA_IN && creg >= 2) {
				command_data_write(sdc, creg - 2, D);
			} else if (sdc->phase == COCOSDC_PHASE_IDLE) {
				// Parameters latch at command issue; writes
				// during a transfer cannot retarget it.
				sdc->param[creg - 1] = D;
			}
		} else {
			wd279x_write(sdc->fdc, creg, D);
		}
	}
	return D;
}

// READY follows valid drive selection and mounted media.
// On original SDC, selections 2 and 3 deselect the controller
// so another MPI cartridge can service the access.  Whether
// the motor bit also gates READY is unconfirmed on hardware,
// so it does not gate here.

static void cocosdc_update_ready(struct cocosdc *sdc) {
	unsigned drive_count = sdc->sdc2 ? 4 : 2;
	bool selected = sdc->latch_drive_select < drive_count;
	wd279x_ready(sdc->fdc, selected && sdc->vdrive_ready);
}

static void cocosdc_vdrive_ready(void *sptr, bool state) {
	struct cocosdc *sdc = sptr;
	sdc->vdrive_ready = state;
	cocosdc_update_ready(sdc);
}

static void cocosdc_connect_vdrive(struct cocosdc *sdc) {
	if (sdc->vdrive_interface) {
		return;
	}
	sdc->vdrive_interface = vdrive_interface_new();

	sdc->fdc->set_dirc = DELEGATE_AS1(void, bool, sdc->vdrive_interface->set_dirc, sdc->vdrive_interface);
	sdc->fdc->set_dden = DELEGATE_AS1(void, bool, sdc->vdrive_interface->set_dden, sdc->vdrive_interface);
	sdc->fdc->set_drq = DELEGATE_AS1(void, bool, set_drq, sdc);
	sdc->fdc->set_intrq = DELEGATE_AS1(void, bool, set_intrq, sdc);
	sdc->fdc->step = DELEGATE_AS0(void, sdc->vdrive_interface->step, sdc->vdrive_interface);
	sdc->fdc->write = DELEGATE_AS1(void, uint8, sdc->vdrive_interface->write, sdc->vdrive_interface);
	sdc->fdc->skip = DELEGATE_AS0(void, sdc->vdrive_interface->skip, sdc->vdrive_interface);
	sdc->fdc->read = DELEGATE_AS0(uint8, sdc->vdrive_interface->read, sdc->vdrive_interface);
	sdc->fdc->write_idam = DELEGATE_AS0(void, sdc->vdrive_interface->write_idam, sdc->vdrive_interface);
	sdc->fdc->time_to_next_byte = DELEGATE_AS0(unsigned, sdc->vdrive_interface->time_to_next_byte, sdc->vdrive_interface);
	sdc->fdc->time_to_next_idam = DELEGATE_AS0(unsigned, sdc->vdrive_interface->time_to_next_idam, sdc->vdrive_interface);
	sdc->fdc->next_idam = DELEGATE_AS0(uint8p, sdc->vdrive_interface->next_idam, sdc->vdrive_interface);
	sdc->fdc->update_connection = DELEGATE_AS0(void, sdc->vdrive_interface->update_connection, sdc->vdrive_interface);

	if (sdc->dragon_addressing) {
		sdc->fdc->set_sso = DELEGATE_AS1(void, unsigned, sdc->vdrive_interface->set_sso, sdc->vdrive_interface);
	}
	sdc->vdrive_interface->ready = DELEGATE_AS1(void, bool, cocosdc_vdrive_ready, sdc);
	sdc->vdrive_interface->tr00 = DELEGATE_AS1(void, bool, wd279x_tr00, sdc->fdc);
	sdc->vdrive_interface->index_pulse = DELEGATE_AS1(void, bool, wd279x_index_pulse, sdc->fdc);
	sdc->vdrive_interface->write_protect = DELEGATE_AS1(void, bool, wd279x_write_protect, sdc->fdc);
	wd279x_update_connection(sdc->fdc);
	cocosdc_update_ready(sdc);
}

static void latch_write(struct cocosdc *sdc, unsigned D) {
	bool was_command_mode = sdc->command_mode;
	// SDCX writes 0x0b to the Dragon control latch for command
	// mode, 0x43 on CoCo.
	sdc->command_mode = D == (sdc->dragon_addressing ?
			COCOSDC_COMMAND_MODE_DRAGON : COCOSDC_COMMAND_MODE);
	if (was_command_mode != sdc->command_mode) {
		LOG_MOD_DEBUG(2, "cocosdc", "%s command mode\n",
				sdc->command_mode ? "enter" : "leave");
	}
	if (sdc->command_mode) {
		if (!was_command_mode && sdc->phase == COCOSDC_PHASE_IDLE) {
			sdc->status = 0;
		}
		return;
	}
	if (was_command_mode && !sdc->stream_active &&
	    sdc->phase != COCOSDC_PHASE_IDLE) {
		// Leaving command mode abandons an incomplete ordinary
		// transfer.  A completed VERSION reply and an active
		// stream both survive the exit.
		sdc->phase = COCOSDC_PHASE_IDLE;
		sdc->status = 0;
		sdc->buffer_position = sdc->buffer_length = 0;
	}

	unsigned drive = 0;
	unsigned latch_value = D;
	bool single_density;
	if (sdc->dragon_addressing) {
		drive = D & 0x03;
		single_density = (D & 0x08) != 0;
		sdc->latch_nmi_enable = (D & 0x20) != 0;
	} else {
		latch_value ^= 0x20;
		if (latch_value & 0x01) {
			drive = 0;
		} else if (latch_value & 0x02) {
			drive = 1;
		} else if (latch_value & 0x04) {
			drive = 2;
		} else if (latch_value & 0x40) {
			drive = 3;
		}
		single_density = (latch_value & 0x20) != 0;
	}
	if (D != sdc->latch_old) {
		LOG_MOD_DEBUG(2, "cocosdc", "floppy latch: drive %u, density %s\n",
				drive, single_density ? "single" : "double");
		sdc->latch_old = D;
	}

	sdc->latch_drive_select = drive;
	sdc->latch_density = single_density;
	wd279x_set_dden(sdc->fdc, !single_density);
	if (sdc->vdrive_interface && drive < (sdc->sdc2 ? 4u : 2u)) {
		sdc->vdrive_interface->set_drive(sdc->vdrive_interface, drive);
		if (!sdc->dragon_addressing) {
			sdc->vdrive_interface->set_sso(sdc->vdrive_interface,
					drive == 3 ? 0 : (latch_value & 0x40) ? 1 : 0);
		}
	}
	cocosdc_update_ready(sdc);
	if (sdc->dragon_addressing) {
		return;
	}
	if (!single_density && sdc->intrq_flag) {
		DELEGATE_CALL((&sdc->cart)->signal_nmi, 1);
	}
	sdc->halt_enable = (D & 0x80) && !sdc->intrq_flag;
	DELEGATE_CALL((&sdc->cart)->signal_halt, sdc->halt_enable && !sdc->drq_flag);
}

static void set_drq(void *sptr, bool value) {
	struct cocosdc *sdc = sptr;
	struct cart *c = &sdc->cart;
	sdc->drq_flag = value;
	if (sdc->dragon_addressing) {
		DELEGATE_CALL(c->signal_firq, value);
	} else {
		DELEGATE_CALL(c->signal_halt, sdc->halt_enable && !value);
	}
}

static void set_intrq(void *sptr, bool value) {
	struct cocosdc *sdc = sptr;
	struct cart *c = &sdc->cart;
	sdc->intrq_flag = value;
	if (sdc->dragon_addressing) {
		DELEGATE_CALL(c->signal_nmi, value && sdc->latch_nmi_enable);
		return;
	}
	if (value) {
		sdc->halt_enable = 0;
		DELEGATE_CALL(c->signal_halt, 0);
		if (!sdc->latch_density) {
			DELEGATE_CALL(c->signal_nmi, 1);
		}
	} else {
		DELEGATE_CALL(c->signal_nmi, 0);
	}
}

static void command_fail(struct cocosdc *sdc, uint8_t status) {
	sdc->phase = COCOSDC_PHASE_IDLE;
	sdc->status = COCOSDC_STATUS_FAILED | status;
	sdc->buffer_position = sdc->buffer_length = 0;
	sdc->stream_active = 0;
}

static void command_done(struct cocosdc *sdc) {
	sdc->phase = COCOSDC_PHASE_IDLE;
	sdc->status = 0;
	sdc->buffer_position = sdc->buffer_length = 0;
	sdc->stream_active = 0;
}

static bool command_stream_block(struct cocosdc *sdc) {
	unsigned drive = sdc->command & 1;
	if (sdc->stream_final || !sdc->mounted_file[drive]) {
		return 0;
	}
	if (!cocosdc_flush_fdc_view(sdc, drive) ||
	    (sdc->blockdev[drive] &&
	     fflush(sdc->blockdev[drive]->fd) != 0)) {
		// Do not present stale bytes as a successful stream.
		command_fail(sdc, COCOSDC_STATUS_HARDWARE);
		return 0;
	}
	FILE *f = sdc->mounted_file[drive];

	off_t offset = (off_t)sdc->stream_block * 512;
	size_t count = 0;
	if (offset < 0 || fseeko(f, offset, SEEK_SET) != 0) {
		return 0;
	}
	count = fread(sdc->buffer, 1, sizeof(sdc->buffer), f);
	bool error = ferror(f);
	if (error) {
		command_fail(sdc, COCOSDC_STATUS_HARDWARE);
		return 0;
	}
	if (!count) {
		return 0;
	}

	sdc->stream_block++;
	sdc->stream_final = count < sizeof(sdc->buffer);
	sdc->stream_active = 1;
	sdc->phase = COCOSDC_PHASE_DATA_OUT;
	sdc->status = COCOSDC_STATUS_BUSY | COCOSDC_STATUS_READY;
	sdc->buffer_position = 0;
	sdc->buffer_length = count;
	return 1;
}

static bool command_read_raw_sector(struct cocosdc *sdc, unsigned drive) {
	FILE *f = sdc->mounted_file[drive];
	if (!f) {
		return 0;
	}
	off_t offset = (off_t)command_lsn(sdc) * 256;
	return offset >= 0 && fseeko(f, offset, SEEK_SET) == 0 &&
		fread(sdc->buffer, 1, 256, f) == 256;
}

static bool command_write_raw_sector(struct cocosdc *sdc, unsigned drive) {
	FILE *f = sdc->mounted_file[drive];
	if (!f) {
		return 0;
	}
	struct stat st;
	off_t offset = (off_t)command_lsn(sdc) * 256;
	return offset >= 0 && fstat(fileno(f), &st) == 0 &&
		offset + 256 <= st.st_size &&
		fseeko(f, offset, SEEK_SET) == 0 &&
		fwrite(sdc->buffer, 1, 256, f) == 256 &&
		fflush(f) == 0;
}

static uint32_t command_lsn(const struct cocosdc *sdc) {
	return ((uint32_t)sdc->param[0] << 16) |
		((uint32_t)sdc->param[1] << 8) |
		sdc->param[2];
}

static void command_rtc(struct cocosdc *sdc, uint8_t command) {
	if (!sdc->sdc2) {
		command_fail(sdc, COCOSDC_STATUS_HARDWARE);
		return;
	}

	time_t now = time(NULL) + (time_t)sdc->rtc_offset;
	struct tm *tm = localtime(&now);
	if (!tm) {
		command_fail(sdc, COCOSDC_STATUS_HARDWARE);
		return;
	}
	unsigned hour = tm->tm_hour;
	unsigned minute = tm->tm_min;
	unsigned second = tm->tm_sec;
	unsigned year = (tm->tm_year + 1900) % 100;
	unsigned month = tm->tm_mon + 1;
	unsigned day = tm->tm_mday;

	switch (command) {
	case 0x40:
		sdc->param[0] = hour;
		sdc->param[1] = minute;
		sdc->param[2] = second;
		command_done(sdc);
		return;
	case 0x41:
		sdc->param[0] = (hour >= 12 ? 0x80 : 0) |
			(hour % 12 ? hour % 12 : 12);
		sdc->param[1] = minute;
		sdc->param[2] = second;
		command_done(sdc);
		return;
	case 0x42:
		sdc->param[0] = year;
		sdc->param[1] = ((tm->tm_wday + 1) << 4) | month;
		sdc->param[2] = day;
		command_done(sdc);
		return;
	case 0x44:
		hour = sdc->param[0];
		minute = sdc->param[1];
		second = sdc->param[2];
		if (hour > 23 || minute > 59 || second > 59) {
			break;
		}
		goto set_clock;
	case 0x45:
		hour = sdc->param[0] & 0x0f;
		minute = sdc->param[1];
		second = sdc->param[2];
		if (hour < 1 || hour > 12 || minute > 59 || second > 59) {
			break;
		}
		hour %= 12;
		if (sdc->param[0] & 0x80) {
			hour += 12;
		}
		goto set_clock;
	case 0x46: {
		year = sdc->param[0];
		month = sdc->param[1] & 0x0f;
		day = sdc->param[2];
		if (year > 99 || month < 1 || month > 12 ||
		    day < 1 || day > 31) {
			break;
		}
		struct tm requested = *tm;
		requested.tm_year = 100 + (int)year;
		requested.tm_mon = month - 1;
		requested.tm_mday = day;
		requested.tm_isdst = -1;
		time_t desired = mktime(&requested);
		if (desired == (time_t)-1 ||
		    requested.tm_year != 100 + (int)year ||
		    requested.tm_mon != (int)month - 1 ||
		    requested.tm_mday != (int)day) {
			break;
		}
		sdc->rtc_offset = (int64_t)(desired - time(NULL));
		command_done(sdc);
		return;
	}
	default:
		break;
	}
	command_fail(sdc, COCOSDC_STATUS_HARDWARE);
	return;

set_clock: {
		struct tm requested = *tm;
		requested.tm_hour = hour;
		requested.tm_min = minute;
		requested.tm_sec = second;
		requested.tm_isdst = -1;
		time_t desired = mktime(&requested);
		if (desired == (time_t)-1) {
			command_fail(sdc, COCOSDC_STATUS_HARDWARE);
			return;
		}
		sdc->rtc_offset = (int64_t)(desired - time(NULL));
		command_done(sdc);
	}
}

static bool command_disk_geometry(struct cocosdc *sdc, unsigned drive,
		struct vdisk **disk_out, struct vdisk_ctx **ctx_out,
		struct vdisk_info *info) {
	*disk_out = sdc->vdrive_interface ?
		vdrive_disk_in_drive(sdc->vdrive_interface, drive) : NULL;
	if (!*disk_out) {
		return 0;
	}
	*ctx_out = vdisk_ctx_new(*disk_out);
	if (!*ctx_out || !vdisk_get_info(*ctx_out, info) ||
	    info->ssize_code != 1 || info->num_sectors == 0) {
		if (*ctx_out) {
			vdisk_ctx_free(*ctx_out);
		}
		*ctx_out = NULL;
		return 0;
	}
	return 1;
}

static bool command_map_lsn(struct cocosdc *sdc, unsigned drive,
		uint32_t lsn, bool single_sided, unsigned *cyl,
		unsigned *head, unsigned *sector, struct vdisk **disk_out,
		struct vdisk_ctx **ctx_out) {
	struct vdisk_info info;
	if (!command_disk_geometry(sdc, drive, disk_out, ctx_out, &info)) {
		return 0;
	}

	unsigned sectors_per_track = info.num_sectors;
	unsigned heads = info.num_heads;
	if (single_sided && heads > 1) {
		lsn = (lsn / sectors_per_track) * heads * sectors_per_track +
			(lsn % sectors_per_track);
	}
	*head = (lsn / sectors_per_track) % heads;
	*cyl = lsn / (sectors_per_track * heads);
	*sector = (lsn % sectors_per_track) + info.first_sector_id;
	if (*cyl >= info.num_cylinders) {
		vdisk_ctx_free(*ctx_out);
		*ctx_out = NULL;
		return 0;
	}
	return 1;
}

static void command_read_sector(struct cocosdc *sdc, uint8_t command) {
	unsigned drive = command & 0x03;
	if (!sdc->sdc2) {
		drive &= 1;
	}
	unsigned cyl, head, sector;
	struct vdisk *disk;
	struct vdisk_ctx *ctx;
	bool single_sided = (command & 0x08) != 0;
	if ((command & 0xf0) == 0x80) {
		drive = command & 1;
		single_sided = (command & 0x02) != 0;
	}
	if (sdc->blockdev[drive]) {
		if (!cocosdc_flush_fdc_view(sdc, drive)) {
			command_fail(sdc, COCOSDC_STATUS_HARDWARE);
			return;
		}
		LOG_MOD_DEBUG(2, "cocosdc",
				"read drive %u lsn $%06x from block device\n",
				drive, command_lsn(sdc));
		bool ok = sdc->raw_mount[drive] ?
			command_read_raw_sector(sdc, drive) :
			cocosdc_bd_read_logical(sdc->blockdev[drive],
						command_lsn(sdc), sdc->buffer);
		if (!ok) {
			command_fail(sdc, COCOSDC_STATUS_NOT_FOUND);
			return;
		}
		LOG_MOD_DEBUG(3, "cocosdc", "sector data: %02x %02x %02x %02x\n",
				sdc->buffer[0], sdc->buffer[1],
				sdc->buffer[2], sdc->buffer[3]);
		sdc->phase = COCOSDC_PHASE_DATA_OUT;
		sdc->status = COCOSDC_STATUS_BUSY | COCOSDC_STATUS_READY;
		sdc->buffer_position = 0;
		sdc->buffer_length = 256;
		return;
	}
	if (!command_map_lsn(sdc, drive, command_lsn(sdc), single_sided,
			     &cyl, &head, &sector, &disk, &ctx)) {
		command_fail(sdc, COCOSDC_STATUS_NOT_FOUND);
		return;
	}
	bool ok = vdisk_read_sector(ctx, cyl, head, sector, 256, sdc->buffer);
	vdisk_ctx_free(ctx);
	if (!ok) {
		command_fail(sdc, COCOSDC_STATUS_NOT_FOUND);
		return;
	}
	sdc->phase = COCOSDC_PHASE_DATA_OUT;
	sdc->status = COCOSDC_STATUS_BUSY | COCOSDC_STATUS_READY;
	sdc->buffer_position = 0;
	sdc->buffer_length = 256;
}

static void command_write_sector(struct cocosdc *sdc, uint8_t command) {
	unsigned drive = command & 0x03;
	if (!sdc->sdc2) {
		drive &= 1;
	}
	bool single_sided = (command & 0x08) != 0;
	if ((command & 0xf0) == 0xa0) {
		drive = command & 1;
		single_sided = (command & 0x02) != 0;
	}
	if (sdc->blockdev[drive]) {
		sdc->phase = COCOSDC_PHASE_DATA_IN;
		sdc->status = COCOSDC_STATUS_BUSY | COCOSDC_STATUS_READY;
		sdc->buffer_position = 0;
		sdc->buffer_length = 256;
		sdc->command = command;
		return;
	}
	struct vdisk *disk = sdc->vdrive_interface ?
		vdrive_disk_in_drive(sdc->vdrive_interface, drive) : NULL;
	if (!disk) {
		command_fail(sdc, COCOSDC_STATUS_NOT_FOUND);
		return;
	}
	if (disk->write_protect) {
		command_fail(sdc, COCOSDC_STATUS_WRITE_PROTECT);
		return;
	}
	sdc->phase = COCOSDC_PHASE_DATA_IN;
	sdc->status = COCOSDC_STATUS_BUSY | COCOSDC_STATUS_READY;
	sdc->buffer_position = 0;
	sdc->buffer_length = 256;
	sdc->command = command;
}

static sds cocosdc_card_path(struct cocosdc *sdc, const char *path) {
	if (!path) {
		return NULL;
	}

	char *input = xstrdup(path);
	for (char *p = input; *p; p++) {
		if (*p == '\\') {
			*p = '/';
		}
	}
	if (input[0] && input[1] == ':') {
		free(input);
		return NULL;
	}

	sds relative = sdsnew(*input == '/' ? "" :
			(sdc->card_cwd ? sdc->card_cwd : ""));
	char *component = input + (*input == '/');
	while (*component) {
		char *separator = strchr(component, '/');
		if (separator) {
			*separator = 0;
		}
		if (strcmp(component, ".") != 0 && *component) {
			if (strcmp(component, "..") == 0) {
				char *slash = strrchr(relative, '/');
				if (slash) {
					sdssetlen(relative, slash - relative);
					relative[sdslen(relative)] = 0;
				} else {
					sdssetlen(relative, 0);
					relative[0] = 0;
				}
			} else {
				char *component_end = component + strlen(component);
				while (component_end > component &&
				    component_end[-1] == ' ') {
					*--component_end = 0;
				}
				if (component_end > component &&
				    component_end[-1] == '.') {
					*--component_end = 0;
				}
				if (!*component) {
					free(input);
					sdsfree(relative);
					return NULL;
				}
				(void)component_end;
				if (sdslen(relative)) {
					relative = sdscat(relative, "/");
				}
				size_t component_length = strlen(component);
				if (component_length == 11 &&
				    (strchr(component, ' ') || strchr(component, '\t'))) {
					size_t name_length = 8;
					size_t extension_length = 3;
					while (name_length > 0 &&
					    component[name_length - 1] == ' ') {
						name_length--;
					}
					while (extension_length > 0 &&
					    component[8 + extension_length - 1] == ' ') {
						extension_length--;
					}
					relative = sdscatlen(relative, component,
							name_length);
					if (extension_length) {
						relative = sdscat(relative, ".");
						relative = sdscatlen(relative, component + 8,
								extension_length);
					}
				} else {
					relative = sdscat(relative, component);
				}
			}
		}
		if (!separator) {
			break;
		}
		component = separator + 1;
	}
	free(input);
	return relative;
}

static sds cocosdc_card_filename(struct cocosdc *sdc, const char *leaf) {
	if (!leaf) {
		return NULL;
	}
	sds relative = cocosdc_card_path(sdc, leaf);
	if (!relative) {
		LOG_MOD_DEBUG(2, "cocosdc", "path rejected: %s\n", leaf);
		return NULL;
	}
	LOG_MOD_DEBUG(3, "cocosdc", "resolved guest path %s -> %s\n",
			leaf, relative);
	if (!*relative) {
		return sdsnew(sdc->card_dir && *sdc->card_dir ?
				sdc->card_dir : ".");
	}

	sds filename = sdsnew(sdc->card_dir && *sdc->card_dir ?
			sdc->card_dir : ".");
	char *component = relative;
	while (*component) {
		char *separator = strchr(component, '/');
		if (separator) {
			*separator = 0;
		}
		DIR *dir = opendir(filename);
		if (!dir) {
			sdsfree(relative);
			sdsfree(filename);
			return NULL;
		}
		char *match = NULL;
		struct dirent *de;
		while ((de = readdir(dir))) {
			if (strcmp(de->d_name, component) == 0) {
				free(match);
				match = xstrdup(de->d_name);
				break;
			}
			if (!match && c_strcasecmp(de->d_name, component) == 0) {
				match = xstrdup(de->d_name);
			}
		}
		closedir(dir);
		if (!match) {
			LOG_MOD_DEBUG(2, "cocosdc",
					"no match for component %s in %s\n",
					component, filename);
			sdsfree(relative);
			sdsfree(filename);
			return NULL;
		}
		if (sdslen(filename) && filename[sdslen(filename) - 1] != '/') {
			filename = sdscat(filename, "/");
		}
		filename = sdscat(filename, match);
		free(match);
#ifndef WINDOWS32
		struct stat st;
		if (lstat(filename, &st) != 0 || S_ISLNK(st.st_mode)) {
			LOG_MOD_DEBUG(2, "cocosdc",
					"symlink or inaccessible component rejected: %s\n",
					filename);
			sdsfree(relative);
			sdsfree(filename);
			return NULL;
		}
#endif
		if (!separator) {
			break;
		}
		component = separator + 1;
	}
	sdsfree(relative);
	return filename;
}

// Firmware mount lookup: a wildcard leaf mounts the first
// matching file, and a leaf with no extension retries as
// leaf.*.  An exact literal match always wins.  Returns a
// guest path to mount instead, or NULL to mount leaf as-is.

static sds cocosdc_expand_mount_leaf(struct cocosdc *sdc, const char *leaf) {
	const char *slash = strrchr(leaf, '/');
	const char *backslash = strrchr(leaf, '\\');
	if (backslash && (!slash || backslash > slash)) {
		slash = backslash;
	}
	const char *component = slash ? slash + 1 : leaf;
	bool wildcard = strchr(component, '*') || strchr(component, '?');
	if (!wildcard && strchr(component, '.')) {
		return NULL;
	}
	sds literal = cocosdc_card_filename(sdc, leaf);
	struct stat st;
	bool literal_exists = literal && stat(literal, &st) == 0;
	sdsfree(literal);
	if (literal_exists) {
		return NULL;
	}
	sds pattern = sdsnew(component);
	if (!wildcard) {
		pattern = sdscat(pattern, ".*");
	}
	sds parent = slash ? sdsnewlen(leaf, slash - leaf) : sdsnew(".");
	if (!sdslen(parent)) {
		sdsfree(parent);
		parent = sdsnew("/");
	}
	sds host_parent = cocosdc_card_filename(sdc, parent);
	DIR *dir = host_parent ? opendir(host_parent) : NULL;
	sds expanded = NULL;
	struct dirent *de;
	while (dir && !expanded && (de = readdir(dir))) {
		if (strcmp(de->d_name, ".") == 0 ||
		    strcmp(de->d_name, "..") == 0 ||
		    !cocosdc_wildcard_match(pattern, de->d_name)) {
			continue;
		}
		sds candidate = sdscatfmt(sdsempty(), "%s/%s",
					  host_parent, de->d_name);
		bool is_file = stat(candidate, &st) == 0 &&
			!S_ISDIR(st.st_mode);
		sdsfree(candidate);
		if (is_file) {
			expanded = sdscatfmt(sdsempty(), "%s/%s",
					     parent, de->d_name);
		}
	}
	if (dir) {
		closedir(dir);
	}
	sdsfree(host_parent);
	sdsfree(parent);
	sdsfree(pattern);
	return expanded;
}

static uint8_t cocosdc_mount_image(struct cocosdc *sdc, unsigned drive,
		const char *leaf, bool raw, bool expand) {
	if (expand && *leaf) {
		sds expanded = cocosdc_expand_mount_leaf(sdc, leaf);
		if (expanded) {
			uint8_t status = cocosdc_mount_image(sdc, drive,
							     expanded, raw, 0);
			sdsfree(expanded);
			return status;
		}
	}
	if (!*leaf) {
		cocosdc_flush_fdc_view(sdc, drive);
		if (sdc->vdrive_interface) {
			vdrive_eject_disk(sdc->vdrive_interface, drive);
		}
		if (sdc->blockdev[drive]) {
			bd_close(sdc->blockdev[drive]);
			sdc->blockdev[drive] = NULL;
		}
		sdc->blockdev_fdc_view[drive] = NULL;
		cocosdc_set_mounted_name(sdc, drive, NULL);
		free(sdc->mounted_path[drive]);
		sdc->mounted_path[drive] = NULL;
		free(sdc->ui_hd_filename[drive]);
		sdc->ui_hd_filename[drive] = NULL;
		if (sdc->mounted_file[drive]) {
			fclose(sdc->mounted_file[drive]);
			sdc->mounted_file[drive] = NULL;
		}
		sdc->raw_mount[drive] = 0;
		free(sdc->disk_set_dir[drive]);
		sdc->disk_set_dir[drive] = NULL;
		sdc->disk_set_number[drive] = 0;
		return 0;
	}
	char *disk_set_dir = NULL;
	unsigned disk_set_number = 0;

	sds filename = cocosdc_card_filename(sdc, leaf);
	if (!filename) {
		return COCOSDC_STATUS_NOT_FOUND;
	}
	sds guest_path = cocosdc_card_path(sdc, leaf);
	if (!guest_path) {
		sdsfree(filename);
		return COCOSDC_STATUS_NOT_FOUND;
	}

	struct stat st;
	if (stat(filename, &st) == 0 && S_ISDIR(st.st_mode)) {
		DIR *dir = opendir(filename);
		if (!dir) {
			sdsfree(guest_path);
			sdsfree(filename);
			return COCOSDC_STATUS_NOT_FOUND;
		}
		char *first = NULL;
		unsigned first_number = 10;
		struct dirent *de;
		while ((de = readdir(dir))) {
			const char *dot = strrchr(de->d_name, '.');
			size_t stem_length = dot ? (size_t)(dot - de->d_name) :
				strlen(de->d_name);
			if (!stem_length || de->d_name[stem_length - 1] < '1' ||
			    de->d_name[stem_length - 1] > '9') {
				continue;
			}
			unsigned number = de->d_name[stem_length - 1] - '0';
			if (number < first_number) {
				free(first);
				first = xstrdup(de->d_name);
				first_number = number;
			}
		}
		closedir(dir);
		if (!first) {
			sdsfree(guest_path);
			sdsfree(filename);
			return COCOSDC_STATUS_NOT_FOUND;
		}
		// Remember the set folder absolutely: next-disk must not
		// resolve against whatever directory is current later.
		sds set_dir = sdsnew("/");
		set_dir = sdscatsds(set_dir, guest_path);
		disk_set_dir = xstrdup(set_dir);
		sdsfree(set_dir);
		if (sdslen(guest_path) &&
		    guest_path[sdslen(guest_path) - 1] != '/') {
			guest_path = sdscat(guest_path, "/");
		}
		guest_path = sdscat(guest_path, first);
		sds absolute_path = sdsnew("/");
		absolute_path = sdscatsds(absolute_path, guest_path);
		sds selected_filename = cocosdc_card_filename(sdc, absolute_path);
		sdsfree(absolute_path);
		if (!selected_filename) {
			free(first);
			sdsfree(guest_path);
			sdsfree(filename);
			return COCOSDC_STATUS_NOT_FOUND;
		}
		sdsfree(filename);
		filename = selected_filename;
		free(first);
		disk_set_number = first_number;
	}

	for (unsigned other = 0; other < 4; other++) {
		const char *mounted = sdc->mounted_path[other];
		if (other != drive && mounted && *mounted == '/' &&
		    c_strcasecmp(mounted + 1, guest_path) == 0) {
			LOG_MOD_DEBUG(2, "cocosdc",
					"mount rejected, %s already in use in drive %u\n",
					guest_path, other);
			free(disk_set_dir);
			sdsfree(guest_path);
			sdsfree(filename);
			return COCOSDC_STATUS_IN_USE;
		}
	}

	if (cocosdc_file_in_use(sdc, drive, filename)) {
		LOG_MOD_DEBUG(2, "cocosdc",
				"mount rejected, %s already in use in another drive\n",
				guest_path);
		free(disk_set_dir);
		sdsfree(guest_path);
		sdsfree(filename);
		return COCOSDC_STATUS_IN_USE;
	}

	struct blkdev *bd = NULL;
	struct vdisk *disk = NULL;
	struct vdisk *view = NULL;
	int filetype = xroar_filetype_by_ext(filename);
	bool large_dsk = 0;
	if (filetype == FILETYPE_JVC && stat(filename, &st) == 0) {
		large_dsk = st.st_size > 80 * 2 * 18 * 256 &&
			st.st_size % 256 == 0;
	}
	if (raw || filetype == FILETYPE_VHD ||
	    filetype == FILETYPE_IDE || filetype == FILETYPE_IMG ||
	    large_dsk) {
		bd = bd_open(filename);
		if (bd && !raw) {
			view = cocosdc_make_blockdev_fdc_view(sdc, drive, bd);
			if (!view && bd_sector_size(bd) == 256) {
				bd_close(bd);
				bd = NULL;
			}
		}
	} else {
		cocosdc_connect_vdrive(sdc);
		disk = vdisk_load(filename);
		if (!disk && filetype == FILETYPE_UNKNOWN) {
			struct stat st;
			if (stat(filename, &st) == 0 && st.st_size >= 82944 &&
			    st.st_size % 256 == 0) {
				disk = vdisk_load_jvc_image(filename);
			}
		}
	}
	if (!bd && !disk) {
		free(disk_set_dir);
		sdsfree(guest_path);
		sdsfree(filename);
		return COCOSDC_STATUS_NOT_FOUND;
	}
	FILE *file = cocosdc_open_mounted_file(filename);
	cocosdc_flush_fdc_view(sdc, drive);
	if (sdc->vdrive_interface) {
		vdrive_eject_disk(sdc->vdrive_interface, drive);
	}
	if (sdc->blockdev[drive]) {
		bd_close(sdc->blockdev[drive]);
	}
	sdc->blockdev[drive] = bd;
	sdc->blockdev_fdc_view[drive] = view;
	if (view) {
		vdrive_insert_disk(sdc->vdrive_interface, drive, view);
		vdisk_unref(view);
	}
	if (disk) {
		vdrive_insert_disk(sdc->vdrive_interface, drive, disk);
		vdisk_unref(disk);
	}
	const char *slash = strrchr(filename, '/');
	cocosdc_set_mounted_name(sdc, drive, slash ? slash + 1 : filename);
	sds absolute_path = sdsnew("/");
	absolute_path = sdscatsds(absolute_path, guest_path);
	free(sdc->mounted_path[drive]);
	sdc->mounted_path[drive] = xstrdup(absolute_path);
	free(sdc->ui_hd_filename[drive]);
	sdc->ui_hd_filename[drive] = NULL;
	if (sdc->mounted_file[drive]) {
		fclose(sdc->mounted_file[drive]);
	}
	sdc->mounted_file[drive] = file;
	sdsfree(absolute_path);
	sdc->raw_mount[drive] = raw;
	free(sdc->disk_set_dir[drive]);
	sdc->disk_set_dir[drive] = disk_set_dir;
	sdc->disk_set_number[drive] = disk_set_number;
	sdsfree(guest_path);
	sdsfree(filename);
	return 0;
}

static void cocosdc_set_mounted_name(struct cocosdc *sdc, unsigned drive,
		const char *leaf) {
	free(sdc->mounted_name[drive]);
	sdc->mounted_name[drive] = NULL;
	if (!leaf) {
		return;
	}
	const char *base = strrchr(leaf, '/');
	const char *backslash = strrchr(leaf, '\\');
	if (!base || (backslash && backslash > base)) {
		base = backslash;
	}
	const char *name = base ? base + 1 : leaf;
	size_t length = strlen(name);
	if (length == 11 && memchr(name, ' ', 11)) {
		size_t stem_length = 8;
		size_t extension_length = 3;
		while (stem_length && name[stem_length - 1] == ' ') {
			stem_length--;
		}
		while (extension_length &&
		    name[8 + extension_length - 1] == ' ') {
			extension_length--;
		}
		sds normalised = sdsnewlen(name, stem_length);
		if (extension_length) {
			normalised = sdscat(normalised, ".");
			normalised = sdscatlen(normalised, name + 8,
					extension_length);
		}
		sdc->mounted_name[drive] = xstrdup(normalised);
		sdsfree(normalised);
		return;
	}
	sdc->mounted_name[drive] = xstrdup(name);
}

static bool cocosdc_mount_disk_set_number(struct cocosdc *sdc,
		unsigned drive, unsigned requested) {
	if (!sdc->disk_set_dir[drive]) {
		return 0;
	}
	sds directory = sdsnew(sdc->disk_set_dir[drive]);
	sds filename = cocosdc_card_filename(sdc, directory);
	sdsfree(directory);
	if (!filename) {
		return 0;
	}
	DIR *dir = opendir(filename);
	sdsfree(filename);
	if (!dir) {
		return 0;
	}

	char *match = NULL;
	unsigned match_number = 10;
	struct dirent *de;
	while ((de = readdir(dir))) {
		const char *dot = strrchr(de->d_name, '.');
		size_t stem_length = dot ? (size_t)(dot - de->d_name) :
			strlen(de->d_name);
		if (!stem_length || de->d_name[stem_length - 1] < '1' ||
		    de->d_name[stem_length - 1] > '9') {
			continue;
		}
		unsigned number = de->d_name[stem_length - 1] - '0';
		bool qualifies = requested ? number == requested :
			(number > sdc->disk_set_number[drive]);
		if (qualifies && number < match_number) {
			free(match);
			match = xstrdup(de->d_name);
			match_number = number;
		}
	}
	closedir(dir);
	if (!match && !requested) {
		sdc->disk_set_number[drive] = 0;
		return cocosdc_mount_disk_set_number(sdc, drive, 1);
	}
	if (!match) {
		return 0;
	}

	sds path = sdsnew(sdc->disk_set_dir[drive][0] == '/' ? "" : "/");
	path = sdscatsds(path, directory = sdsnew(sdc->disk_set_dir[drive]));
	path = sdscat(path, "/");
	path = sdscat(path, match);
	free(match);
	sdsfree(directory);
	char *saved_dir = xstrdup(sdc->disk_set_dir[drive]);
	bool ok = cocosdc_mount_image(sdc, drive, path, 0, 0) == 0;
	sdsfree(path);
	if (ok) {
		sdc->disk_set_dir[drive] = saved_dir;
		sdc->disk_set_number[drive] = match_number;
	} else {
		free(saved_dir);
	}
	return ok;
}

static uint8_t command_mount_image(struct cocosdc *sdc) {
	unsigned drive = sdc->command & (sdc->sdc2 ? 3 : 1);
	if (sdc->buffer[1] != ':') {
		return COCOSDC_STATUS_NOT_FOUND;
	}

	bool raw = sdc->buffer[0] == 'm';
	char *leaf = (char *)sdc->buffer + 2;
	leaf[253] = 0;
	return cocosdc_mount_image(sdc, drive, leaf, raw, 1);
}

static bool cocosdc_wildcard_match(const char *pattern, const char *name) {
	const char *star_pattern = NULL;
	const char *star_name = NULL;
	while (*name) {
		if (*pattern == '*') {
			star_pattern = ++pattern;
			star_name = name;
		} else if (*pattern == '?' ||
			   tolower((unsigned char)*pattern) ==
			   tolower((unsigned char)*name)) {
			pattern++;
			name++;
		} else if (star_pattern) {
			pattern = star_pattern;
			name = ++star_name;
		} else {
			return 0;
		}
	}
	while (*pattern == '*') {
		pattern++;
	}
	return !*pattern;
}

static void cocosdc_format_directory_record(uint8_t record[16],
		const char *name, bool directory, uint32_t size, bool write_protected) {
	memset(record, ' ', 11);
	record[11] = directory ? 0x10 : write_protected ? 0x01 : 0;
	record[12] = 0;
	record[13] = 0;
	record[14] = 0;
	record[15] = 0;
	if (strcmp(name, ".") == 0 || strcmp(name, "..") == 0) {
		memcpy(record, name, strlen(name));
		return;
	}
	const char *dot = strrchr(name, '.');
	size_t name_length = dot ? (size_t)(dot - name) : strlen(name);
	if (name_length > 8) {
		name_length = 8;
	}
	memcpy(record, name, name_length);
	if (dot && dot[1]) {
		size_t extension_length = strlen(dot + 1);
		if (extension_length > 3) {
			extension_length = 3;
		}
		memcpy(record + 8, dot + 1, extension_length);
	}
	if (!directory) {
		record[12] = size >> 24;
		record[13] = size >> 16;
		record[14] = size >> 8;
		record[15] = size;
	}
}

static bool cocosdc_set_current_directory(struct cocosdc *sdc, const char *path) {
	if (path && (strcmp(path, "DIRECTORY NOT FOUND") == 0 ||
	    strcmp(path, "PATHNAME IS INVALID") == 0 ||
	    strcmp(path, "HARDWARE ERROR") == 0 ||
	    strcmp(path, "SDC NOT READY") == 0)) {
		LOG_MOD_WARN("cocosdc",
				"ignoring SDC Explorer error text used as directory: %s\n",
				path);
		path = "/";
	}
	sds relative = cocosdc_card_path(sdc, *path ? path : "/");
	if (!relative) {
		return 0;
	}
	sds filename = cocosdc_card_filename(sdc, path && *path ? path : "/");
	struct stat st;
	bool ok = filename && stat(filename, &st) == 0 && S_ISDIR(st.st_mode);
	if (ok) {
		free(sdc->card_cwd);
		sdc->card_cwd = xstrdup(relative);
		LOG_MOD_DEBUG(2, "cocosdc", "current directory: /%s\n",
				sdc->card_cwd);
	} else {
		LOG_MOD_DEBUG(2, "cocosdc", "set current directory failed: %s\n",
				path);
	}
	sdsfree(filename);
	sdsfree(relative);
	return ok;
}

static bool cocosdc_start_directory_listing(struct cocosdc *sdc, const char *path) {
	char *request = xstrdup(path);
	for (char *c = request; *c; c++) {
		if (*c == '\\') {
			*c = '/';
		}
	}
	bool absolute_request = *request == '/';
	char *normalized = xstrdup(request);
	char *pattern = strrchr(request, '/');
	char *directory;
	if (pattern) {
		*pattern++ = 0;
		directory = request;
	} else {
		pattern = request;
		directory = "";
	}
	sds filename = cocosdc_card_filename(sdc,
			*directory ? directory : (absolute_request ? "/" : "."));
	DIR *dir = filename ? opendir(filename) : NULL;
	if (!dir) {
		sdsfree(filename);
		free(normalized);
		free(request);
		return 0;
	}

	free(sdc->directory_records);
	sdc->directory_records = NULL;
	sdc->directory_count = 0;
	sdc->directory_position = 0;

	sds listed = cocosdc_card_path(sdc,
			*directory ? directory : (absolute_request ? "/" : "."));
	bool parent_entry = listed && *listed &&
		(strcmp(pattern, "*") == 0 || strcmp(pattern, "*.*") == 0);
	sdsfree(listed);
	if (parent_entry) {
		uint8_t *records = realloc(sdc->directory_records,
				16 * (sdc->directory_count + 1));
		if (!records) {
			closedir(dir);
			sdsfree(filename);
			free(normalized);
			free(request);
			return 0;
		}
		sdc->directory_records = records;
		cocosdc_format_directory_record(
				records + 16 * sdc->directory_count++,
				"..", 1, 0, 0);
	}

	struct dirent *de;
	bool ok = 1;
	while (ok && (de = readdir(dir))) {
		if (strcmp(de->d_name, ".") == 0 || strcmp(de->d_name, "..") == 0) {
			continue;
		}
		if (!cocosdc_wildcard_match(pattern, de->d_name) &&
		    strcmp(pattern, "*.*") != 0) {
			continue;
		}
		sds fullpath = sdsnew(filename);
		if (sdslen(fullpath) &&
		    fullpath[sdslen(fullpath) - 1] != '/') {
			fullpath = sdscat(fullpath, "/");
		}
		fullpath = sdscat(fullpath, de->d_name);
		struct stat st;
		bool found = stat(fullpath, &st) == 0;
		bool write_protected = found && access(fullpath, W_OK) != 0;
		sdsfree(fullpath);
		if (!found) {
			continue;
		}
		uint8_t *records = realloc(sdc->directory_records,
				16 * (sdc->directory_count + 1));
		if (!records) {
			ok = 0;
			break;
		}
		sdc->directory_records = records;
		cocosdc_format_directory_record(
				records + 16 * sdc->directory_count++,
				de->d_name, S_ISDIR(st.st_mode) != 0,
				st.st_size > 0xffffffff ? 0xffffffff :
					(uint32_t)st.st_size, write_protected);
	}
	closedir(dir);
	sdsfree(filename);
	free(request);
	if (!ok) {
		free(sdc->directory_records);
		sdc->directory_records = NULL;
		sdc->directory_count = 0;
		sdc->directory_listing = 0;
	} else {
		sdc->directory_listing = 1;
		// Store the pattern absolutely so snapshot restore does
		// not replay it against a different current directory.
		sds absolute = sdsnew("/");
		if (!absolute_request && sdc->card_cwd && *sdc->card_cwd) {
			absolute = sdscat(absolute, sdc->card_cwd);
			absolute = sdscat(absolute, "/");
		}
		absolute = sdscat(absolute,
				absolute_request ? normalized + 1 : normalized);
		char *pattern_copy = xstrdup(absolute);
		sdsfree(absolute);
		free(sdc->directory_pattern);
		sdc->directory_pattern = pattern_copy;
	}
	free(normalized);
	return ok;
}

static bool cocosdc_write_directory_page(struct cocosdc *sdc) {
	memset(sdc->buffer, 0, 256);
	if (!sdc->directory_records ||
	    sdc->directory_position > sdc->directory_count) {
		sdc->directory_position = sdc->directory_count;
	}
	unsigned count = sdc->directory_count - sdc->directory_position;
	if (count > 16) {
		count = 16;
	}
	if (count) {
		memcpy(sdc->buffer,
				sdc->directory_records + 16 * sdc->directory_position,
				16 * count);
		sdc->directory_position += count;
	}
	sdc->phase = COCOSDC_PHASE_DATA_OUT;
	sdc->status = COCOSDC_STATUS_BUSY | COCOSDC_STATUS_READY;
	sdc->buffer_position = 0;
	sdc->buffer_length = 256;
	return 1;
}

static sds cocosdc_new_card_filename(struct cocosdc *sdc, const char *path) {
	sds relative = cocosdc_card_path(sdc, path);
	if (!relative || !*relative) {
		sdsfree(relative);
		return NULL;
	}
	char *leaf = strrchr(relative, '/');
	sds parent;
	if (leaf) {
		*leaf++ = 0;
		parent = sdsnew("/");
		parent = sdscatsds(parent, relative);
	} else {
		leaf = relative;
		parent = sdsnew("/");
	}
	sds filename = cocosdc_card_filename(sdc, parent);
	sdsfree(parent);
	if (!filename) {
		sdsfree(relative);
		return NULL;
	}
	if (filename[sdslen(filename) - 1] != '/') {
		filename = sdscat(filename, "/");
	}
	filename = sdscat(filename, leaf);
	sdsfree(relative);
	return filename;
}

static uint8_t cocosdc_create_directory(struct cocosdc *sdc, const char *path) {
	sds filename = cocosdc_new_card_filename(sdc, path);
	if (!filename) {
		return COCOSDC_STATUS_NOT_FOUND;
	}
	struct stat st;
	if (stat(filename, &st) == 0) {
		sdsfree(filename);
		return COCOSDC_STATUS_IN_USE;
	}
#ifdef WINDOWS32
	bool ok = _mkdir(filename) == 0;
#else
	bool ok = mkdir(filename, 0775) == 0;
#endif
	sdsfree(filename);
	return ok ? 0 : COCOSDC_STATUS_HARDWARE;
}

static bool cocosdc_path_in_use(struct cocosdc *sdc, const char *path) {
	sds relative = cocosdc_card_path(sdc, path);
	if (!relative || !*relative) {
		sdsfree(relative);
		return 1;
	}
	bool in_use = 0;
	for (unsigned drive = 0; drive < 4 && !in_use; drive++) {
		const char *mounted = sdc->mounted_path[drive];
		if (!mounted || *mounted != '/') {
			continue;
		}
		size_t length = sdslen(relative);
		in_use = c_strncasecmp(mounted + 1, relative, length) == 0 &&
			(mounted[1 + length] == 0 ||
			 mounted[1 + length] == '/');
	}
	sdsfree(relative);
	if (!in_use) {
		sds filename = cocosdc_card_filename(sdc, path);
		for (unsigned drive = 0; filename && drive < 4 && !in_use;
		     drive++) {
			in_use = cocosdc_same_file(filename,
					sdc->ui_hd_filename[drive]);
		}
		sdsfree(filename);
	}
	return in_use;
}

static uint8_t cocosdc_delete_path(struct cocosdc *sdc, const char *path) {
	if (cocosdc_path_in_use(sdc, path)) {
		return COCOSDC_STATUS_IN_USE;
	}
	sds filename = cocosdc_card_filename(sdc, path);
	if (!filename) {
		return COCOSDC_STATUS_NOT_FOUND;
	}
	int result = remove(filename);
	sdsfree(filename);
	return result == 0 ? 0 : COCOSDC_STATUS_IN_USE;
}

static uint8_t cocosdc_rename_path(struct cocosdc *sdc, const char *oldpath,
		const char *newpath) {
	if (cocosdc_path_in_use(sdc, oldpath)) {
		return COCOSDC_STATUS_IN_USE;
	}
	sds old_filename = cocosdc_card_filename(sdc, oldpath);
	sds new_filename = cocosdc_new_card_filename(sdc, newpath);
	if (!old_filename || !new_filename) {
		sdsfree(old_filename);
		sdsfree(new_filename);
		return COCOSDC_STATUS_NOT_FOUND;
	}
	struct stat st;
	if (stat(new_filename, &st) == 0) {
		sdsfree(old_filename);
		sdsfree(new_filename);
		return COCOSDC_STATUS_IN_USE;
	}
	int result = rename(old_filename, new_filename);
	sdsfree(old_filename);
	sdsfree(new_filename);
	return result == 0 ? 0 : COCOSDC_STATUS_HARDWARE;
}

static uint8_t cocosdc_create_and_mount_image(struct cocosdc *sdc,
		unsigned drive, const char *path) {
	uint8_t status = cocosdc_mount_image(sdc, drive, path, 0, 0);
	if (status != COCOSDC_STATUS_NOT_FOUND) {
		return status;
	}
	if (sdc->param[0] || sdc->param[1] || sdc->param[2]) {
		return COCOSDC_STATUS_HARDWARE;
	}

	sds existing = cocosdc_card_filename(sdc, path);
	if (existing) {
		sdsfree(existing);
		return COCOSDC_STATUS_IN_USE;
	}
	sds filename = cocosdc_new_card_filename(sdc, path);
	if (!filename) {
		return COCOSDC_STATUS_NOT_FOUND;
	}
	struct stat st;
	if (stat(filename, &st) == 0) {
		sdsfree(filename);
		return COCOSDC_STATUS_IN_USE;
	}
	FILE *f = fopen(filename, "wb");
	bool ok = f != NULL;
	if (ok) {
		ok = fseek(f, 630 * 256 - 1, SEEK_SET) == 0 &&
			fputc(0, f) != EOF;
	}
	if (f) {
		ok = fclose(f) == 0 && ok;
	}
	if (!ok) {
		remove(filename);
		sdsfree(filename);
		return COCOSDC_STATUS_HARDWARE;
	}
	sdsfree(filename);
	status = cocosdc_mount_image(sdc, drive, path, 0, 0);
	return status;
}

static char *cocosdc_trim(char *s) {
	while (isspace((unsigned char)*s)) {
		s++;
	}
	char *end = s + strlen(s);
	while (end > s && isspace((unsigned char)end[-1])) {
		*--end = 0;
	}
	return s;
}

static void cocosdc_load_startup_config(struct cocosdc *sdc) {
	if (!sdc->card_dir || !*sdc->card_dir) {
		return;
	}

	sds filename = cocosdc_card_filename(sdc, "STARTUP.CFG");
	if (!filename) {
		LOG_MOD_DEBUG(1, "cocosdc", "STARTUP.CFG: not found\n");
		return;
	}
	FILE *f = fopen(filename, "r");
	if (!f) {
		LOG_MOD_WARN("cocosdc", "%s: cannot open STARTUP.CFG\n",
				sdc->card_dir);
		sdsfree(filename);
		return;
	}

	LOG_MOD_DEBUG(1, "cocosdc", "startup config: %s\n", filename);
	char line[512];
	unsigned line_number = 0;
	while (fgets(line, sizeof(line), f)) {
		line_number++;
		if (!strchr(line, '\n') && !feof(f)) {
			int c;
			while ((c = fgetc(f)) != '\n' && c != EOF) {
			}
			LOG_MOD_WARN("cocosdc", "%s:%u: line too long\n",
					filename, line_number);
			continue;
		}

		char *entry = cocosdc_trim(line);
		if (strlen(entry) >= 3 &&
		    (unsigned char)entry[0] == 0xef &&
		    (unsigned char)entry[1] == 0xbb &&
		    (unsigned char)entry[2] == 0xbf) {
			entry += 3;
			entry = cocosdc_trim(entry);
		}
		if (!*entry || *entry == '#' || *entry == ';') {
			continue;
		}
		char *equals = entry + 1;
		while (isspace((unsigned char)*equals)) {
			equals++;
		}
		if ((entry[0] == 'D' || entry[0] == 'd') && *equals == '=') {
			char *directory = cocosdc_trim(equals + 1);
			if (!cocosdc_set_current_directory(sdc, directory)) {
				LOG_MOD_WARN("cocosdc", "%s:%u: could not set directory %s\n",
						filename, line_number, directory);
			}
			continue;
		}
		if (entry[0] < '0' || entry[0] > '9' || *equals != '=') {
			LOG_MOD_WARN("cocosdc", "%s:%u: invalid entry\n",
					filename, line_number);
			continue;
		}

		unsigned drive = entry[0] - '0';
		unsigned drive_count = sdc->sdc2 ? 4 : 2;
		if (drive >= drive_count) {
			LOG_MOD_WARN("cocosdc",
					"%s:%u: drive %u is not supported\n",
					filename, line_number, drive);
			continue;
		}
		char *leaf = cocosdc_trim(equals + 1);
		if (!*leaf) {
			LOG_MOD_WARN("cocosdc", "%s:%u: missing filename\n",
					filename, line_number);
			continue;
		}
		if (cocosdc_mount_image(sdc, drive, leaf, 0, 0) == 0) {
			LOG_MOD_DEBUG(1, "cocosdc",
					"startup drive %u mounted from %s\n",
					drive, leaf);
		} else {
			LOG_MOD_WARN("cocosdc",
					"%s:%u: could not mount %s in drive %u\n",
					filename, line_number, leaf, drive);
		}
	}
	if (ferror(f)) {
		LOG_MOD_WARN("cocosdc", "%s: error reading STARTUP.CFG\n",
				filename);
	}
	fclose(f);
	sdsfree(filename);
}

static void command_finish_write(struct cocosdc *sdc) {
	if ((sdc->command & 0xf0) == 0xe0 ||
	    ((sdc->command & 0xf0) == 0x60 && sdc->sdc2)) {
		sdc->buffer[255] = 0;
		LOG_MOD_DEBUG(2, "cocosdc", "command data: %.80s\n",
				(char *)sdc->buffer);
		bool ok = 0;
		if (sdc->buffer[1] == ':' &&
		    (sdc->buffer[0] == 'D' || sdc->buffer[0] == 'd')) {
			ok = cocosdc_set_current_directory(sdc,
					(char *)sdc->buffer + 2);
		} else if (sdc->buffer[1] == ':' &&
			   (sdc->buffer[0] == 'L' || sdc->buffer[0] == 'l')) {
			ok = cocosdc_start_directory_listing(sdc,
					(char *)sdc->buffer + 2);
		} else if (sdc->buffer[1] == ':' &&
			   (sdc->buffer[0] == 'K' || sdc->buffer[0] == 'k')) {
			uint8_t status = cocosdc_create_directory(sdc,
					(char *)sdc->buffer + 2);
			if (status) {
				command_fail(sdc, status);
				return;
			}
			ok = 1;
		} else if (sdc->buffer[1] == ':' &&
			   (sdc->buffer[0] == 'X' || sdc->buffer[0] == 'x')) {
			uint8_t status = cocosdc_delete_path(sdc,
					(char *)sdc->buffer + 2);
			if (status) {
				command_fail(sdc, status);
				return;
			}
			ok = 1;
		} else if (sdc->buffer[1] == ':' &&
			   (sdc->buffer[0] == 'R' || sdc->buffer[0] == 'r')) {
			sdc->buffer[13] = 0;
			uint8_t status = cocosdc_rename_path(sdc,
					(char *)sdc->buffer + 2,
					(char *)sdc->buffer + 14);
			if (status) {
				command_fail(sdc, status);
				return;
			}
			ok = 1;
		} else if (sdc->buffer[1] == ':' &&
			   (sdc->buffer[0] == 'N' || sdc->buffer[0] == 'n')) {
			uint8_t status = cocosdc_create_and_mount_image(sdc,
					sdc->command & (sdc->sdc2 ? 3 : 1),
					(char *)sdc->buffer + 2);
			if (status) {
				command_fail(sdc, status);
				return;
			}
			ok = 1;
		} else if (sdc->buffer[1] == ':' &&
			   (sdc->buffer[0] == 'M' || sdc->buffer[0] == 'm')) {
			uint8_t status = command_mount_image(sdc);
			if (status) {
				command_fail(sdc, status);
				return;
			}
			ok = 1;
		}
		if (ok) {
			command_done(sdc);
		} else {
			command_fail(sdc, COCOSDC_STATUS_NOT_FOUND);
		}
		return;
	}
	unsigned drive = sdc->command & 0x03;
	if (!sdc->sdc2) {
		drive &= 1;
	}
	bool single_sided = (sdc->command & 0x08) != 0;
	if ((sdc->command & 0xf0) == 0xa0) {
		drive = sdc->command & 1;
		single_sided = (sdc->command & 0x02) != 0;
	}
	if (sdc->blockdev[drive]) {
		if (!cocosdc_flush_fdc_view(sdc, drive)) {
			command_fail(sdc, COCOSDC_STATUS_HARDWARE);
			return;
		}
		bool ok = sdc->raw_mount[drive] ?
			command_write_raw_sector(sdc, drive) :
			cocosdc_bd_write_logical(sdc->blockdev[drive],
						 command_lsn(sdc), sdc->buffer);
		if (!ok) {
			command_fail(sdc, COCOSDC_STATUS_HARDWARE);
			return;
		}
		if (sdc->blockdev_fdc_view[drive] &&
		    command_lsn(sdc) < 80 * 18) {
			unsigned lsn = command_lsn(sdc);
			struct vdisk_ctx *view_ctx =
				vdisk_ctx_new(sdc->blockdev_fdc_view[drive]);
			bool view_ok = view_ctx &&
				vdisk_write_sector(view_ctx, lsn / 18, 0,
						(lsn % 18) + 1, 256,
						sdc->buffer);
			if (view_ctx) {
				vdisk_ctx_free(view_ctx);
			}
			if (!view_ok) {
				command_fail(sdc, COCOSDC_STATUS_HARDWARE);
				return;
			}
		}
		command_done(sdc);
		return;
	}
	unsigned cyl, head, sector;
	struct vdisk *disk;
	struct vdisk_ctx *ctx;
	if (!command_map_lsn(sdc, drive, command_lsn(sdc), single_sided,
			     &cyl, &head, &sector, &disk, &ctx)) {
		command_fail(sdc, COCOSDC_STATUS_NOT_FOUND);
		return;
	}
	bool ok = vdisk_write_sector(ctx, cyl, head, sector, 256, sdc->buffer);
	vdisk_ctx_free(ctx);
	if (!ok) {
		command_fail(sdc, COCOSDC_STATUS_HARDWARE);
		return;
	}
	disk->dirty = 1;
	command_done(sdc);
}

// Real host file size and FAT-style attribute byte for the
// image mounted in a drive: $10 directory, $04 SDF, $02
// hidden, $01 locked (read-only).  Returns 0 if no mounted
// file can be stat'ed.

static bool cocosdc_mounted_file_info(struct cocosdc *sdc, unsigned drive,
		uint32_t *size_out, uint8_t *attr_out) {
	sds filename = NULL;
	if (sdc->ui_hd_filename[drive]) {
		filename = sdsnew(sdc->ui_hd_filename[drive]);
	} else if (sdc->mounted_path[drive] && *sdc->mounted_path[drive]) {
		filename = cocosdc_card_filename(sdc,
				sdc->mounted_path[drive]);
	}
	if (!filename) {
		return 0;
	}
	struct stat st;
	bool ok = stat(filename, &st) == 0;
	if (ok) {
		*size_out = st.st_size > 0xffffffff ? 0xffffffff :
			(uint32_t)st.st_size;
		uint8_t attr = 0;
		if (S_ISDIR(st.st_mode)) {
			attr |= 0x10;
		}
		const char *leaf = strrchr(filename, '/');
		leaf = leaf ? leaf + 1 : filename;
		const char *dot = strrchr(leaf, '.');
		if (dot && c_strcasecmp(dot, ".sdf") == 0) {
			attr |= 0x04;
		}
		if (*leaf == '.') {
			attr |= 0x02;
		}
		if (!(st.st_mode & (S_IWUSR | S_IWGRP | S_IWOTH))) {
			attr |= 0x01;
		}
		*attr_out = attr;
	}
	sdsfree(filename);
	return ok;
}

static void command_extended(struct cocosdc *sdc, uint8_t command) {
	unsigned drive = command & 0x03;
	if (!sdc->sdc2) {
		drive &= 1;
	}
	if (sdc->param[0] == 'V') {
		unsigned version = sdc->sdc2 ? 0x0215 : 0x0129;
		sdc->param[1] = version >> 8;
		sdc->param[2] = version;
		sdc->version_reply[0] = sdc->param[1];
		sdc->version_reply[1] = sdc->param[2];
		sdc->version_pending[0] = sdc->version_pending[1] = 1;
		command_done(sdc);
		return;
	}
	if (sdc->param[0] == 'e') {
		sdc->param[2] = 0;
		command_done(sdc);
		return;
	}
	if (sdc->param[0] == 'g') {
		command_done(sdc);
		return;
	}
	if (sdc->param[0] == '+') {
		if (cocosdc_mount_disk_set_number(sdc, 0, 0)) {
			command_done(sdc);
		} else {
			command_fail(sdc, COCOSDC_STATUS_NOT_FOUND);
		}
		return;
	}
	if (sdc->param[0] == '#') {
		unsigned requested = sdc->param[1];
		if (requested > 9 ||
		    !cocosdc_mount_disk_set_number(sdc, 0, requested)) {
			command_fail(sdc, COCOSDC_STATUS_NOT_FOUND);
		} else {
			command_done(sdc);
		}
		return;
	}
	if (sdc->param[0] == 'C') {
		LOG_MOD_DEBUG(2, "cocosdc", "get current directory: /%s\n",
				sdc->card_cwd ? sdc->card_cwd : "");
		memset(sdc->buffer, 0, 256);
		if (sdc->card_cwd && *sdc->card_cwd) {
			const char *leaf = strrchr(sdc->card_cwd, '/');
			leaf = leaf ? leaf + 1 : sdc->card_cwd;
			uint8_t record[16] = {0};
			cocosdc_format_directory_record(record, leaf, 1, 0, 0);
			memcpy(sdc->buffer, record, 16);
			sdc->buffer[11] = 0x10;
			sdc->status = COCOSDC_STATUS_BUSY | COCOSDC_STATUS_READY;
		} else {
			// At the card root the name record is zeroed
			// and status bits 4 and 7 are set.
			sdc->status = COCOSDC_STATUS_FAILED |
				COCOSDC_STATUS_NOT_FOUND;
		}
		sdc->phase = COCOSDC_PHASE_DATA_OUT;
		sdc->buffer_position = 0;
		sdc->buffer_length = 256;
		return;
	}
	if (sdc->param[0] == '>') {
		if (!sdc->directory_listing) {
			command_fail(sdc, COCOSDC_STATUS_NOT_FOUND);
			return;
		}
		cocosdc_write_directory_page(sdc);
		return;
	}
	if (sdc->param[0] == 'I') {
		memset(sdc->buffer, 0, 256);
		memset(sdc->buffer, ' ', 11);
		uint32_t size = 0;
		uint8_t attr = 0;
		bool have_file_info = cocosdc_mounted_file_info(sdc, drive,
							&size, &attr);
		if (have_file_info) {
			// Real file size, including any header.
		} else if (sdc->blockdev[drive]) {
			size = cocosdc_bd_logical_sectors(sdc->blockdev[drive]) * 256;
		} else {
			struct vdisk *disk = sdc->vdrive_interface ?
				vdrive_disk_in_drive(sdc->vdrive_interface, drive) : NULL;
			struct vdisk_ctx *ctx = disk ? vdisk_ctx_new(disk) : NULL;
			struct vdisk_info info;
			if (!ctx || !vdisk_get_info(ctx, &info)) {
				if (ctx) {
					vdisk_ctx_free(ctx);
				}
				command_fail(sdc, 0);
				return;
			}
			vdisk_ctx_free(ctx);
			size = info.num_cylinders * info.num_heads *
				info.num_sectors * 256;
		}
		const char *name = sdc->mounted_name[drive];
		if (name) {
			const char *dot = strrchr(name, '.');
			size_t stem_length = dot ? (size_t)(dot - name) : strlen(name);
			if (stem_length > 8) {
				stem_length = 8;
			}
			memcpy(sdc->buffer, name, stem_length);
			if (dot && dot[1]) {
				size_t extension_length = strlen(dot + 1);
				if (extension_length > 3) {
					extension_length = 3;
				}
				memcpy(sdc->buffer + 8, dot + 1, extension_length);
			}
		}
		LOG_MOD_DEBUG(2, "cocosdc",
				"image info drive %u: %.8s.%.3s\n",
				drive, (char *)sdc->buffer, (char *)sdc->buffer + 8);
		sdc->buffer[11] = attr;
		sdc->buffer[28] = size;
		sdc->buffer[29] = size >> 8;
		sdc->buffer[30] = size >> 16;
		sdc->buffer[31] = size >> 24;
		sdc->phase = COCOSDC_PHASE_DATA_OUT;
		sdc->status = COCOSDC_STATUS_BUSY | COCOSDC_STATUS_READY;
		sdc->buffer_position = 0;
		sdc->buffer_length = 256;
		return;
	}
	if (sdc->param[0] == 'Q') {
		uint32_t file_size;
		uint8_t file_attr;
		if (cocosdc_mounted_file_info(sdc, drive, &file_size,
					      &file_attr)) {
			uint32_t sectors = file_size / 256;
			sdc->param[0] = sectors >> 16;
			sdc->param[1] = sectors >> 8;
			sdc->param[2] = sectors;
			command_done(sdc);
			return;
		}
		if (sdc->blockdev[drive]) {
			uint32_t sectors = cocosdc_bd_logical_sectors(sdc->blockdev[drive]);
			sdc->param[0] = sectors >> 16;
			sdc->param[1] = sectors >> 8;
			sdc->param[2] = sectors;
			command_done(sdc);
			return;
		}
		struct vdisk *disk = sdc->vdrive_interface ?
			vdrive_disk_in_drive(sdc->vdrive_interface, drive) : NULL;
		struct vdisk_ctx *ctx = disk ? vdisk_ctx_new(disk) : NULL;
		struct vdisk_info info;
		if (!ctx || !vdisk_get_info(ctx, &info)) {
			if (ctx) {
				vdisk_ctx_free(ctx);
			}
			command_fail(sdc, COCOSDC_STATUS_NOT_FOUND);
			return;
		}
		vdisk_ctx_free(ctx);
		uint32_t sectors = info.num_cylinders * info.num_heads * info.num_sectors;
		sdc->param[0] = sectors >> 16;
		sdc->param[1] = sectors >> 8;
		sdc->param[2] = sectors;
		command_done(sdc);
		return;
	}
	if (sdc->param[0] >= '0' && sdc->param[0] <= '7') {
		sdc->rom_bank = sdc->param[0] - '0';
		command_done(sdc);
		return;
	}
	command_fail(sdc, COCOSDC_STATUS_HARDWARE);
}

static void command_write(struct cocosdc *sdc, uint8_t command) {
	LOG_MOD_DEBUG(2, "cocosdc", "command $%02x params %02x %02x %02x\n",
			command, sdc->param[0], sdc->param[1], sdc->param[2]);
	sdc->version_pending[0] = sdc->version_pending[1] = 0;
	bool abort_stream = (command & 0xf0) == 0xd0;
	if (!abort_stream) {
		sdc->stream_active = 0;
	}
	sdc->command = command;
	sdc->status = COCOSDC_STATUS_BUSY;
	sdc->eight_bit_transfer = 0;
	switch (command & 0xf0) {
	case 0x40:
		command_rtc(sdc, command);
		return;
	case 0x10:
		if (!sdc->sdc2) {
			break;
		}
		sdc->eight_bit_transfer = (command & 0x04) != 0;
		command_read_sector(sdc, command);
		return;
	case 0x30:
		if (!sdc->sdc2) {
			break;
		}
		sdc->eight_bit_transfer = (command & 0x04) != 0;
		command_write_sector(sdc, command);
		return;
	case 0x80:
		sdc->eight_bit_transfer = (command & 0x04) != 0;
		command_read_sector(sdc, command);
		return;
	case 0x90:
		if ((command & 0xf8) != 0x90) {
			break;
		}
		sdc->eight_bit_transfer = (command & 0x04) != 0;
		sdc->stream_block = command_lsn(sdc);
		sdc->stream_final = 0;
		if (!command_stream_block(sdc)) {
			if (!(sdc->status & COCOSDC_STATUS_FAILED)) {
				command_fail(sdc, COCOSDC_STATUS_NOT_FOUND);
			}
		}
		return;
	case 0xa0:
		sdc->eight_bit_transfer = (command & 0x08) != 0;
		command_write_sector(sdc, command);
		return;
	case 0xc0:
		command_extended(sdc, command);
		return;
	case 0xe0:
		sdc->phase = COCOSDC_PHASE_DATA_IN;
		sdc->status = COCOSDC_STATUS_BUSY | COCOSDC_STATUS_READY;
		sdc->buffer_position = 0;
		sdc->buffer_length = 256;
		return;
	case 0x60:
		if (!sdc->sdc2) {
			break;
		}
		sdc->phase = COCOSDC_PHASE_DATA_IN;
		sdc->status = COCOSDC_STATUS_BUSY | COCOSDC_STATUS_READY;
		sdc->buffer_position = 0;
		sdc->buffer_length = 256;
		return;
	case 0xd0:
		if (sdc->stream_active) {
			sdc->phase = COCOSDC_PHASE_IDLE;
			sdc->status = COCOSDC_STATUS_READY;
			sdc->buffer_position = sdc->buffer_length = 0;
			sdc->stream_active = 0;
			return;
		}
		if (sdc->param[0] != '#') {
			break;
		}
		if (sdc->param[1] > 9 ||
		    !cocosdc_mount_disk_set_number(sdc, 0, sdc->param[1])) {
			command_fail(sdc, COCOSDC_STATUS_NOT_FOUND);
		} else {
			command_done(sdc);
		}
		return;
	default:
		break;
	}
	command_fail(sdc, COCOSDC_STATUS_HARDWARE);
}

static uint8_t command_read(struct cocosdc *sdc, unsigned reg) {
	if (reg == 0) {
		return sdc->status;
	}
	if (reg >= 2 && reg <= 3) {
		sdc->version_pending[reg - 2] = 0;
	}
	if (sdc->phase == COCOSDC_PHASE_DATA_OUT && reg >= 2) {
		return command_data_read(sdc, reg - 2);
	}
	return sdc->param[reg - 1];
}

static void command_data_write(struct cocosdc *sdc, unsigned data_reg, uint8_t value) {
	if (sdc->buffer_length > sizeof(sdc->buffer)) {
		sdc->buffer_length = sizeof(sdc->buffer);
	}
	if (sdc->buffer_position > sdc->buffer_length) {
		sdc->buffer_position = sdc->buffer_length;
	}
	if (sdc->eight_bit_transfer && data_reg == 0) {
		return;
	}
	if (sdc->buffer_position < sdc->buffer_length) {
		sdc->buffer[sdc->buffer_position++] = value;
	}
	if (sdc->buffer_position == sdc->buffer_length) {
		command_finish_write(sdc);
	}
}

static uint8_t command_data_read(struct cocosdc *sdc, unsigned data_reg) {
	uint8_t value = 0;
	if (sdc->buffer_length > sizeof(sdc->buffer)) {
		sdc->buffer_length = sizeof(sdc->buffer);
	}
	if (sdc->buffer_position > sdc->buffer_length) {
		sdc->buffer_position = sdc->buffer_length;
	}
	if (sdc->eight_bit_transfer && data_reg == 0) {
		return sdc->buffer_position ? sdc->buffer[sdc->buffer_position - 1] : 0;
	}
	if (sdc->buffer_position < sdc->buffer_length) {
		value = sdc->buffer[sdc->buffer_position++];
	}
	if (sdc->buffer_position == sdc->buffer_length) {
		if ((sdc->command & 0xf8) == 0x90 && !sdc->stream_final) {
			if (command_stream_block(sdc)) {
				return value;
			}
			if (sdc->status & COCOSDC_STATUS_FAILED) {
				return value;
			}
		}
		command_done(sdc);
	}
	return value;
}
