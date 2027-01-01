# CoCo SDC / SDC-2 Emulation: Clean-Room Reimplementation Report

> **Current-status note:** This is a historical, clean-room development record.
> It preserves early discoveries and mistakes as well as later corrections.
> The branch now additionally supports SDCX filesystem operations, disk sets,
> 512-byte streaming, SDC-2 LBA/RTC commands, raw-file 256-byte logical I/O,
> version-reply persistence, and Space Raid compatibility. Read the addenda
> and limitations before treating an early statement as the current behavior.

## Purpose

This document records the requirements, architecture, discoveries, mistakes,
and verification performed while implementing CoCo SDC and SDC-2 emulation
in XRoar. It is intended as a clean-room reimplementation guide for a later
implementation against a generic XRoar source tree.

It describes observable behavior and an implementation design. A future implementation should use this as a behavioral specification, not as a patch to copy mechanically.

## Executive Summary

The implementation adds:

- Original CoCo SDC and SDC-2 cartridge profiles.
- Automatic ROM discovery for `sdcdos` and `sdcdos2`.
- Eight 16 KB emulated ROM/Flash banks.
- CoCo and Dragon controller register conventions.
- WD2793 FDC emulation for CoCo and WD2797 for Dragon.
- CoCo SDC command mode and its 4-register protocol.
- Mounting DSK/JVC/VDK/DMK images through the controller.
- Mounting VHD/IDE/IMG-style 256-byte block devices.
- 24-bit logical-sector reads and writes.
- Runtime `DRIVE` mount/eject support.
- `STARTUP.CFG` drive mounting.
- FAT-like, case-insensitive host path resolution under a configured SD-card root.
- Drive information and sector-count responses used by SDC-DOS.
- ROM bank selection for banks 0 and 1.
- CoCo SDC startup diagnostics.

The resulting scope supports the common SDC-DOS workflow: boot, mount disk images, inspect mappings with `DRIVE`, use directory and BASIC disk operations through the emulated FDC or LBA interface, and access large hard-disk-style images.

It does **not** implement a complete FAT/filesystem controller, Flash
programming, SDF images, every SDC-2 ROM operation, long-name directory
records, or the RTC drift commands.

---

## 1. Design Context

### 1.1 Hardware model

A CoCo SDC combines several distinct subsystems:

1. A cartridge ROM window.
2. Eight banks of 16 KB Flash.
3. A WD177x/WD279x-compatible floppy-controller interface.
4. CoCo SDC command mode, which reuses the same hardware register window.
5. An SD-card controller that interprets paths and mounts files.
6. Logical-sector access to mounted images.
7. Drive-mapping metadata used by SDC-DOS commands such as `DRIVE`.

The implementation must not model the SD card as merely a block image or merely a directory. It needs two views:

- A host backing directory (`sdc-dir`) for named image lookup.
- Per-virtual-drive mounted media objects used by SDC-DOS and the FDC/LBA commands.

### 1.2 Important distinction: controller state versus backend state

Opening an image in a host-side file abstraction is not sufficient. SDC-DOS determines whether a drive is mounted from the controller's `I` command response. Therefore each virtual drive needs all of the following:

- A backend object.
- A mounted/ejected state.
- An 8.3 display name.
- A byte size or sector geometry.
- Correct command responses.

An early implementation opened images but did not retain the mounted filename. `DRIVE` consequently looked empty even though host-side sector access was possible.

### 1.3 XRoar integration points

A clean implementation should integrate at these surfaces:

- Cartridge part allocation/initialisation/finish/free.
- Cartridge config completion and default profiles.
- Part database registration.
- Build-system source registration.
- ROM list/search registration.
- WD279x component creation and delegate wiring.
- XRoar `vdrive` and `vdisk` APIs.
- XRoar `blockdev` APIs for large/raw sector images.
- UI media notifications, especially hard-drive filename messages.
- Snapshot serialization.
- Logging.
- README and changelog/version metadata.

---

## 2. Configuration Model

### 2.1 Cartridge profiles

Add two built-in profiles:

```text
cart cocosdc
cart-desc "CoCo SDC"
cart-type cocosdc

cart cocosdc2
cart-desc "SDC-2"
cart-type cocosdc
```

Both use one cartridge part implementation. The concrete profile name selects original SDC versus SDC-2 behavior.

### 2.2 ROM lists

Register default ROM searches:

```text
romlist cocosdc=sdcdos,SDC-DOS
romlist cocosdc2=sdcdos2
```

Expected use:

- Original CoCo SDC: `sdcdos.rom` or explicit `-cart-rom FILE`.
- SDC-2: `sdcdos2.rom` or explicit `-cart-rom FILE`.
- Do not use the ROM from the original SDC SETUP disk as an SDC-2 ROM.

### 2.3 Cartridge option

Define:

```text
cart-opt sdc-dir=PATH
```

`sdc-dir` is the host directory representing the root of the SD card. It is used for:

- Runtime controller mount commands.
- `STARTUP.CFG` lookup.
- Case-insensitive path lookup.

Example:

```text
cart cocosdc
    cart-opt sdc-dir=/Users/example/.xroar
```

### 2.4 Recommended configuration behavior

Populate controller ROM bank 0 during part finalisation:

- Explicit `cart-rom` if supplied.
- Otherwise `@cocosdc` or `@cocosdc2`.

Populate bank 1:

- Explicit `cart-rom2` if supplied.
- Otherwise `@rsdos`.

The generic XRoar config system needs to permit cartridge-specific options to be parsed after the normal cartridge configuration is initialised.

---

## 3. Part and Component Architecture

### 3.1 Device state

At minimum, retain:

- `bool sdc2`
- `bool dragon_addressing`
- `bool command_mode`
- `bool startup_pending`
- controller command phase
- controller status
- command byte
- three parameter bytes
- 256-byte transfer buffer
- transfer length/position
- 8-bit transfer mode
- physical FDC latch state
- ROM bank
- Flash register mirror
- SD-card root
- four drive backend handles
- four mounted-name strings
- FDC object
- virtual-drive interface
- block-device-to-FDC view objects

Original SDC exposes two virtual slots. SDC-2 exposes four.

### 3.2 Component selection

Select the machine's register and FDC model from the machine architecture:

- CoCo: WD2793.
- Dragon: WD2797.

The address layout also changes on Dragon.

### 3.3 Lifecycle

Recommended lifecycle:

1. Allocate the cartridge and initialise zero state.
2. Initialise generic ROM cartridge support.
3. Parse cartridge-specific options.
4. Determine SDC/SDC-2 and CoCo/Dragon variants.
5. Create the appropriate WD279x child component.
6. In `finish`, find the component, create the ROM bank object, load banks, and register UI notifications.
7. On hard reset, restore ROM bank state and mark `STARTUP.CFG` processing pending.
8. Do not apply `STARTUP.CFG` during `finish` or immediately during reset; defer it until the first SDC controller command.
9. On detach/free, release virtual drives, backend handles, mounted names, UI registration, and ROM data.

### 3.4 Why startup processing is deferred

An important lifecycle issue appeared during integration:

- The cartridge was created.
- `STARTUP.CFG` mounted drive 0.
- XRoar subsequently broadcast global `hd_filename` state for its normal hard-drive slots.
- The CoCo SDC's HD notification handler interpreted the empty broadcast as an eject request.
- The backend was therefore unmounted before SDC-DOS queried it.

The fix is to set a `startup_pending` flag on hard reset and process `STARTUP.CFG` on the first CoCo SDC command. By then, cartridge attachment and global UI/state updates are complete.

A cleaner future design should avoid coupling generic hard-drive UI messages to SDC virtual drives. If the architecture permits separate UI tags for SDC media, use them instead.

---

## 4. ROM/Flash Banks

### 4.1 Hardware capacity

The real cartridge contains eight 16 KB Flash banks:

```text
8 × 16 KB = 128 KB
```

The active bank is visible in the cartridge ROM window.

Address a ROM bank with:

```text
ROM offset = (rom_bank << 14) | (cartridge_address & 0x3fff)
```

### 4.2 Initial bank map

CoCo:

- Bank 0: SDC-DOS.
- Bank 1: RS-DOS.
- Banks 2–7: unpopulated unless extended.

Original SDC on Dragon:

- Bank 0: SDC-DOS ROM slot if explicitly accessed.
- Bank 4: `dplus-sdc`.
- Bank 5: Dragon DOS compatibility.
- Reset starts in bank 4.

SDC-2 on Dragon:

- Bank 0: SDC-2 ROM.
- Bank 1: RS-DOS.
- Bank 2: Dragon DOS compatibility.
- Reset starts in bank 0.

### 4.3 Implemented runtime bank switching

The extended command dispatcher accepts ASCII `0` and `1` and selects the corresponding bank:

```text
parameter B = '0' -> ROM bank 0
parameter B = '1' -> ROM bank 1
```

This supports the SDC-DOS flow that switches between SDC-DOS and RS-DOS.

### 4.4 Not implemented

- User-selectable banks 2–7 through SDC firmware commands.
- DIP-switch selection.
- Flash erase/programming semantics.
- Persistence of programmed banks.
- Full `RUN @n` semantics.
- Flash control-register responses beyond the current compatibility mirror.

A later implementation should either:

- Keep banks as immutable ROM-like data, explicitly documenting that limitation; or
- Model them as persistent mutable 128 KB Flash with sector erase and byte programming.

---

## 5. Hardware Register Map

The cartridge logic is limited to `$FF40–$FF4F`.

### 5.1 CoCo addressing

- Latch: `$FF40`
- Flash data/control: `$FF42/$FF43`
- Controller/FDC registers: `$FF48–$FF4B`

### 5.2 Dragon addressing

- Controller/FDC registers: `$FF40–$FF43`
- Latch: `$FF48`
- Flash data/control: `$FF4A/$FF4B`

This convention should be derived from the machine architecture, not a command-line or global setting.

### 5.3 Command mode

Writing `$43` to the latch enters SDC command mode. In that mode, the four controller registers are interpreted as:

- Register 0: command/status.
- Register 1: parameter B.
- Registers 2 and 3: parameter/data transfer.

Writing any other latch value leaves command mode and configures the physical FDC.

### 5.4 Physical FDC mode

Outside command mode:

- Registers use normal WD279x read/write behavior.
- The latch controls drive selection, density, side, HALT, and NMI behavior.
- CoCo and Dragon have different latch encodings.
- DRQ and INTRQ feed HALT/FIRQ/NMI according to platform.

---

## 6. Command Protocol State Machine

Use an explicit phase:

- Idle.
- Data in.
- Data out.

Also retain:

- 256-byte buffer.
- Current transfer position.
- Current length.
- 8-bit transfer flag.

### 6.1 Parameter timing

The ROM writes parameters before writing the command byte:

```text
Write B to controller register 1
Write X.H to register 2
Write X.L to register 3
Write command to register 0
```

### 6.2 16-bit transfer convention

Most transfers alternate or use controller registers 2 and 3 according to the SDC protocol. The implemented dispatcher accepts data on `reg >= 2` and advances a byte per access.

### 6.3 8-bit transfer convention

Some read/write commands set bit 2 or bit 3 in their command code:

- Read bit 2 for `$8x`.
- Write bit 3 for `$Ax`.
- SDC-2 LBA commands use their documented high-speed variant.

When 8-bit transfer is active, skip one of the paired data-register writes/reads as required by the emulated protocol. This logic should be isolated and covered by focused protocol tests in a future implementation.

### 6.4 Status bits used

```text
$01 BUSY
$02 READY
$04 INVALID
$08 HARDWARE
$10 NOT_FOUND
$20 IN_USE
$40 WRITE_PROTECT
$80 FAILED
```

Busy and ready are set while transferring a block. A complete command clears status. Failures use bit 7 plus a reason bit.

---

## 7. Implemented Controller Commands

### 7.1 Mount image

Command:

```text
$E0 or $E1
```

Data:

```text
M:path/to/image
m:path/to/raw
```

Behavior:

- Drive is selected by bit 0.
- `M:` uses format recognition and FDC/LBA access.
- `m:` treats data as raw blocks.
- `M:` with no filename ejects the drive.
- Paths are resolved beneath `sdc-dir`.
- Successful mounts retain a display name.

SDC-2 additionally accepts the mount command in its documented `$60` command family.

### 7.2 Get mounted-image information

Command:

```text
$C0 or $C1, parameter = 'I'
```

Return a 256-byte block:

- Bytes 0–7: 8-character name, space-padded.
- Bytes 8–10: 3-character extension, space-padded.
- Byte 11: attributes, currently zeroed.
- Bytes 28–31: file size, least-significant byte first.
- Remaining bytes: zero.

This record is used by SDC-DOS `DRIVE`. It is critical to return the actual mounted filename, not a generic placeholder such as `DISKIMG DSK`.

### 7.3 Query sector count

Command:

```text
$C0 or $C1, parameter = 'Q'
```

Return the 24-bit number of 256-byte sectors through the three parameter registers, high byte first.

### 7.4 Logical-sector read

Command:

```text
$80–$8F
```

Inputs:

- Drive bit.
- Optional single-sided LSN flag.
- 24-bit LSN in the parameters.

Return one 256-byte sector.

For a VHD/IDE/IMG block device, issue a direct 256-byte LSN read. For a `vdisk`, translate the LSN to cylinder/head/sector using the disk geometry.

### 7.5 Logical-sector write

Command:

```text
$A0–$AF
```

Receive one 256-byte sector and commit after the final byte.

For a DSK-like image, mark the virtual disk dirty so normal XRoar writeback behavior applies. For a block device, write the LSN immediately.

### 7.6 Version

Command:

```text
$C0, parameter = 'V'
```

Return:

- Original SDC: firmware version `0x0129`.
- SDC-2: firmware version `0x0215`.

These values should be treated as compatibility identifiers and verified against the intended ROM/firmware target in a future implementation.

### 7.7 ROM-bank select

Command:

```text
$C0, parameter = '0' or '1'
```

Select ROM bank 0 or 1.

### 7.8 Compatibility acknowledgements

The implementation returns success for the following auxiliary extended parameters:

- `'e'`
- `'g'`

These are deliberately minimal acknowledgements. A future implementation should identify the exact ROM usage and determine whether richer state is required.

---

## 8. Image Backend Strategy

### 8.1 Disk-image backend

Use XRoar's `vdisk` subsystem for:

- DSK.
- JVC.
- VDK.
- DMK.

Benefits:

- Geometry detection.
- FDC-compatible track/sector access.
- Existing dirty/writeback behavior.
- Support for common emulator image formats.

### 8.2 Block-device backend

Use XRoar's `blockdev` abstraction for:

- VHD-style sector arrays.
- IDE/IMG files treated as raw block storage.
- Raw `m:` mounts.

The block device must report 256-byte sectors for the implemented logical-sector command path.

### 8.3 FDC view of large images

SDC-DOS can access drive images through physical-style FDC commands. For a block device larger than a normal floppy, create a read-only synthetic floppy view:

- 80 tracks/cylinders.
- 1 side.
- 18 sectors/track.
- 256 bytes/sector.
- First sector identifier 1.
- First 1,440 LSNs copied from the backing block device.

This mirrors the documented fallback where a hard-disk image is accessed through the floppy interface.

Current limitations:

- This view is read-only.
- It is generated as an in-memory copy, not a live mapping.
- It is fixed to a 1-sided 80-track view.

A cleaner reimplementation could provide a live filtered backing adapter instead of copying sectors.

---

## 9. Path Resolution and `sdc-dir`

### 9.1 Security boundary

Never concatenate the requested path and perform an unchecked open. The current resolver:

- Normalizes `\` to `/`.
- Rejects leading `/`.
- Rejects DOS/Windows drive prefixes.
- Rejects empty path components.
- Rejects `.` and `..`.
- Resolves component-by-component below `sdc-dir`.
- Matches each component case-insensitively.

This is sufficient for the implemented subset but should be replaced by a reusable path abstraction in a future implementation.

### 9.2 FAT-style lookup behavior

A physical FAT SD card is effectively case-insensitive. Host filesystems are not consistently so. Resolve each filename component against `readdir()` entries:

1. Prefer an exact-case match.
2. Otherwise use a case-insensitive match.

If case-insensitive duplicate names exist, behavior is implementation-defined. Prefer exact match; otherwise select deterministically and log the ambiguity.

### 9.3 Differences from real SDC behavior

Not currently implemented:

- Current directory.
- `.` and `..` navigation.
- Wildcards in the filename component.
- Omitted extension inference.
- 8.3 validation.
- FAT short-name records.
- Long-to-short name conversion.

The implemented rejection of `.` and `..` is a deliberate security measure, not an exact emulation of the hardware. A complete filesystem implementation should parse navigation paths while guaranteeing containment below the configured root.

---

## 10. `STARTUP.CFG`

### 10.1 Purpose

On physical hardware, the Atmega controller reads `STARTUP.CFG` from the SD card root at power-up, before SDC-DOS. XRoar emulates this by loading the host file after attachment and before SDC-DOS's first mount-information query.

### 10.2 Supported syntax

Current parser supports:

```text
0=IMAGE.DSK
1=IMAGE.VHD
```

It also accepts:

- Leading/trailing whitespace.
- Whitespace around `=`.
- CRLF line endings.
- UTF-8 BOM at the beginning.
- Blank lines.
- `#` and `;` full-line comments.

Original SDC supports drive numbers 0 and 1. SDC-2 supports 0 through 3.

### 10.3 Processing rules

For each line:

1. Parse a one-digit drive.
2. Reject unsupported drives.
3. Trim the filename.
4. Resolve the filename below `sdc-dir`.
5. Mount using the same helper as an `M:` controller command.
6. Retain the mounted name and backend.
7. Log success or a specific warning.

### 10.4 `D=` not implemented

Real `STARTUP.CFG` supports:

```text
D=/CoCo/Games
```

That requires current-directory state and filesystem commands. It is currently reported as invalid rather than emulated.

### 10.5 Diagnostics

At normal verbosity, report:

```text
[cocosdc] SD card root: /path
[cocosdc] startup config: /path/STARTUP.CFG
[cocosdc] startup drive 0 mounted from IMAGE.VHD
[cocosdc] image info drive 0: IMAGE   .VHD
```

If absent:

```text
[cocosdc] STARTUP.CFG: not found
```

Malformed, overlong, unreadable, or unmountable lines must not be silently ignored.

---

## 11. Drive Metadata and `DRIVE`

SDC-DOS's `DRIVE` command uses the `I` extended command. It does not query the host directly.

Required per-drive metadata:

- Mounted flag.
- Backend object.
- Display filename.
- Size.
- Attributes/write protection.

The clean implementation rule is:

> Never report only “backend open.” Construct the same metadata a real controller would return from its FAT directory entry.

The implementation retains the leaf filename and synthesizes an 8.3-style record. It currently pads with spaces, truncates to 8.3, and writes the file size in little-endian bytes.

Future improvements:

- Uppercase/format according to FAT short-name rules.
- Preserve valid 8.3 names exactly.
- Return write-protect, hidden, directory, and SDF attributes.
- Return creation/modification fields when applicable.
- Handle missing or invalid names.
- Report failure if metadata and backend state diverge.

---

## 12. LSN Mapping

For images with geometry, the command receives a 24-bit LSN. With a normal geometry:

```text
head   = (LSN / sectors_per_track) % heads
cylinder = LSN / (sectors_per_track × heads)
sector = (LSN % sectors_per_track) + first_sector_id
```

If the command requests single-sided addressing and the image is double-sided:

```text
LSN = (LSN / sectors_per_track) * heads * sectors_per_track
    + (LSN % sectors_per_track)
```

This maps a logical single-sided sequence onto side 0 tracks of a double-sided image.

Reject:

- Missing images.
- Non-256-byte sector geometry.
- Zero-sector geometry.
- Cylinder beyond the image.

---

## 13. FDC Integration

### 13.1 Existing XRoar facilities reused

The implementation delegates physical floppy timing and command decoding to XRoar's WD279x component and `vdrive` interface.

Wire:

- Density.
- Direction.
- Drive.
- Side selection.
- Step.
- Read/write byte.
- IDAM creation/read.
- DRQ.
- INTRQ.
- Index pulse.
- Track-zero state.
- Write protection.
- Timing/delegate updates.

### 13.2 MPI correctness change

The physical RS-DOS cartridge originally decoded accesses outside `$FF40–$FF4F` too broadly. In an MPI containing both CoCo SDC and RS-DOS, this could cause incorrect overlap.

RS-DOS reads/writes were restricted to:

```text
(address & 0xfff0) == 0xff40
```

This is a tightly coupled integration fix required for predictable MPI behavior.

---

## 14. Snapshot and Serialization

Serialize:

- Command mode.
- Phase.
- Status.
- Command.
- Parameter bytes.
- Data buffer.
- Transfer length and position.
- 8-bit transfer mode.
- FDC latch and interrupt state.
- ROM bank.
- Flash-register mirror.
- SDC versus SDC-2 selection.
- RTC offset.
- SD-card root and current directory.
- Raw-mode flag and absolute guest path for each mounted drive.

Mounted drive paths are reopened during deserialization after the SD root and
raw-mode flags have been restored. Directory-page position, disk-set
navigation state, and active backend file handles are still not fully
serialized:

- Restore a listing page from its saved directory/pattern/position rather than
  relying on in-memory records.
- Preserve each drive's disk-set directory and numeric suffix.
- Treat a snapshot in the middle of a transfer and startup processing
  consistently.

A reimplementation should define a single persistent media representation and
restore/reopen drives plus disk-set/listing state as one transaction.

---

## 15. Startup and UI Interaction

### 15.1 Shared media-message pitfall

The implementation initially listened to `ui_tag_hd_filename`, the generic hard-drive message group. That was reused by XRoar's two normal hard-drive slots and caused startup media to be ejected by unrelated state broadcasts.

Lessons:

1. Do not bind controller-specific media to generic UI state unless slot ownership is explicit.
2. `-load-hd0` and `-load-hd1` are not the same namespace as CoCo SDC virtual drives.
3. Deferring startup loading masked the issue but did not remove the architectural coupling.

### 15.2 Better future design

Create separate tags/events:

- `ui_tag_sdc_filename`
- `ui_tag_sdc_mount`
- `ui_tag_sdc_eject`

or allow a component/source identifier in UI messages. Then:

- IDE drive 0 cannot affect SDC drive 0.
- Initial UI state replay cannot erase startup mounts.
- Multiple CoCo SDC instances, if permitted, do not conflict.

---

## 16. Logging Convention

XRoar's convention is:

```c
LOG_MOD_DEBUG(level, "module", "message\n", ...);
```

Recommended levels:

- Level 1: startup/configuration/media state.
- Level 2: commands, mapping, latch changes, mount operations.
- Level 3: sector data and low-level protocol traces.

Use warnings for user-actionable errors:

- Config unreadable.
- Invalid entry.
- Unsupported drive.
- Missing file.
- Mount failure.
- Transfer/path errors.

Do not silently turn an invalid configuration into success.

The relevant normal startup messages should be visible at level 1:

```text
[cocosdc] SD card root: ...
[cocosdc] startup config: ...
[cocosdc] startup drive 0 mounted from ...
```

---

## 17. Build and Product Integration

To move CoCo SDC from an experimental feature to normal availability:

1. Add `cocosdc.c` to normal source lists.
2. Register the `cocosdc_part` in the part database unconditionally for supported builds.
3. Add default `cocosdc` and `cocosdc2` profiles.
4. Add ROM-list entries.
5. Keep Ikon/other experimental devices behind their original build condition.
6. Document the cart profiles and `sdc-dir`.
7. Update version and changelog.

The work did not require a new external dependency.

---

## 18. Verification Performed

### 18.1 Build

The full XRoar executable was rebuilt through the existing build system.

Result:

- Build succeeded.
- Existing macOS OpenGL and CoreAudio deprecation warnings remained.
- No new compiler errors.
- `git diff --check` passed.

### 18.2 Startup config test

Using:

```text
0=68SDC.VHD
1=SDC-1.DSK
```

Observed:

```text
[cocosdc] SD card root: /home/example/.xroar
[cocosdc] startup config: /home/example/.xroar/STARTUP.CFG
[cocosdc] startup drive 0 mounted from 68SDC.VHD
[cocosdc] startup drive 1 mounted from SDC-1.DSK
[cocosdc] command $c0 params 49 00 80
[cocosdc] image info drive 0: 68SDC   .VHD
[cocosdc] command $c1 params 03 00 00
[cocosdc] image info drive 1: SDC-1   .DSK
```

This confirms:

- `STARTUP.CFG` was found.
- Both images were opened.
- The drives retained their mounts after global attachment events.
- SDC-DOS received usable 8.3 mount metadata.

### 18.3 Case-insensitive test

A temporary test used:

- File: `MixedCase.Dsk`
- Config: `0=mIxEdCaSe.dSk`

The image mounted successfully. This validates component-wise case-insensitive lookup.

### 18.4 SDC-DOS command trace

At boot and after invoking `DRIVE`, traces included:

```text
command $c0 params 49 00 80
command $c1 params 49 00 80
```

This demonstrated that SDC-DOS obtains drive mapping through the `I` command.

### 18.5 Not fully verified

The following need automated tests in a cleaner reimplementation:

- Sector reads/writes across every supported image format.
- 8-bit versus 16-bit transfer modes.
- Double-sided-to-single-sided LSN mapping.
- Write-protect and invalid-LSN status bits.
- Ejection while a transfer is active.
- Mounting from nested directories.
- Long/ambiguous paths.
- Mount failure rollback.
- Soft/hard reset behavior.
- Snapshot round trips with mounted media.
- SDC-2 four-drive variants.
- Dragon register/latch behavior.

---

## 19. What Is Still Missing

### 19.1 SD-card filesystem

- Current directory.
- Get/set directory.
- Directory listing pages.
- Wildcards.
- Create/delete directory.
- Delete file.
- FAT-compatible directory records.
- 8.3 path validation and matching.

### 19.2 Mount/image operations

- Mount-new (`N:` / `n:`).
- New DSK/SDF creation.
- Extensionless filename matching.
- Multi-image sets and button behavior.
- DriveWire mappings.

### 19.3 Formats

- SDF format and raw-track behavior.
- Deleted-data-mark and CRC fault status.
- More precise VHD/IDE interpretation.
- JVC/VDK header edge cases as required by the SDC firmware, rather than generic XRoar loaders.

### 19.4 Controller features

- 512-byte stream mode.
- Stream abort.
- Disk-set next/select.
- More complete miscellaneous command acknowledgement.
- Full status-bit fidelity.

### 19.5 Flash

- Erase bank/sector.
- Program data.
- Select all eight banks.
- Verify writes.
- Persistent Flash contents.
- CoCo 1 timing issues for Flash programming.
- DIP-switch bank selection.

### 19.6 State/persistence

- Complete mounted-media snapshot state.
- Restore host filenames safely.
- Preserve the controller's current directory.
- Preserve a mount's raw versus structured mode.

---

## 20. Recommended Clean Architecture

Rather than one large cartridge file, a future reimplementation should separate these concerns:

```text
cocosdc.c/h
    Cartridge part lifecycle, ROM window, addresses, FDC latch

cocosdc_protocol.c/h
    Command registers, status, transfer state machine, command decoding

cocosdc_media.c/h
    Per-drive state, mount/eject, image backend selection

cocosdc_filesystem.c/h
    Host-backed FAT-like path and directory operations

cocosdc_startup.c/h
    STARTUP.CFG parser

cocosdc_flash.c/h
    Optional persistent Flash emulation
```

Define a per-drive object:

```text
drive:
    mounted
    raw_block_mode
    display_name
    host_path
    backend_kind
    vdisk_handle
    blockdev_handle
    disk_geometry
    file_size
    write_protected
```

Define a command as an explicit decoded request:

```text
command:
    opcode
    drive
    flags
    parameter bytes
    input_length
    output_length
```

This avoids scattering drive, LSN, and transfer decisions across mount and command handlers.

---

## 21. Proposed Test Plan for a Reimplementation

### 21.1 Unit-level

1. Status success/failure transitions.
2. 16-bit and 8-bit buffer transfer.
3. 8.3 metadata construction.
4. Sector-count endian conversion.
5. LSN geometry mapping.
6. `STARTUP.CFG` parsing variants.
7. Case-insensitive path components.
8. Traversal and absolute-path rejection.
9. Mount/eject cleanup.
10. Missing/backend-error rollback.

### 21.2 Integration-level

1. Boot SDC-DOS.
2. `DRIVE` reports startup mounts.
3. `DIR` reads a mounted floppy.
4. A `DSKINI` or equivalent operation writes correctly.
5. Mount a different image with `DRIVE`.
6. Eject with an empty mount path.
7. Read a VHD sector through HDB/DOS-style commands.
8. Restart after a hard reset.
9. Switch cartridge bank and return.
10. Run under MPI alongside RS-DOS.

### 21.3 Snapshot

1. Mount an image.
2. Read/write data.
3. Save snapshot.
4. Reset/eject/restart.
5. Load snapshot.
6. Confirm `DRIVE`, reads, and writes use the restored image.

---

## 22. Lessons Learned

### 22.1 Opening a file is not the same as mounting it

Controller metadata must be modeled alongside backend state.

### 22.2 Do not process startup configuration too early

Wait until cartridge attachment and generic UI state initialisation have settled.

### 22.3 Do not overload generic HD-slot messages

SDC virtual drives are a separate namespace.

### 22.4 Trace the ROM before implementing protocols

Observing actual SDC-DOS command sequences identified that `DRIVE` relies on the `I` command and allowed a much narrower first implementation.

### 22.5 Parse official directory records

The `I` response is not arbitrary. It must be a usable 8.3 directory-entry record.

### 22.6 Keep host paths separate from guest paths

Guest paths are FAT-like and case-insensitive. Host paths require containment, normalization, and deterministic matching.

### 22.7 Preserve exact cleanup order

On eject/re-mount:

1. Eject virtual/FDC views.
2. Close block devices.
3. Clear metadata.
4. Mount the replacement.
5. Publish new metadata only after success.

### 22.8 Warn at user-facing level

Silent mount failure looks like successful configuration followed by an empty drive. Log both successful lookup and per-entry mount results.

### 22.9 Separate minimum compatibility from full emulation

The implementation can be useful with only:

- Mount.
- Image info.
- Size.
- Sector read/write.

A full FAT controller is a separate project and should not be necessary for basic SDC-DOS compatibility.

---

## 23. Suggested Milestones for a Fresh Implementation

### Milestone 1: Cartridge skeleton

- Build integration.
- Profiles and ROM lists.
- ROM bank display.
- CoCo/Dragon register selection.
- WD2793/WD2797 component.

### Milestone 2: FDC compatibility

- Latch.
- DRQ/INTRQ.
- One DSK image through `vdrive`.
- MPI with RS-DOS.

### Milestone 3: SDC protocol

- Command mode.
- Parameter and 256-byte transfer state.
- Status transitions.
- Version and ROM bank select.

### Milestone 4: Image mount and I/O

- `M:`/`m:` mounting.
- `I` metadata.
- `Q` sector count.
- Logical read/write.

### Milestone 5: Startup

- `sdc-dir`.
- `STARTUP.CFG`.
- Deferred processing.
- User-visible diagnostics.

### Milestone 6: Hardening

- Tests.
- Snapshot persistence.
- Correct failure rollback.
- UI namespace separation.

### Milestone 7: Full filesystem

- Current directory.
- Directory listings.
- Wildcards.
- New/delete operations.

### Milestone 8: Hardware completion

- SDF.
- Streaming.
- Disk sets/button.
- Flash.

---

## 24. Current Coverage Estimate

The implementation now covers the commonly used SDCX, disk-image, sector I/O,
streaming, and disk-set command families, plus selected SDC-2 RTC/LBA behavior.

By common daily-use behavior, coverage is much higher:

- SDC-DOS boot.
- `DRIVE` status.
- Image mount/eject.
- Floppy-image use.
- Logical-sector disk access.
- Large hard-disk-style access.
- Startup automation.
- SDCX directory and file operations.
- Disk-set mounting.
- Continuous 512-byte streaming.
- Raw-file 256-byte logical sectors.
- Selected SDC-2 RTC and LBA commands.

The principal remaining gaps are complete FAT semantics, SDF/Flash handling,
SDC-2 long-name records, RTC drift, and firmware identification/application
behavior.

---

## 25. Source Areas Changed

The implementation touched:

- `src/cocosdc.c`: primary hardware and protocol implementation.
- `src/part.c`: part registration.
- `src/Makefile.am`: normal build inclusion.
- `src/xroar.c`: default cartridge profiles and ROM lists.
- `src/rsdos.c`: address decoding correction for MPI coexistence.
- `README`: user-facing cartridge and startup behavior.
- `ChangeLog`: feature documentation.
- `configure.ac`: development version bump.

At the final point represented by this report, the patch was approximately 1,100 lines added to the cartridge implementation plus integration/documentation changes. A cleaner future implementation should aim to reduce this by:

- Extracting reusable media/path helpers.
- Using separate generic controller/media abstractions.
- Adding command-state tests before extending command families.
- Avoiding shared generic UI media messages.

---

## 26. Clean-Room Boundary

This report intentionally focuses on:

- Observable protocol behavior.
- Officially documented register/command contracts.
- XRoar integration behavior.
- Test observations.
- Problems discovered during implementation.

It is not a substitute for reviewing the applicable hardware manuals, ROM behavior, and host emulator APIs. For a future implementation, verify:

- Every command code and status bit.
- Every SDC-2 delta.
- FAT directory entry layout.
- The target XRoar snapshot, UI, `vdisk`, and `blockdev` APIs.
- License constraints for any source material.

## Addendum A: SDC Explorer Validation

SDC Explorer 1.35 was added as a second integration target after the initial
SDC-DOS implementation. Its distributed source was used to enumerate the
actual CommSDC calls made by the program.

### A.1 Startup sequence

SDC Explorer performs the following sequence:

1. Mount `/SDCX.CFG` with `M:`.
2. If the mount returns not-found, mount/create it with `N:`.
3. Read the configuration through ordinary DSKCON sector access.
4. Unmount the configuration image.
5. Initiate `L:*.*`.
6. Read one or more pages using the `>` extended command.
7. Read the selected image directory through DSKCON.

This revealed two requirements not necessary for ordinary `DRIVE` operation:

- Extension-independent DSK detection for files such as `SDCX.CFG`.
- Controller status clearing at the beginning of a new command-mode session.

### A.2 Status lifecycle discovery

After a failed `M:/SDCX.CFG`, the controller returned failure/not-found.
SDC Explorer then entered command mode for the `N:` fallback. CommSDC first
waits for a non-busy, successful controller status. Leaving the old failure
status latched caused the fallback command to abort before its command byte was
sent.

Entering a fresh command-mode transaction therefore clears stale idle status.
An active data-transfer phase is not cleared.

### A.3 Extension-independent DSK loading

The CoCo SDC determines disk-image format from content rather than relying
only on the filename extension. SDC Explorer's configuration file is named
`SDCX.CFG` but contains a normal 35-track DSK image.

The XRoar integration now falls back to JVC/headerless DSK loading for an
unknown extension when:

- The file is at least the minimum DSK size.
- The file size is a multiple of 256 bytes.

The fallback must remain CoCo-SDC-specific so unrelated generic media loading
does not change behavior.

### A.4 Implemented directory/filesystem commands

SDC Explorer drove implementation of:

- `D:path`: set current directory.
- `C`: get current-directory leaf record; root returns failure/not-found.
- `L:path/pattern`: initiate directory listing.
- `>`: return the next 16-record directory page.
- `K:path`: create directory.
- `X:path`: delete file or empty directory.
- `R:<old-11-byte-name><new.ext>`: rename file/directory.
- `N:path`: create and mount a 630-sector DSK if absent.
- `D=/path` in `STARTUP.CFG`.

Directory records use:

- 8-byte filename.
- 3-byte extension.
- Attribute byte.
- Four-byte size in most-significant-byte-first order.

Wildcard `*` and `?` matching is performed on host directory names. SDC
Explorer supplies 11-byte space-padded filenames, so guest-path conversion
also understands those records.

### A.5 Current-directory behavior

The controller keeps a guest-relative current directory string. Relative
mount, listing, and file operations are resolved against it. Absolute paths
beginning with `/` originate at the SD root.

`.` is allowed as current location. `..` is resolved for directory navigation
but constrained to the configured root. This differs from the original
resolver, which rejected both for security simplicity.

### A.6 ROM bank selection

SDC Explorer can issue `RUN @0` through `RUN @7` from its Flash bank menu.
The controller selector therefore accepts ASCII `0` through `7`. ROM banks not
populated at startup still return the emulator's unpopulated ROM behavior;
Flash erase/programming remains unimplemented.

### A.7 SDC Explorer commands still outside the implementation

The remaining Explorer-visible areas include:

- Full multi-disk directory mounting and next-disk behavior.
- SDF format and SDF-specific error/status handling.
- Flash population/programming and verification.
- Rename's exact FAT collision/attribute semantics.
- Complete session path reconstruction with all edge cases.
- Real floppy copy/format operations beyond XRoar's basic FDC emulation.

### A.8 Validation result

With `STARTUP.CFG` mounting `SDCX.DSK` in drive 0:

- SDC Explorer booted and launched.
- Missing `SDCX.CFG` was detected.
- `N:/SDCX.CFG` created and mounted a 161,280-byte 35-track DSK image.
- SDC Explorer unmounted it.
- `L:*.*` succeeded.
- Directory page commands `>` succeeded.
- The emulator reached the Explorer main/UI path rather than stalling in
  controller communication.

### A.9 BASIC launch validation

SDC Explorer's launch path was tested with `TEST/TEST-0.DSK`, containing one
tokenized BASIC file, `TEST0.BAS`.

The complete sequence was verified:

1. `D:TEST` changes the controller current directory.
2. `M:TEST-0  DSK` resolves the padded FAT 8.3 record to
   `TEST/TEST-0.DSK`.
3. SDC Explorer reads the mounted disk directory.
4. Pressing Enter saves SDCX state by mounting `/SDCX.CFG`.
5. Repeated `C` commands walk back to the SD root.
6. `D:/TEST` restores the controller current directory.
7. SDC Explorer remounts `TEST-0.DSK`.
8. BASIC executes `DRIVE 0:RUN"TEST0.BAS"`.

Result:

```text
THIS IS TEST0.DSK
```

The root `C` response required special handling: it returns
`FAILED | NOT_FOUND` in idle state, with no data transfer. Non-root `C`
responses return a 256-byte data block containing the current directory's
8.3 record and READY/BUSY status. Leaving root `C` in data-out phase caused
the save/restore walk to be interpreted incorrectly and surfaced SDCX's
`DIRECTORY NOT FOUND` error.

### A.10 Manual SDC Explorer acceptance tests

The following were exercised interactively against a disposable SD-card root:

Passed:

- Root directory listing.
- Entering and leaving `TEST`.
- Mounting `TEST-0.DSK` and `TEST-1.DSK` as the working drive 0.
- Launching `TEST0.BAS` and `TEST1.BAS`.
- Restoring SDCX's saved current directory and selected disk.
- Creating an empty directory.
- Returning with `..`.
- Deleting an empty directory.
- Creating a new 35-track DSK.
- Browsing an empty DSK.
- Renaming a DSK.
- Deleting a DSK.
- Renaming an empty directory.
- Sorting the file pane and re-reading it in unsorted order.
- Extended view sizes and directory attributes.
- Read-only host-file `R` attribute.
- Mounting a selected disk into SDC drive 1.
- OS-9 image recognition and boot of NitrOS-9.
- Configuration save and persistence.
- Initial mounting of a numbered disk set from a directory.

Observed or documented behavior:

- Normal SDCX selection mounts the selected DSK in drive 0 silently. The
  appearance of the internal file list is the visible confirmation.
- Shift-1 explicitly mounts the selected DSK in drive 1 and reports a message.
- Exiting SDCX may leave drive 0 empty after configuration save; this is not
  evidence that drive 0 was never mounted.
- Toggling sorting off does not immediately unsort an already-loaded array;
  changing disks or forcing a re-read restores host/on-disk order.

Defects found and corrected:

- Parent `..` records were omitted from non-root listings. A real `..`
  directory record is now emitted.
- Duplicate directory creation returned `NOT_FOUND`; it now returns `IN_USE`.
- Renaming a directory produced a host path such as `TEMP2.   ` because the
  blank FAT extension was retained. Guest path normalisation now removes
  trailing dot/space padding from new paths.
- Mounted image metadata retained the unformatted 11-byte FAT name. It now
  normalises `TEST-1  DSK` to `TEST-1.DSK` for SDC-DOS `DRIVE`.

### A.11 Disk-set support

SDCX's Shift-M operation sends a mount command containing a directory name.
The CoCo SDC controller therefore supports directory-as-disk-set behavior:

1. Scan the directory for names ending in a digit from 1 through 9.
2. Mount the image with the lowest matching numeric suffix.
3. Remember the directory and current suffix separately from the mounted
   filename.
4. On the controller's next-disk command, advance to the next suffix.
5. Wrap to suffix 1 if no greater suffix exists.

Extended commands are also implemented for:

- `+`: mount the next disk in the set.
- `#`: mount a requested suffix, or next when the selector is zero.

Initial Shift-M disk-set mounting was verified with:

```text
SET/GAME1.DSK
SET/GAME2.DSK
```

and SDCX displayed the files from `GAME1.DSK`.

The remaining hardware/UI gap is the physical CoCo SDC button or an equivalent
XRoar action. The controller path can advance a disk set when invoked, but no
existing cartridge-button UI action currently calls it.

### A.12 MPI selector read-back and SDCX floppy operations

SDCX's MPI detector is in `DETECTMPI`:

1. Save `$FF7F`.
2. Load `$CC`.
3. XOR it with `$FF7F`.
4. Write the result back.
5. Read `$FF7F`.
6. Compare for exact equality.
7. Restore the saved selector.

The old XRoar MPI implementation wrote the full byte to routing state but read
back only:

```text
(CTS_ROUTE << 4) | P2_ROUTE
```

That discards bits 2-3 and 6-7. Consequently SDCX detects no MPI and reports
`MULTI-PAK REQUIRED`, even when XRoar is using an MPI with CoCo SDC and
RS-DOS carts.

The corrected MPI implementation stores the complete selector byte and returns
it at `$FF7F`, while continuing to derive route state only from the real slot
bits. The full byte is included in MPI snapshot state.

This is a core XRoar change, not CoCo SDC-specific behavior.

Open verification item:

- Real Tandy MPI hardware behavior for full selector-byte read-back must still
  be confirmed. VCC currently fails the minimal BASIC probe, which may mean
  VCC has the same normalized-read-back implementation as older XRoar.

Minimal mailing-list hardware probe:

```basic
10 P=PEEK(&HFF7F):W=P XOR &HCC:POKE &HFF7F,W:R=PEEK(&HFF7F):POKE &HFF7F,P:PRINT "W=";W;" R=";R:IF R=W THEN PRINT "PASS" ELSE PRINT "FAIL"
```

The probe restores the original selector byte. Ask the tester to report `W=`
and `R=`. If real hardware does not preserve full-byte read-back, the SDCX
detector's behavior and the core emulation fix require reconsideration rather
than assumption.

### A.13 Remaining manual test areas

Not yet fully completed:

- Physical floppy read/copy operations.
- Floppy write/copy operations.
- Floppy format and side/track options.
- Disk-set next-button UI.
- Flash-bank behavior in slots beyond populated bank 0/1.
- Complete session restoration after a clean process restart under all
  `STARTUP.CFG` combinations.

These should be tested after the real-hardware MPI response is known.

### A.14 SDC-2 RTC review update

The SDC-2 command set now includes:

- `$40`: 24-hour time.
- `$41`: 12-hour time with AM/PM in bit 7.
- `$42`: year, weekday/month, and day.
- `$44`: set 24-hour time.
- `$45`: set 12-hour time.
- `$46`: set date.

The RTC uses host local time plus an emulated offset. SET commands modify the
offset rather than the host clock. The offset is serialized in snapshots.

SDC-2 four-drive addressing was corrected for `$6x` mount/create operations,
and the `$D0/#` disk-set command dispatch was added. The prior `$E0/$E1`
original-SDC convention remains unchanged.

RTC drift commands, ROM identify/apply commands, and NitrOS-9 driver-level
validation remain outside the implemented scope. A valid `sdcdos2.rom` is
still required to test normal SDC-DOS 2 startup and `GET$`/`SET$`.

Verification without the SDC-2 ROM:

- A configuration was started with the SDC-2 cart profile and a placeholder
  original-SDC ROM.
- Command `$40` entered the RTC dispatcher successfully.
- No original-SDC profile regression was observed in the build.

### A.15 Focused code-review cleanup

A later review of the full original-to-current diff identified and corrected:

- Reject 512-byte block-device logical-sector writes instead of zero-filling
  or truncating sectors.
- Update the synthetic FDC view after a successful 256-byte LBA write.
- Allow small 256-byte-sector VHDs to create a partial 80-track FDC view.
- Reject symlink components below `sdc-dir` before mount or mutation.
- Restore mounted image paths, raw-mode state, CWD, and RTC offset from
  snapshots.
- Use two drive bits for SDC-2 `$6x` mount/create operations.
- Dispatch the documented `$D0` mount-in-disk-set command.

Snapshot media restoration uses an absolute guest path so a drive previously
mounted from a different current directory does not become relative to the
wrong CWD during restore.

The synthetic FDC view remains intentionally read-only and covers the first
1,440 LSNs of a 256-byte-sector block device. LBA sectors beyond that range
are still directly accessible but have no FDC view.

A second review pass additionally corrected:

- Disk-set initial selection validates the selected member through the same
  symlink-safe path resolver.
- Directory enumeration stats entries using the resolved host directory path,
  preserving case-insensitive lookup on case-sensitive hosts.
- `?` wildcards require one character instead of matching end-of-string.
- Snapshot state includes active listing pattern/position and disk-set
  directory/number.
- Legacy MPI snapshots whose selector tag is absent reconstruct that register
  from the restored route fields.

Completed MPI validation:

- After the selector read-back change, SDCX accepted the emulated MPI.
- Shift-D reached the physical/RS-DOS FDC directory.
- The expected `XROAR-0.BAS` entry from the configured host disk was shown.

### A.16 NitrOS-9 SDC-2 Clock2 module

A standalone NitrOS-9 `Clock2` source and assembled module were created:

- `clock2_sdc2.asm`
- `clock2_sdc2`

The module:

- Selects MPI slot 3, matching NitrOS-9's CoCo default.
- Restores the previous MPI selector after every access.
- Uses `$42` to retrieve date and weekday.
- Uses `$40` to retrieve 24-hour time.
- Uses `$46` and `$44` for `F$STime`.
- Updates `D.Year`, `D.Month`, `D.Day`, `D.Hour`, `D.Min`, and `D.Sec`.
- Updates `D.Daywk` on Level 2 and above.
- Uses a bounded busy poll and leaves Clock2's previous values untouched when
  the SDC-2 reports failure.

The initial Level 1 build was 262 bytes but corrupted a CoCo 3 Level 2 screen.
The module must be assembled against the Level 2 CoCo 3 `defsfile`.  The
working Level 2 build is 271 bytes, passes OS-9 module CRC/header validation,
and boots successfully with the SDC-2 NitrOS-9 configuration under test.
