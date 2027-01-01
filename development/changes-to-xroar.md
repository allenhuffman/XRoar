# Changes to XRoar for CoCo SDC / SDC-2 Support

This branch adds CoCo SDC and SDC-2 emulation to XRoar. The work changes ten
core source/build files compared with upstream XRoar master. This document
explains why each file changed and separates functional requirements from
integration and bookkeeping changes.

## Summary

The primary implementation is in `src/cocosdc.c`. The other functional changes
make the cartridge a normal XRoar part, provide built-in profiles and ROM
searches, and fix two coexistence issues exposed while testing SDC Explorer.

## Files Changed

### `src/cocosdc.c`

This is the substantive cartridge implementation. The previous file was an
experimental placeholder.

The implementation adds:

- CoCo SDC and SDC-2 command handling.
- CoCo and Dragon controller addressing conventions.
- Eight 16 KB emulated ROM/Flash banks.
- WD2793/WD2797 FDC integration.
- Two-drive CoCo SDC and four-drive SDC-2 selection.
- DSK, JVC, VDK, DMK, VHD, IDE, IMG, and raw file mounting.
- `STARTUP.CFG` drive mounting.
- FAT-like, case-insensitive host path resolution under `sdc-dir`.
- SDCX directory, mount, create, delete, rename, and listing operations.
- 24-bit logical-sector reads and writes.
- 512-byte continuous streaming and abort behavior.
- Firmware version, image information, and sector-count responses.
- RTC GET/SET behavior for SDC-2.
- Disk-set and numeric disk-set mounting.
- Snapshot serialization.
- UI media notifications and mount-state tracking.

### `src/Makefile.am`

Moves `cocosdc.c` from the optional experimental source list into the normal
XRoar source list.

This is required so ordinary XRoar builds compile the cartridge implementation.

### `src/part.c`

Registers the `cocosdc` cartridge part outside the experimental-only part
database section.

This is required for `cart-type cocosdc` to resolve to the new implementation.

### `src/xroar.c`

Adds built-in cartridge and ROM configuration:

- `cart cocosdc` with the description `CoCo SDC`.
- `cart cocosdc2` with the description `SDC-2`.
- `cart-type cocosdc` for both profiles.
- `romlist cocosdc=sdcdos,SDC-DOS`.
- `romlist cocosdc2=sdcdos2`.

This makes the cartridge selectable without requiring users to define a
complete custom profile.

### `src/mpi.c`

Preserves the complete `$FF7F` Multi-Pak Interface selector byte and
serializes it in snapshots.

SDC Explorer tests MPI presence by writing a selector value and expecting the
full byte to read back. The previous implementation reconstructed the result
from normalized routing bits, losing bits SDCX expected to remain intact.

This is a compatibility fix exposed by CoCo SDC testing, rather than a new
cartridge registration requirement.

### `src/rsdos.c`

Restricts RS-DOS cartridge decode handling to the `$FF40-$FF4F` region.

CoCo SDC is commonly used beside an RS-DOS or physical FDC cartridge in an
MPI. The previous broader P2 decode could let the RS-DOS cartridge respond to
addresses outside its hardware region and interfere with another cartridge.

### `src/vdisk.c`

Adds a public wrapper for the existing JVC image loader.

CoCo SDC mounts files by SD-card name, so it must be able to try JVC geometry
even when a file has an unfamiliar or non-DSK extension.

### `src/vdisk.h`

Declares the JVC image-loader wrapper so `cocosdc.c` can call it.

Together, `vdisk.c` and `vdisk.h` provide a small reusable API extension; they
do not implement a new disk-image format.

### `src/blockdev.c`

This file has only a terminology/comment correction. It is listed in the
branch diff but does not provide required CoCo SDC behavior.

### `configure.ac`

Increments XRoar's development version.

This is release bookkeeping for the feature branch, not a functional
requirement for cartridge emulation.

## Functional vs. Integration Changes

The main architectural work is concentrated in:

- `src/cocosdc.c`
- `src/Makefile.am`
- `src/part.c`
- `src/xroar.c`

The following changes address integration or compatibility exposed by real
software:

- `src/mpi.c`
- `src/rsdos.c`
- `src/vdisk.c`
- `src/vdisk.h`

The following changes are documentation or version bookkeeping:

- `src/blockdev.c`
- `configure.ac`

## Important Compatibility Scope

Not all commands are emulated equally. The branch focuses on documented and
tested CoCo SDC/SDC-2 behavior, including:

- SDC-DOS.
- SDC Explorer 1.35.
- NitrOS-9 SDC-2 RTC testing.
- Space Raid's raw-file validation and streaming.

Known gaps remain documented in `development/cocosdc/implementation-report.md`,
including complete SDF/Flash behavior, SDC-2 long-name records, RTC drift, and
some firmware update/application behavior.
