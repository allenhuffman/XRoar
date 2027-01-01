# Experimental SDC-2 RTC / NitrOS-9 Material

These files were created while testing the emulated SDC-2 RTC:

- `clock2_sdc2.asm`: Level 2 NitrOS-9 `Clock2` module source using SDC-2 RTC
  GET/SET commands.
- `sdc2rtc.asm`: standalone NitrOS-9 RTC reader.
- BASIC programs: direct RTC command exercises and timing helpers.

The source is included for reproducibility and further development. Assembled
modules and DSK images are intentionally excluded.

This is experimental work, separate from the main XRoar source. It is not a
claim that the included driver is ready for arbitrary real SDC-2 firmware or
every NitrOS-9 configuration.
