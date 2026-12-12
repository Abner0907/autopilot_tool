# XZ Embedded (vendored)

The .xz decoder from [XZ Embedded](https://github.com/tukaani-project/xz-embedded),
the small decoder-only implementation Lasse Collin maintains alongside XZ Utils
(it is also what the Linux kernel and QGroundControl use). Licensed 0BSD - see
COPYING and AUTHORS, which are copied here unchanged.

It is vendored rather than taken from the system, because the app is built for
Windows and Android as well, where there is no liblzma to link against, and
because only the decoder is needed - a few files rather than a dependency.

Why the app needs it at all: PX4 stores its parameter metadata on the flight
controller as `/etc/extras/parameters.json.xz`, and that file is what the
Parameter Viewer downloads over MAVLink FTP so the descriptions it shows come
from the firmware actually flying rather than from a bundled copy.

## What is here

`xz.h`, `xz_private.h`, `xz_lzma2.h`, `xz_stream.h`, `xz_crc32.c`,
`xz_crc64.c`, `xz_dec_lzma2.c`, `xz_dec_stream.c` from `linux/`, plus
`xz_config.h` from `userspace/`. The BCJ filters, SHA-256 and the
concatenated-stream support are left out: PX4's file is a single LZMA2 stream
with a CRC64 check.

## Local changes

None - every file is upstream and unmodified, so updating means copying the
files over again. The one build setting this app needs, `XZ_USE_CRC64` (the
integrity check PX4's file carries), is set from CMakeLists.txt rather than
by editing `xz_config.h`.
