#!/usr/bin/env python3
"""
    tools/generate_vehicle_drone_key.py ********************************
    tools/generate_vehicle_drone_key.py **************************************
"""

import argparse
import hashlib
import re
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent
TARGET_FILE = REPO_ROOT / "app" / "src" / "ulog_decrypt.cpp"

KEY_SIZE = 32

# Must match kVehicleDroneSeed in ulog_decrypt.cpp exactly - the masked
# bytes only unmask correctly if both sides use the same seed. Read from
# the file itself (see load_seed()) rather than hardcoded here, so the two
# cannot silently drift apart if the seed is ever changed in the C++.
SEED_PATTERN = re.compile(
    r'const char\* const kVehicleDroneSeed = "((?:[^"\\]|\\.)*)";'
)

BEGIN_MARKER = "// BEGIN GENERATED VEHICLE_DRONE KEY"
END_MARKER = "// END GENERATED VEHICLE_DRONE KEY"

# Indentation the generated block sits at in ulog_decrypt.cpp - one level
# for the marker/declaration lines, one more for the byte rows inside the
# array initializer. Kept as constants so format_array_block and the regex
# below use the same numbers, rather than the block's own indentation being
# whatever was already on disk (see the note on the regex).
MARKER_INDENT = "    "
BYTE_ROW_INDENT = "      "

# Matches from the BEGIN marker's own line (including its leading
# whitespace) through the END marker's line (including ITS leading
# whitespace) - both consumed here rather than left to survive the
# replacement, because a lazy DOTALL ".*?" swallows the END marker's
# leading whitespace on its way to the literal text regardless, which
# previously left that line dedented after a replace. Owning the
# indentation of both marker lines outright in format_array_block (via
# MARKER_INDENT) keeps this correct without depending on that quirk.
ARRAY_BLOCK_PATTERN = re.compile(
    r"[ \t]*" + re.escape(BEGIN_MARKER) + r".*?" + re.escape(END_MARKER), re.DOTALL
)

HEX_KEY_PATTERN = re.compile(r"^[0-9a-fA-F]{64}$")


def key_from_argument(value: str) -> bytes:
    """Same rule as vehicleDroneFromPassphrase() in ulog_decrypt.cpp:
    64 hex characters (after trimming) are the raw key; anything else is a
    passphrase, hashed with SHA-256 exactly as given (not trimmed) - the
    firmware's CMake hashes the untrimmed PX4_LOG_AES_KEY value too."""
    trimmed = value.strip()
    if HEX_KEY_PATTERN.match(trimmed):
        return bytes.fromhex(trimmed)
    return hashlib.sha256(value.encode("utf-8")).digest()


def load_seed(source: str) -> str:
    match = SEED_PATTERN.search(source)
    if not match:
        raise SystemExit(
            f"Could not find kVehicleDroneSeed in {TARGET_FILE} - "
            "has the file been restructured? Update SEED_PATTERN in this "
            "script to match."
        )
    # Undo the small set of C string escapes the seed literal could use.
    return match.group(1).encode().decode("unicode_escape")


def masked_bytes(key: bytes, seed: str) -> bytes:
    if len(key) != KEY_SIZE:
        raise SystemExit(f"Key is {len(key)} bytes, expected {KEY_SIZE}.")
    mask = hashlib.sha256(seed.encode("utf-8")).digest()
    return bytes(k ^ m for k, m in zip(key, mask))


def format_array_block(masked: bytes) -> str:
    lines = [
        MARKER_INDENT + BEGIN_MARKER,
        MARKER_INDENT + "static const unsigned char masked[kAes256KeySize] = {",
    ]
    for row_start in range(0, len(masked), 16):
        row = masked[row_start : row_start + 16]
        lines.append(BYTE_ROW_INDENT + " ".join(f"0x{b:02x}," for b in row))
    lines.append(MARKER_INDENT + "};")
    lines.append(MARKER_INDENT + END_MARKER)
    return "\n".join(lines)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument(
        "key",
        help="64 hex characters (the raw key) or any other text (hashed as a passphrase), "
        "exactly what PX4_LOG_AES_KEY would be set to.",
    )
    parser.add_argument(
        "--check",
        action="store_true",
        help="Verify the file already matches this key; do not write. Exits non-zero on mismatch.",
    )
    parser.add_argument(
        "--print", dest="print_only", action="store_true", help="Print the generated array and exit; do not write."
    )
    parser.add_argument(
        "--file",
        type=Path,
        default=TARGET_FILE,
        help=f"Path to ulog_decrypt.cpp (default: {TARGET_FILE.relative_to(REPO_ROOT)})",
    )
    args = parser.parse_args()

    source = args.file.read_text()
    seed = load_seed(source)
    key = key_from_argument(args.key)
    new_block = format_array_block(masked_bytes(key, seed))

    print(f"seed:   {seed!r}", file=sys.stderr)
    print(f"key:    {key.hex()}", file=sys.stderr)

    if args.print_only:
        print(new_block)
        return 0

    if not ARRAY_BLOCK_PATTERN.search(source):
        raise SystemExit(
            f"Could not find the BEGIN/END GENERATED VEHICLE_DRONE KEY markers in {args.file} - "
            "has builtInVehicleDrone() been restructured?"
        )

    updated = ARRAY_BLOCK_PATTERN.sub(lambda _: new_block, source, count=1)

    if args.check:
        if updated == source:
            print(f"OK: {args.file} already matches the given key.", file=sys.stderr)
            return 0
        print(f"MISMATCH: {args.file} does not match the given key. Run without --check to fix it.", file=sys.stderr)
        return 1

    if updated == source:
        print(f"{args.file} already matches this key - nothing to change.", file=sys.stderr)
        return 0

    args.file.write_text(updated)
    print(f"Updated {args.file}.", file=sys.stderr)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
