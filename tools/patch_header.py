#!/usr/bin/env python3
"""
Post-build SYN_FBL_AppHeader patching & verification tool for stm32f7_iso_node.

Supports both positional version args (patch_header.py app.bin 1 2 0) and
explicit flags (--slot a|b, --version X.Y.Z, --verify).
"""

import argparse
import struct
import sys
import zlib

HEADER_MAGIC = 0x53594E31  # "SYN1"
HEADER_SIZE = 24           # sizeof(SYN_FBL_AppHeader)
VECTOR_OFFSET = 0x200      # Cortex-M7 VTOR alignment offset (512 bytes)

BANK_A_BASE = 0x08040000
BANK_B_BASE = 0x08080000
BANK_SIZE = 0x00040000     # 256 KB
SRAM_START = 0x20000000
SRAM_END = 0x20080000

STATE_VALID = 0x01
STATE_PENDING = 0x02

HDR_STRUCT = struct.Struct("<IHHHHIIB3s")


def detect_slot_from_reset(reset_handler: int):
    addr = reset_handler & ~1
    if BANK_A_BASE + VECTOR_OFFSET <= addr < BANK_A_BASE + BANK_SIZE:
        return "a", BANK_A_BASE
    if BANK_B_BASE + VECTOR_OFFSET <= addr < BANK_B_BASE + BANK_SIZE:
        return "b", BANK_B_BASE
    return None, None


def validate_vectors(data: bytearray, expected_slot=None):
    if len(data) < VECTOR_OFFSET + 64:
        raise ValueError(f"Binary too small ({len(data)} bytes < {VECTOR_OFFSET + 64} bytes)")
    if len(data) > BANK_SIZE:
        raise ValueError(f"Binary exceeds 256 KB slot limit ({len(data)} > {BANK_SIZE})")

    msp, reset_handler = struct.unpack_from("<II", data, VECTOR_OFFSET)
    if not (SRAM_START + 0x400 <= msp <= SRAM_END) or (msp & 0x7) != 0:
        raise ValueError(f"Invalid initial MSP 0x{msp:08X} at offset 0x{VECTOR_OFFSET:X}")
    if (reset_handler & 1) == 0:
        raise ValueError(f"Reset_Handler 0x{reset_handler:08X} lacks Thumb bit")

    det_slot, det_base = detect_slot_from_reset(reset_handler)
    if det_slot is None:
        raise ValueError(
            f"Reset_Handler 0x{reset_handler:08X} outside Bank A (0x{BANK_A_BASE:08X}) "
            f"and Bank B (0x{BANK_B_BASE:08X})"
        )
    if expected_slot is not None and det_slot != expected_slot.lower():
        raise ValueError(
            f"Slot mismatch: binary Reset_Handler 0x{reset_handler:08X} targets Bank {det_slot.upper()}, "
            f"expected Bank {expected_slot.upper()}"
        )
    return det_slot, det_base, msp, reset_handler


def patch_firmware_header(bin_path: str, major: int, minor: int, patch: int, expected_slot=None):
    with open(bin_path, "rb") as f:
        data = bytearray(f.read())

    det_slot, det_base, msp, reset_handler = validate_vectors(data, expected_slot)
    payload = data[VECTOR_OFFSET:]
    image_size = len(payload)
    crc32_val = zlib.crc32(payload) & 0xFFFFFFFF
    slot_tag = 1 if det_slot == "a" else 2

    header = HDR_STRUCT.pack(
        HEADER_MAGIC,
        major,
        minor,
        patch,
        slot_tag,
        image_size,
        crc32_val,
        STATE_VALID,
        b"\xFF\xFF\xFF",
    )
    data[0:HEADER_SIZE] = header
    data[HEADER_SIZE:VECTOR_OFFSET] = b"\xFF" * (VECTOR_OFFSET - HEADER_SIZE)

    with open(bin_path, "wb") as f:
        f.write(data)

    print(f"[patch_header] Patched {bin_path} (Bank {det_slot.upper()} @ 0x{det_base:08X}):")
    print(f"  Version     : V{major}.{minor}.{patch}")
    print(f"  MSP / Reset : 0x{msp:08X} / 0x{reset_handler:08X}")
    print(f"  Payload Size: {image_size} bytes (total {len(data)} bytes)")
    print(f"  CRC32       : 0x{crc32_val:08X}")


def verify_firmware_header(bin_path: str, expected_slot=None):
    with open(bin_path, "rb") as f:
        data = bytearray(f.read())

    det_slot, det_base, msp, reset_handler = validate_vectors(data, expected_slot)
    magic, maj, min_v, pat, reserved, image_size, crc32_val, state, _pad = HDR_STRUCT.unpack_from(data, 0)

    if magic != HEADER_MAGIC:
        raise ValueError(f"Bad header magic 0x{magic:08X} (expected 0x{HEADER_MAGIC:08X})")
    if state not in (STATE_VALID, STATE_PENDING):
        raise ValueError(f"Invalid image_state 0x{state:02X}")
    expected_payload_len = len(data) - VECTOR_OFFSET
    if image_size != expected_payload_len:
        raise ValueError(f"image_size {image_size} != binary payload length {expected_payload_len}")
    if any(b != 0xFF for b in data[HEADER_SIZE:VECTOR_OFFSET]):
        raise ValueError("Non-0xFF bytes found in 0x18..0x200 header padding")

    actual_crc = zlib.crc32(data[VECTOR_OFFSET:]) & 0xFFFFFFFF
    if actual_crc != crc32_val:
        raise ValueError(f"CRC32 mismatch: header=0x{crc32_val:08X}, actual=0x{actual_crc:08X}")

    print(f"[patch_header] VERIFIED {bin_path} (Bank {det_slot.upper()} @ 0x{det_base:08X}):")
    print(f"  Version     : V{maj}.{min_v}.{pat} (tag={reserved}, state=0x{state:02X})")
    print(f"  MSP / Reset : 0x{msp:08X} / 0x{reset_handler:08X}")
    print(f"  Payload Size: {image_size} bytes | CRC32=0x{crc32_val:08X}")


def main():
    parser = argparse.ArgumentParser(description="Patch or verify SYN_FBL_AppHeader for STM32F767 A/B slots.")
    parser.add_argument("bin_path", help="Path to application raw .bin file")
    parser.add_argument("pos_ver", nargs="*", type=int, help="Optional positional: <major> <minor> <patch>")
    parser.add_argument("--version", "-v", help="Firmware version string as X.Y.Z (default 1.1.0)")
    parser.add_argument("--slot", "-s", choices=["a", "b", "A", "B"], help="Assert binary targets slot A or B")
    parser.add_argument("--verify", action="store_true", help="Verify header, padding, vectors, and CRC32")
    args = parser.parse_args()

    try:
        if args.verify:
            verify_firmware_header(args.bin_path, args.slot)
            return

        if args.version:
            parts = [int(x) for x in args.version.split(".")]
            if len(parts) != 3:
                raise ValueError("--version must be X.Y.Z")
            maj, min_v, pat = parts
        elif len(args.pos_ver) == 3:
            maj, min_v, pat = args.pos_ver
        elif len(args.pos_ver) == 0:
            maj, min_v, pat = 1, 1, 0
        else:
            raise ValueError("Provide either <major> <minor> <patch> or --version X.Y.Z")

        patch_firmware_header(args.bin_path, maj, min_v, pat, args.slot)
    except Exception as exc:
        print(f"[patch_header] ERROR: {exc}", file=sys.stderr)
        sys.exit(1)


if __name__ == "__main__":
    main()
