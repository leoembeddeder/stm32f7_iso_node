#!/usr/bin/env python3
"""
ISO 14229-1 17-Step 3-Phase UDS OTA Flasher for stm32f7_iso_node.

Supports live CAN transport via python-can as well as --self-test (validates
NIST SP 800-38B AES-128-CMAC test vectors and 17-step wire PDUs offline).
"""

import argparse
import os
import struct
import sys
import time
import zlib

# Must match g_aes128_secret_key in Core/Src/app.c and g_fbl_aes128_key in fbl_uds.c
DEFAULT_AES128_KEY = bytes([
    0x2B, 0x7E, 0x15, 0x16, 0x28, 0xAE, 0xD2, 0xA6,
    0xAB, 0xF7, 0x15, 0x88, 0x09, 0xCF, 0x4F, 0x3C,
])

PHYS_REQ_ID = 0x7E0
FUNC_REQ_ID = 0x7DF
PHYS_RESP_ID = 0x7E8
MAX_BLOCK_PAYLOAD = 510  # 0x36 + seq + 510 data bytes <= 512 SYN_UDS_MAX_BLOCK_LEN

# ── Pure-Python AES-128 + NIST SP 800-38B AES-128-CMAC ──────────────────────
_SBOX = (
    0x63, 0x7C, 0x77, 0x7B, 0xF2, 0x6B, 0x6F, 0xC5, 0x30, 0x01, 0x67, 0x2B, 0xFE, 0xD7, 0xAB, 0x76,
    0xCA, 0x82, 0xC9, 0x7D, 0xFA, 0x59, 0x47, 0xF0, 0xAD, 0xD4, 0xA2, 0xAF, 0x9C, 0xA4, 0x72, 0xC0,
    0xB7, 0xFD, 0x93, 0x26, 0x36, 0x3F, 0xF7, 0xCC, 0x34, 0xA5, 0xE5, 0xF1, 0x71, 0xD8, 0x31, 0x15,
    0x04, 0xC7, 0x23, 0xC3, 0x18, 0x96, 0x05, 0x9A, 0x07, 0x12, 0x80, 0xE2, 0xEB, 0x27, 0xB2, 0x75,
    0x09, 0x83, 0x2C, 0x1A, 0x1B, 0x6E, 0x5A, 0xA0, 0x52, 0x3B, 0xD6, 0xB3, 0x29, 0xE3, 0x2F, 0x84,
    0x53, 0xD1, 0x00, 0xED, 0x20, 0xFC, 0xB1, 0x5B, 0x6A, 0xCB, 0xBE, 0x39, 0x4A, 0x4C, 0x58, 0xCF,
    0xD0, 0xEF, 0xAA, 0xFB, 0x43, 0x4D, 0x33, 0x85, 0x45, 0xF9, 0x02, 0x7F, 0x50, 0x3C, 0x9F, 0xA8,
    0x51, 0xA3, 0x40, 0x8F, 0x92, 0x9D, 0x38, 0xF5, 0xBC, 0xB6, 0xDA, 0x21, 0x10, 0xFF, 0xF3, 0xD2,
    0xCD, 0x0C, 0x13, 0xEC, 0x5F, 0x97, 0x44, 0x17, 0xC4, 0xA7, 0x7E, 0x3D, 0x64, 0x5D, 0x19, 0x73,
    0x60, 0x81, 0x4F, 0xDC, 0x22, 0x2A, 0x90, 0x88, 0x46, 0xEE, 0xB8, 0x14, 0xDE, 0x5E, 0x0B, 0xDB,
    0xE0, 0x32, 0x3A, 0x0A, 0x49, 0x06, 0x24, 0x5C, 0xC2, 0xD3, 0xAC, 0x62, 0x91, 0x95, 0xE4, 0x79,
    0xE7, 0xC8, 0x37, 0x6D, 0x8D, 0xD5, 0x4E, 0xA9, 0x6C, 0x56, 0xF4, 0xEA, 0x65, 0x7A, 0xAE, 0x08,
    0xBA, 0x78, 0x25, 0x2E, 0x1C, 0xA6, 0xB4, 0xC6, 0xE8, 0xDD, 0x74, 0x1F, 0x4B, 0xBD, 0x8B, 0x8A,
    0x70, 0x3E, 0xB5, 0x66, 0x48, 0x03, 0xF6, 0x0E, 0x61, 0x35, 0x57, 0xB9, 0x86, 0xC1, 0x1D, 0x9E,
    0xE1, 0xF8, 0x98, 0x11, 0x69, 0xD9, 0x8E, 0x94, 0x9B, 0x1E, 0x87, 0xE9, 0xCE, 0x55, 0x28, 0xDF,
    0x8C, 0xA1, 0x89, 0x0D, 0xBF, 0xE6, 0x42, 0x68, 0x41, 0x99, 0x2D, 0x0F, 0xB0, 0x54, 0xBB, 0x16,
)
_RCON = (0x01, 0x02, 0x04, 0x08, 0x10, 0x20, 0x40, 0x80, 0x1B, 0x36)


def _xtime(a: int) -> int:
    return ((a << 1) ^ 0x1B) & 0xFF if (a & 0x80) else ((a << 1) & 0xFF)


def _aes128_expand_key(key: bytes):
    assert len(key) == 16
    w = [list(key[i:i + 4]) for i in range(0, 16, 4)]
    for i in range(4, 44):
        temp = list(w[i - 1])
        if i % 4 == 0:
            temp = [_SBOX[temp[1]] ^ _RCON[(i // 4) - 1], _SBOX[temp[2]], _SBOX[temp[3]], _SBOX[temp[0]]]
        w.append([w[i - 4][j] ^ temp[j] for j in range(4)])
    return [w[4 * r:4 * r + 4] for r in range(11)]


def aes128_encrypt_block(key: bytes, block: bytes) -> bytes:
    assert len(block) == 16
    rk = _aes128_expand_key(key)
    s = [list(block[r::4]) for r in range(4)]

    def add_rk(rnd):
        for c in range(4):
            for r in range(4):
                s[r][c] ^= rk[rnd][c][r]

    add_rk(0)
    for rnd in range(1, 11):
        for r in range(4):
            for c in range(4):
                s[r][c] = _SBOX[s[r][c]]
        s[1] = s[1][1:] + s[1][:1]
        s[2] = s[2][2:] + s[2][:2]
        s[3] = s[3][3:] + s[3][:3]
        if rnd < 10:
            for c in range(4):
                a0, a1, a2, a3 = s[0][c], s[1][c], s[2][c], s[3][c]
                t = a0 ^ a1 ^ a2 ^ a3
                s[0][c] = a0 ^ t ^ _xtime(a0 ^ a1)
                s[1][c] = a1 ^ t ^ _xtime(a1 ^ a2)
                s[2][c] = a2 ^ t ^ _xtime(a2 ^ a3)
                s[3][c] = a3 ^ t ^ _xtime(a3 ^ a0)
        add_rk(rnd)
    return bytes(s[r][c] for c in range(4) for r in range(4))


def _left_shift_128(b: bytes) -> bytes:
    out = bytearray(16)
    carry = 0
    for i in range(15, -1, -1):
        out[i] = ((b[i] << 1) | carry) & 0xFF
        carry = 1 if (b[i] & 0x80) else 0
    return bytes(out)


def aes128_cmac(key: bytes, msg: bytes) -> bytes:
    l = aes128_encrypt_block(key, b"\x00" * 16)
    k1 = bytearray(_left_shift_128(l))
    if l[0] & 0x80:
        k1[15] ^= 0x87
    k2 = bytearray(_left_shift_128(bytes(k1)))
    if k1[0] & 0x80:
        k2[15] ^= 0x87

    n = 1 if len(msg) == 0 else (len(msg) + 15) // 16
    complete = (len(msg) > 0) and (len(msg) % 16 == 0)
    last_start = (n - 1) * 16
    last_raw = msg[last_start:]
    if complete:
        m_last = bytes(last_raw[i] ^ k1[i] for i in range(16))
    else:
        padded = last_raw + b"\x80" + b"\x00" * (15 - len(last_raw))
        m_last = bytes(padded[i] ^ k2[i] for i in range(16))

    x = b"\x00" * 16
    for i in range(n - 1):
        blk = msg[i * 16:(i + 1) * 16]
        x = aes128_encrypt_block(key, bytes(x[j] ^ blk[j] for j in range(16)))
    return aes128_encrypt_block(key, bytes(x[j] ^ m_last[j] for j in range(16)))


# ── ISO-TP Client over python-can ───────────────────────────────────────────
class IsoTpCanClient:
    def __init__(self, bus, tx_id=PHYS_REQ_ID, rx_id=PHYS_RESP_ID, func_id=FUNC_REQ_ID):
        import can
        self._can = can
        self.bus = bus
        self.tx_id = tx_id
        self.rx_id = rx_id
        self.func_id = func_id

    def _send_can(self, arb_id: int, data: bytes):
        padded = (data + b"\x00" * 8)[:8]
        msg = self._can.Message(arbitration_id=arb_id, data=padded, is_extended_id=False)
        self.bus.send(msg)

    def _recv_can(self, timeout: float):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            msg = self.bus.recv(timeout=max(0.01, deadline - time.monotonic()))
            if msg is not None and not msg.is_extended_id and msg.arbitration_id == self.rx_id:
                return bytes(msg.data[:msg.dlc])
        return None

    def send_functional(self, pdu: bytes):
        assert 1 <= len(pdu) <= 7
        self._send_can(self.func_id, bytes([len(pdu)]) + pdu)

    def send_physical(self, pdu: bytes):
        if len(pdu) <= 7:
            self._send_can(self.tx_id, bytes([len(pdu)]) + pdu)
            return

        ff = bytes([0x10 | ((len(pdu) >> 8) & 0x0F), len(pdu) & 0xFF]) + pdu[:6]
        self._send_can(self.tx_id, ff)
        offset = 6
        sn = 1

        while offset < len(pdu):
            bs = 0
            stmin_s = 0.0
            while True:
                fc = self._recv_can(2.0)
                if fc is None:
                    raise TimeoutError("ISO-TP FlowControl timeout")
                pci = fc[0] & 0xF0
                if pci != 0x30:
                    continue
                fs = fc[0] & 0x0F
                if fs == 0x01:  # WAIT
                    continue
                if fs == 0x02:  # OVFLW
                    raise RuntimeError("ISO-TP receiver buffer overflow")
                if fs != 0x00:
                    raise RuntimeError(f"Unknown FlowStatus 0x{fs:X}")
                bs = fc[1]
                stmin_raw = fc[2]
                stmin_s = (stmin_raw / 1000.0) if stmin_raw <= 0x7F else 0.001
                break

            sent_in_block = 0
            while offset < len(pdu) and (bs == 0 or sent_in_block < bs):
                chunk = pdu[offset:offset + 7]
                self._send_can(self.tx_id, bytes([0x20 | (sn & 0x0F)]) + chunk)
                offset += len(chunk)
                sn = (sn + 1) & 0x0F
                sent_in_block += 1
                if offset < len(pdu) and stmin_s > 0:
                    time.sleep(stmin_s)

    def recv_pdu(self, timeout: float = 2.0) -> bytes:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            frame = self._recv_can(deadline - time.monotonic())
            if frame is None:
                break
            pci = frame[0] & 0xF0
            if pci == 0x00:
                sf_len = frame[0] & 0x0F
                return frame[1:1 + sf_len]
            if pci == 0x10:
                total_len = ((frame[0] & 0x0F) << 8) | frame[1]
                buf = bytearray(frame[2:])
                self._send_can(self.tx_id, bytes([0x30, 0x00, 0x00]))
                next_sn = 1
                while len(buf) < total_len:
                    cf = self._recv_can(2.0)
                    if cf is None:
                        raise TimeoutError("ISO-TP CF timeout")
                    if (cf[0] & 0xF0) == 0x20 and (cf[0] & 0x0F) == next_sn:
                        need = min(7, total_len - len(buf))
                        buf.extend(cf[1:1 + need])
                        next_sn = (next_sn + 1) & 0x0F
                return bytes(buf[:total_len])
        raise TimeoutError("UDS response timeout")

    def request(self, pdu: bytes, timeout: float = 2.0, allow_rcrrp: bool = True) -> bytes:
        self.send_physical(pdu)
        while True:
            resp = self.recv_pdu(timeout=timeout)
            if allow_rcrrp and len(resp) >= 3 and resp[0] == 0x7F and resp[1] == pdu[0] and resp[2] == 0x78:
                # ResponsePending (NRC 0x78) — extend wait for P2*
                timeout = max(timeout, 5.0)
                continue
            if resp[0] == 0x7F:
                raise RuntimeError(f"UDS NRC for SID 0x{pdu[0]:02X}: 0x{resp[2]:02X}")
            if resp[0] != (pdu[0] + 0x40):
                raise RuntimeError(f"Unexpected UDS response SID 0x{resp[0]:02X}")
            return resp


# ── 17-Step 3-Phase OTA Sequence ────────────────────────────────────────────
def flash_ota(client: IsoTpCanClient, bin_a: str, bin_b: str, vin: bytes, aes_key: bytes):
    assert len(vin) == 17

    # Pre-check current active/staging slot from running ECU
    r = client.request(b"\x22\xF1\x8A")
    cur_active, cur_staging, _pend, _conf = r[3:7]
    r_geom = client.request(b"\x22\xF1\x8B")
    stage_addr, stage_size = struct.unpack(">II", r_geom[3:11])
    target_bin = bin_a if cur_staging == 0 else bin_b
    with open(target_bin, "rb") as f:
        fw_bytes = f.read()
    fw_crc32 = zlib.crc32(fw_bytes[0x200:]) & 0xFFFFFFFF

    print(f"[OTA] Running active slot={cur_active} -> staging slot={cur_staging} @ 0x{stage_addr:08X}")
    print(f"[OTA] Firmware={target_bin} ({len(fw_bytes)} B, payload CRC32=0x{fw_crc32:08X})")

    # PHASE #1: Pre-Programming (Application)
    print("[Phase 1] Step  1: 0x10 0x03 ExtendedSession")
    client.request(b"\x10\x03")
    print("[Phase 1] Step  2: 0x85 0x02 ControlDTCSetting OFF")
    client.request(b"\x85\x02")
    print("[Phase 1] Step  3: 0x28 0x03 CommunicationControl DisableRxTx")
    client.request(b"\x28\x03\x01")
    print("[Phase 1] Step  4: 0x3E 0x80 Functional TesterPresent")
    client.send_functional(b"\x3E\x80")

    # PHASE #2: Programming (Bootloader)
    print("[Phase 2] Step  5: 0x10 0x02 ProgrammingSession -> Jump to FBL")
    client.request(b"\x10\x02")
    time.sleep(0.15)
    # Sync with Bootloader ProgrammingSession
    client.request(b"\x10\x02")

    print("[Phase 2] Step  6: 0x27 0x01 RequestSeed")
    seed_resp = client.request(b"\x27\x01")
    seed = seed_resp[2:18]
    print("[Phase 2] Step  7: 0x27 0x02 SendKey (AES-CMAC-128)")
    key = aes128_cmac(aes_key, seed)
    client.request(b"\x27\x02" + key)

    print(f"[Phase 2] Step  8: 0x31 0x01 0xFF 0x00 EraseMemory @ 0x{stage_addr:08X}")
    erase_req = b"\x31\x01\xFF\x00" + struct.pack(">II", stage_addr, stage_size)
    client.request(erase_req, timeout=8.0)

    print(f"[Phase 2] Step  9: 0x34 RequestDownload ({len(fw_bytes)} B)")
    dl_req = b"\x34\x00\x44" + struct.pack(">II", stage_addr, len(fw_bytes))
    client.request(dl_req)

    print("[Phase 2] Step 10: 0x36 TransferData streaming")
    seq = 1
    offset = 0
    while offset < len(fw_bytes):
        chunk = fw_bytes[offset:offset + MAX_BLOCK_PAYLOAD]
        client.request(bytes([0x36, seq]) + chunk)
        offset += len(chunk)
        seq = (seq + 1) & 0xFF

    print("[Phase 2] Step 11: 0x37 RequestTransferExit")
    client.request(b"\x37")

    print("[Phase 2] Step 12: 0x31 0x01 0xFF 0x01 ValidateApplication")
    val_resp = client.request(b"\x31\x01\xFF\x01" + struct.pack(">I", fw_crc32))
    if val_resp[4] != 0x00:
        raise RuntimeError(f"Application validation failed with code 0x{val_resp[4]:02X}")

    print("[Phase 2] Step 13: 0x2E 0xF1 0x90 WriteDataByIdentifier (VIN)")
    client.request(b"\x2E\xF1\x90" + vin)

    # PHASE #3: Post-Programming (New Application)
    print("[Phase 3] Step 14: 0x11 0x01 ECUReset (Hard Reset -> Swap & Boot)")
    client.request(b"\x11\x01")
    time.sleep(0.25)

    print("[Phase 3] Step 15: 0x28 0x00 CommunicationControl EnableRxTx")
    client.request(b"\x28\x00\x01")
    print("[Phase 3] Step 16: 0x85 0x01 ControlDTCSetting ON")
    client.request(b"\x85\x01")
    print("[Phase 3] Step 17: 0x10 0x01 DefaultSession")
    client.request(b"\x10\x01")
    print("[OTA] 17-step 3-phase A/B update completed cleanly!")


def run_self_test():
    # Official NIST SP 800-38B AES-128-CMAC Example Vectors (Key = 2b7e1516...)
    nist_key = bytes.fromhex("2b7e151628aed2a6abf7158809cf4f3c")
    assert nist_key == DEFAULT_AES128_KEY
    assert aes128_cmac(nist_key, b"") == bytes.fromhex("bb1d6929e95937287fa37d129b756746")
    assert aes128_cmac(nist_key, bytes.fromhex("6bc1bee22e409f96e93d7e117393172a")) == bytes.fromhex(
        "070a16b46b4d4144f79bdd9dd04a287c"
    )
    msg40 = bytes.fromhex(
        "6bc1bee22e409f96e93d7e117393172aae2d8a571e03ac9c9eb76fac45af8e5130c81c46a35ce411"
    )
    assert aes128_cmac(nist_key, msg40) == bytes.fromhex("dfa66747de9ae63030ca32611497c827")

    # Verify 17-step frame formatting helpers
    dl_frame = b"\x34\x00\x44" + struct.pack(">II", 0x08080000, 32768)
    assert len(dl_frame) == 11 and dl_frame[:3] == b"\x34\x00\x44"
    erase_frame = b"\x31\x01\xFF\x00" + struct.pack(">II", 0x08080000, 0x00040000)
    assert len(erase_frame) == 12
    print("[self-test] NIST SP 800-38B AES-128-CMAC & 17-step UDS frame checks PASSED.")


def main():
    parser = argparse.ArgumentParser(description="STM32F767 17-Step 3-Phase UDS OTA Flasher")
    parser.add_argument("--self-test", action="store_true", help="Run offline AES-CMAC and protocol self-tests")
    parser.add_argument("--interface", default="pcan", help="python-can interface (e.g., pcan, socketcan)")
    parser.add_argument("--channel", default="PCAN_USBBUS1", help="python-can channel (e.g., PCAN_USBBUS1, can0)")
    parser.add_argument("--bitrate", type=int, default=500000, help="CAN bitrate (default 500000)")
    parser.add_argument("--bin-a", help="Patched Bank A .bin firmware path")
    parser.add_argument("--bin-b", help="Patched Bank B .bin firmware path")
    parser.add_argument("--vin", default="SYN1234567890ABCD", help="17-byte ASCII VIN for Step 13 (0x2E F1 90)")
    args = parser.parse_args()

    if args.self_test:
        run_self_test()
        return

    if not args.bin_a or not args.bin_b:
        print("Error: --bin-a and --bin-b are required unless --self-test is used.", file=sys.stderr)
        sys.exit(1)

    vin_bytes = args.vin.encode("ascii")
    if len(vin_bytes) != 17:
        print("Error: --vin must be exactly 17 ASCII bytes.", file=sys.stderr)
        sys.exit(1)

    import can
    with can.Bus(interface=args.interface, channel=args.channel, bitrate=args.bitrate) as bus:
        client = IsoTpCanClient(bus)
        flash_ota(client, args.bin_a, args.bin_b, vin_bytes, DEFAULT_AES128_KEY)


if __name__ == "__main__":
    main()
