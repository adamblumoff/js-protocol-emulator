#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""
Headless Python driver for ALIENTEK DL16 (1a86:ffcc) 250 MHz USB Logic Analyzer.
Protocol derived directly from official GPL-3.0 alientek-openedv/atk-logic source.
"""

from __future__ import annotations

import argparse
from datetime import date
import struct
import time
import numpy as np
import usb.core
import usb.util

VENDOR_ID = 0x1A86
PRODUCT_ID = 0xFFCC
TO_MCU_EP = 0x02
TO_PC_EP = 0x81

# Exact frequency table from SetContent.qml (selectHzIndex -> Hz); wire byte is index + 1
HZ_TABLE = [
    1_000_000,
    2_000_000,
    4_000_000,
    5_000_000,
    10_000_000,
    20_000_000,
    25_000_000,
    40_000_000,
    50_000_000,
    100_000_000,
    200_000_000,
    250_000_000,
    500_000_000,
    1_000_000_000,
]

# Build exact CRC32 table from pv/static/util.cpp (standard reflected 0xEDB88320, init=0, final_xor=0xFFFFFFFF)
_CRC32_TABLE = []
for _i in range(256):
    _c = _i
    for _ in range(8):
        _c = (0xEDB88320 ^ (_c >> 1)) if (_c & 1) else (_c >> 1)
    _CRC32_TABLE.append(_c)


def g_crc32(buf: bytes) -> int:
    if len(buf) < 1:
        return 0xFFFFFFFF
    crc = 0
    for b in buf:
        crc = _CRC32_TABLE[(crc ^ b) & 0xFF] ^ (crc >> 8)
    return (crc ^ 0xFFFFFFFF) & 0xFFFFFFFF


def convert_to_pc(raw: bytes) -> bytes:
    """Inverse of FPGA 4x512-byte stripe interleave (2048-byte blocks of uint16)."""
    n = (len(raw) // 2048) * 2048
    if n == 0:
        return b""
    arr = np.frombuffer(raw[:n], dtype=np.uint16).reshape(-1, 4, 256)
    # dst[k..k+3] = src0[j], src1[j], src2[j], src3[j] -> transpose (blocks, 256, 4)
    return np.ascontiguousarray(arr.transpose(0, 2, 1)).tobytes()


def convert_to_device(data: bytes) -> bytes:
    """Forward 4x512-byte stripe interleave padded to 2048-byte blocks."""
    pad_len = ((len(data) + 2047) // 2048) * 2048
    padded = data + b"\x00" * (pad_len - len(data))
    arr = np.frombuffer(padded, dtype=np.uint16).reshape(-1, 256, 4)
    return np.ascontiguousarray(arr.transpose(0, 2, 1)).tobytes()


def parse_frames(buf: bytes) -> tuple[list[tuple[int, bytes]], bytes]:
    """Parse 0x0a <order 1..6> <len_le16> <payload[len]> 0x00 0x0b frames from Analysis::getNextData."""
    frames: list[tuple[int, bytes]] = []
    n = len(buf)
    idx = 0
    last_idx = 0
    while idx < n:
        if buf[idx] == 0x0A and idx + 6 <= n:
            order = buf[idx + 1]
            if 1 <= order <= 6:
                length = buf[idx + 2] | (buf[idx + 3] << 8)
                end_pos = idx + 4 + length
                if length > 0 and end_pos + 1 < n:
                    if buf[end_pos] == 0x00 and buf[end_pos + 1] == 0x0B:
                        payload = buf[idx + 4 : end_pos]
                        frames.append((order, payload))
                        idx = end_pos + 2
                        last_idx = idx
                        continue
        idx += 1
    remainder = buf[last_idx:] if last_idx < n else b""
    # Bound remainder to 64 KB so misaligned noise can never grow unbounded
    if len(remainder) > 65536:
        remainder = remainder[-65536:]
    return frames, remainder


class DL16:
    def __init__(self, channel_count: int = 16):
        self.channel_count = channel_count
        self.dev = None
        self.mcu_ver = 0
        self.fpga_ver = 0
        self.hw_ver = 0
        self.level = 0
        self.name = ""
        self.usb_speed = ""

    def open(self) -> None:
        dev = usb.core.find(idVendor=VENDOR_ID, idProduct=PRODUCT_ID)
        if dev is None:
            raise RuntimeError("ALIENTEK DL16 (1a86:ffcc) not found on USB")
        self.dev = dev
        try:
            if dev.is_kernel_driver_active(0):
                dev.detach_kernel_driver(0)
        except (NotImplementedError, usb.core.USBError):
            pass
        usb.util.claim_interface(dev, 0)

    def close(self) -> None:
        if self.dev is not None:
            try:
                self.set_reset_state(0)
                time.sleep(0.02)
                self._drain_sync(max_reads=10, timeout_ms=30)
            except Exception:
                pass
            try:
                usb.util.release_interface(self.dev, 0)
            except Exception:
                pass
            try:
                usb.util.dispose_resources(self.dev)
            except Exception:
                pass
            self.dev = None

    def _send_to_mcu(self, payload: bytes) -> None:
        buf = bytearray(512)
        buf[: len(payload)] = payload
        self.dev.write(TO_MCU_EP, bytes(buf), timeout=200)

    def _send_to_device(self, data: bytes) -> None:
        encoded = convert_to_device(data)
        self.dev.write(TO_MCU_EP, encoded, timeout=200)

    def _write_cmd(self, code: int, body: bytes = b"") -> None:
        inner = bytes([code, len(body) + 1]) + body
        crc = g_crc32(inner)
        pkt = b"\x00" * 8 + b"\x0a" + inner + b"\x0b" + struct.pack("<I", crc)
        self._send_to_device(pkt)

    def _read_sync(self, length: int = 512, timeout_ms: int = 50) -> bytes:
        try:
            raw = bytes(self.dev.read(TO_PC_EP, length, timeout=timeout_ms))
        except usb.core.USBTimeoutError:
            return b""
        if len(raw) >= 2048:
            raw = convert_to_pc(raw)
        return raw

    def _drain_sync(self, max_reads: int = 200, timeout_ms: int = 25) -> None:
        for _ in range(max_reads):
            d = self._read_sync(512, timeout_ms=timeout_ms)
            if not d:
                break

    def set_reset_state(self, state: int) -> None:
        self._send_to_mcu(bytes([0x0A, 0x87, state & 0xFF]))

    def get_mcu_version(self) -> None:
        self._send_to_mcu(bytes([0x0A, 0x81]))

    def get_device_data(self) -> None:
        self._write_cmd(0x10)

    def stop(self) -> None:
        self._write_cmd(0x15)

    def close_all_pwm(self) -> None:
        self._write_cmd(0x17, bytes([0x20]))
        self._write_cmd(0x17, bytes([0x10]))

    def handshake(self) -> dict:
        self.open()
        time.sleep(0.05)
        # Ensure clean state if a previous run was interrupted
        self.set_reset_state(1)
        time.sleep(0.03)
        self.stop()
        time.sleep(0.03)
        self.set_reset_state(0)
        time.sleep(0.03)
        for _ in range(100):
            try:
                r = self.dev.read(TO_PC_EP, 16384, timeout=25)
                if not r:
                    break
            except usb.core.USBTimeoutError:
                break
        for attempt in range(5):
            self._drain_sync(max_reads=50, timeout_ms=25)
            self.get_mcu_version()
            resp = self._read_sync(512, timeout_ms=200)
            if len(resp) >= 9 and resp[0] == 0x0A and resp[1] == 0x81 and resp[2] == 0x01 and resp[3] == 0x61:
                self.mcu_ver = resp[4] * 10 + resp[5]
                self.hw_ver = resp[6]
                self.level = resp[8]
                self.set_reset_state(0)
                time.sleep(0.05)
                self.set_reset_state(1)
                time.sleep(0.10)
                self._drain_sync(max_reads=100, timeout_ms=25)

                self.get_device_data()
                raw = self._read_sync(2048, timeout_ms=300)
                frames, _ = parse_frames(raw)
                for order, p in frames:
                    if order == 2 and len(p) >= 9 and p[2] == 1:
                        self.usb_speed = "3.0" if p[3] == 3 else "2.0"
                        self.fpga_ver = p[5] * 100 + p[6]
                        self.name = p[9:].decode("latin-1", errors="ignore").strip("\x00")
                        self.close_all_pwm()
                        time.sleep(0.03)
                        self.set_reset_state(0)
                        self._drain_sync(max_reads=20, timeout_ms=20)
                        return {
                            "name": self.name + (" Plus" if self.level == 1 else ""),
                            "usb": self.usb_speed,
                            "mcu_ver": self.mcu_ver,
                            "fpga_ver": self.fpga_ver,
                            "hw_ver": self.hw_ver,
                            "level": self.level,
                        }
            time.sleep(0.2)
        raise RuntimeError("DL16 handshake failed after 5 attempts")

    def capture_buffer(
        self,
        sample_rate_hz: int = 250_000_000,
        duration_ms: float = 10.0,
        channels: list[int] = (0, 1, 2),
        threshold_v: float = 1.6,
        trigger: dict[int, str] | None = None,
        trigger_pos_pct: float = 10.0,
        rle: bool = False,
        wait_timeout_s: float = 10.0,
        on_armed=None,
    ) -> dict:
        """
        Arm and execute a Buffer-mode capture on DL16.
        trigger: optional dict {ch: 'R'|'F'|'C'|'1'|'0'}. If None or empty -> immediate capture.
        on_armed: optional callback called right after SimpleTrigger is sent (perfect for triggering DUT!).
        """
        if not channels or any(ch not in range(self.channel_count) for ch in channels):
            raise ValueError("Select at least one valid DL16 channel")
        if any(k not in channels or v not in ("R", "F", "C", "1", "0")
               for k, v in (trigger or {}).items()):
            raise ValueError("Invalid trigger condition or channel")
        if sample_rate_hz not in HZ_TABLE:
            raise ValueError(f"Unsupported sample_rate_hz={sample_rate_hz}; valid: {HZ_TABLE}")
        hz_idx = HZ_TABLE.index(sample_rate_hz)
        sampling_depth = int((sample_rate_hz // 1000) * duration_ms)
        if sampling_depth < 1 or not 0 <= trigger_pos_pct <= 100:
            raise ValueError("Invalid sampling depth or trigger position")
        trigger_depth = int((sampling_depth // 100) * trigger_pos_pct)
        is_instantly = not trigger

        # Build ParameterSetting (0x11) payload per SessionController::start
        flags = 0x80  # isBuffer = True
        if rle:
            flags |= 0x40
        thr_byte = int(round(abs(threshold_v) * 10)) & 0x7F
        if threshold_v < 0:
            thr_byte |= 0x80
        set_bytes = (
            bytes([flags, thr_byte, hz_idx + 1])
            + sampling_depth.to_bytes(5, "little")
            + trigger_depth.to_bytes(5, "little")
        )

        # Build SimpleTrigger (0x12) payload for 16 channels (8 bytes + 1 byte isInstantly)
        trig_map = trigger or {}
        ch_set = set(channels)
        trig_bytes = bytearray()
        for i in range(0, 16, 2):
            b = 0
            for ii in range(2):
                ch = i + ii
                if ch in ch_set:
                    shift = 4 if ii == 0 else 0
                    b |= 0x8 << shift  # enable bit
                    t = trig_map.get(ch, "X")
                    if t == "R":
                        b |= 0x1 << shift
                    elif t == "F":
                        b |= 0x2 << shift
                    elif t == "C":
                        b |= 0x3 << shift
                    elif t == "1":
                        b |= 0x4 << shift
                    elif t == "0":
                        pass  # 0
                    else:
                        b |= 0x7 << shift  # default don't-care (0x1|0x2|0x4)
            trig_bytes.append(b)
        # ATK-Logic 1.1.2.2 / FPGA v222 requires 10 bytes for DL16: 8 ch bytes + isInstantly + 0x00
        trig_bytes.append(1 if is_instantly else 0)
        trig_bytes.append(0)

        # Wake FPGA & drain FIFO
        self.set_reset_state(1)
        time.sleep(0.10)
        self._drain_sync(max_reads=50, timeout_ms=25)

        # Send ParameterSetting -> 30ms -> SimpleTrigger
        self._write_cmd(0x11, set_bytes)
        time.sleep(0.035)
        self._write_cmd(0x12, bytes(trig_bytes))

        # Start the peer only after the trigger command has been sent.
        if on_armed is not None:
            on_armed()

        # Receive loop
        ch_chunks: dict[int, list[bytes]] = {ch: [] for ch in ch_set}
        start_offsets_bits: dict[int, int] = {ch: 0 for ch in ch_set}
        vernier_trigger_pos = 0
        remainder = b""
        done = False
        acked_start = False
        got_data = False
        triggered = is_instantly
        t0 = time.monotonic()
        last_activity = t0
        read_chunk_size = 65536  # 64 KB (multiple of 2048)

        while not done:
            now = time.monotonic()
            if not triggered and (now - t0) > wait_timeout_s:
                self.stop()
                time.sleep(0.05)
                self._drain_sync(max_reads=20, timeout_ms=20)
                raise TimeoutError(f"Timed out waiting {wait_timeout_s}s for trigger {trig_map}")
            if triggered and (now - last_activity) > 5.0:
                self.stop()
                raise TimeoutError("DL16 stalled before the capture completed")

            try:
                raw = bytes(self.dev.read(TO_PC_EP, read_chunk_size, timeout=150))
            except usb.core.USBTimeoutError:
                continue

            if not raw:
                continue
            last_activity = time.monotonic()
            conv = convert_to_pc(raw)
            if not conv:
                continue
            buf = remainder + conv
            frames, remainder = parse_frames(buf)
            for order, p in frames:
                if order == 1:
                    triggered = True
                    got_data = True
                    ch_id = p[0]
                    if ch_id not in ch_chunks:
                        continue
                    payload = p[2:]
                    if rle:
                        out = bytearray()
                        for j in range(0, len(payload) - 1, 2):
                            out.extend(bytes([payload[j + 1]]) * payload[j])
                        payload = bytes(out)
                    # Apply byte-level start offset crop
                    off = start_offsets_bits[ch_id]
                    if off > 7:
                        rem_bytes = off // 8
                        if len(payload) > rem_bytes:
                            payload = payload[rem_bytes:]
                            start_offsets_bits[ch_id] = off & 7
                        else:
                            start_offsets_bits[ch_id] = off - len(payload) * 8
                            payload = b""
                    if payload:
                        ch_chunks[ch_id].append(payload)
                elif order == 3:
                    triggered = True
                    vernier_trigger_pos = int.from_bytes(p[2:7], "little")
                    pos = 7
                    for ch in range(self.channel_count):
                        if pos + 5 <= len(p):
                            ch_bytes = int.from_bytes(p[pos : pos + 5], "little")
                            pos += 5
                            if ch in start_offsets_bits:
                                if ch_bytes and ch_bytes * 8 > sampling_depth:
                                    off_bits = ch_bytes * 8 - trigger_depth - vernier_trigger_pos
                                    start_offsets_bits[ch] = max(0, off_bits)
                                else:
                                    start_offsets_bits[ch] = 0
                elif order == 4:
                    ack_cmd = p[2] if len(p) >= 3 else -1
                    if ack_cmd == 0x15:
                        done = True
                    elif ack_cmd == 0x12:
                        if len(p) >= 4 and p[3] != 3:
                            raise RuntimeError(f"DL16 rejected capture params (code={p[3]})")
                        acked_start = True
                elif order == 5:
                    if len(p) >= 7:
                        prog = int.from_bytes(p[2:7], "little")
                        if prog > trigger_depth:
                            triggered = True
                elif order == 6:
                    if acked_start and got_data:
                        done = True

        # Put FPGA back to sleep cleanly and drain any trailing order=6 frames
        self.set_reset_state(0)
        time.sleep(0.03)
        for _ in range(50):
            try:
                r = self.dev.read(TO_PC_EP, 16384, timeout=20)
                if not r:
                    break
            except usb.core.USBTimeoutError:
                break

        # Unpack channels into uint8 bit arrays (0/1), respecting fine bit offset & exact depth
        unpacked: dict[int, np.ndarray] = {}
        for ch in sorted(ch_set):
            raw_bytes = b"".join(ch_chunks[ch])
            bits = np.unpackbits(np.frombuffer(raw_bytes, dtype=np.uint8), bitorder="little")
            bit_off = start_offsets_bits[ch] & 7
            if bit_off:
                bits = bits[bit_off:]
            if len(bits) < sampling_depth:
                raise RuntimeError(f"Short capture on CH{ch}: {len(bits)} of {sampling_depth} samples")
            unpacked[ch] = bits[:sampling_depth]

        return {
            "sample_rate_hz": sample_rate_hz,
            "sampling_depth": sampling_depth,
            "trigger_depth": trigger_depth,
            "vernier_trigger_pos": vernier_trigger_pos,
            "channels": unpacked,
        }


def save_vcd(path: str, sample_rate_hz: int, channels: dict[int, np.ndarray], names: dict[int, str] | None = None) -> None:
    """Save unpacked channels (0/1 arrays) as a standard VCD file (compressed on edges only)."""
    # Use picoseconds timescale for exact representation of 250 MHz (4000 ps)
    ps_per_sample = int(round(1e12 / sample_rate_hz))
    ch_ids = sorted(channels.keys())
    syms = {ch: chr(33 + i) for i, ch in enumerate(ch_ids)}
    lengths = {len(values) for values in channels.values()}
    if len(lengths) != 1 or 0 in lengths:
        raise ValueError("VCD channels must be nonempty and of equal length")
    n_samples = lengths.pop()

    with open(path, "w", encoding="utf-8") as f:
        f.write(f"$date\n  {date.today()}\n$end\n")
        f.write("$version\n  ALIENTEK DL16 headless capture\n$end\n")
        f.write("$timescale 1ps $end\n")
        f.write("$scope module dl16 $end\n")
        for ch in ch_ids:
            nm = (names or {}).get(ch, f"CH{ch}")
            f.write(f"$var wire 1 {syms[ch]} {nm} $end\n")
        f.write("$upscope $end\n")
        f.write("$enddefinitions $end\n")
        # Pack into bitmask for fast change detection
        packed = np.zeros(n_samples, dtype=np.uint32)
        for bit_i, ch in enumerate(ch_ids):
            packed |= channels[ch][:n_samples].astype(np.uint32) << bit_i
        # Initial state at t=0
        f.write("#0\n")
        v0 = int(packed[0])
        for bit_i, ch in enumerate(ch_ids):
            f.write(f"{(v0 >> bit_i) & 1}{syms[ch]}\n")
        # Find edge indices
        edges = np.nonzero(packed[1:] != packed[:-1])[0] + 1
        prev = v0
        for idx in edges:
            cur = int(packed[idx])
            diff = cur ^ prev
            f.write(f"#{int(idx) * ps_per_sample}\n")
            for bit_i, ch in enumerate(ch_ids):
                if (diff >> bit_i) & 1:
                    f.write(f"{(cur >> bit_i) & 1}{syms[ch]}\n")
            prev = cur
        f.write(f"#{n_samples * ps_per_sample}\n")


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--probe", action="store_true", help="Just handshake and print device info")
    ap.add_argument("--rate", type=int, default=250_000_000)
    ap.add_argument("--ms", type=float, default=5.0)
    ap.add_argument("--channels", type=str, default="0,1,2")
    ap.add_argument("--threshold", type=float, default=1.6)
    ap.add_argument("--trigger", type=str, default="", help="e.g. 0:R or 1:F or empty for immediate")
    ap.add_argument("--out", type=str, default="")
    args = ap.parse_args()

    dl = DL16()
    try:
        info = dl.handshake()
        print("DL16 connected:", info, flush=True)
        if args.probe:
            return
        chs = [int(x) for x in args.channels.split(",") if x.strip()]
        trig = {}
        if args.trigger:
            for part in args.trigger.split(","):
                k, v = part.split(":")
                trig[int(k)] = v.upper()
        cap = dl.capture_buffer(
            sample_rate_hz=args.rate,
            duration_ms=args.ms,
            channels=chs,
            threshold_v=args.threshold,
            trigger=trig or None,
        )
        for ch, bits in cap["channels"].items():
            edges = int(np.count_nonzero(bits[1:] != bits[:-1])) if len(bits) > 1 else 0
            print(f"  CH{ch}: {len(bits)} samples, mean={bits.mean():.3f}, edges={edges}")
        if args.out:
            np.savez_compressed(args.out + ".npz", **{f"ch{c}": b for c, b in cap["channels"].items()}, rate=args.rate)
            save_vcd(args.out + ".vcd", args.rate, cap["channels"])
            print(f"Saved {args.out}.npz and {args.out}.vcd")
    finally:
        dl.close()


if __name__ == "__main__":
    main()
