#!/usr/bin/env python3
"""
Analyze CAN frames to find torque DID

Correlates 0x6A0/0x6A1 CAN frames with VCM torque log to identify
which bytes encode torque values.
"""

import csv
import sys
from collections import defaultdict

def parse_can_log(filename):
    """Parse CAN capture file, return list of (timestamp_ms, id, bytes)"""
    frames = []
    with open(filename, 'r') as f:
        for line in f:
            if not line.startswith('RAW,'):
                continue
            parts = line.strip().split(',')
            if len(parts) < 11:
                continue

            timestamp = int(parts[1])
            can_id = parts[2]
            byte_values = [int(b, 16) for b in parts[5:13]]

            frames.append((timestamp, can_id, byte_values))

    return frames

def parse_vcm_log(filename):
    """Parse VCM log, return list of (timestamp_s, rpm, torque)"""
    data = []
    in_data_section = False

    with open(filename, 'r') as f:
        for line in f:
            line = line.strip()
            if line == '[Channel Data]':
                in_data_section = True
                continue

            if in_data_section and ',' in line:
                parts = line.split(',')
                if len(parts) >= 3:
                    try:
                        timestamp = float(parts[0])
                        rpm = float(parts[1])
                        torque = float(parts[2])
                        data.append((timestamp, rpm, torque))
                    except ValueError:
                        continue

    return data

def bytes_to_int16(b1, b2, big_endian=True):
    """Convert two bytes to signed 16-bit integer"""
    if big_endian:
        val = (b1 << 8) | b2
    else:
        val = (b2 << 8) | b1

    # Convert to signed
    if val >= 32768:
        val -= 65536

    return val

def bytes_to_uint16(b1, b2, big_endian=True):
    """Convert two bytes to unsigned 16-bit integer"""
    if big_endian:
        return (b1 << 8) | b2
    else:
        return (b2 << 8) | b1

def bytes_to_float32(b1, b2, b3, b4, big_endian=True):
    """Convert four bytes to IEEE 754 float"""
    import struct

    if big_endian:
        bytes_data = bytes([b1, b2, b3, b4])
        return struct.unpack('>f', bytes_data)[0]
    else:
        bytes_data = bytes([b4, b3, b2, b1])
        return struct.unpack('>f', bytes_data)[0]

def analyze_correlation(can_frames, vcm_data):
    """Find which CAN bytes correlate with torque"""

    print(f"CAN frames: {len(can_frames)}")
    print(f"VCM samples: {len(vcm_data)}")
    print()

    # Find time offset between CAN (ms) and VCM (s)
    # CAN starts at ~40000ms, VCM starts at ~0.32s
    # Rough offset: can_time_ms = (vcm_time_s + offset) * 1000

    can_start_ms = can_frames[0][0] if can_frames else 0
    vcm_start_s = vcm_data[0][0] if vcm_data else 0

    print(f"CAN capture starts at {can_start_ms} ms ({can_start_ms/1000:.1f} s)")
    print(f"VCM capture starts at {vcm_start_s:.3f} s")
    print()

    # Try different byte interpretations
    interpretations = [
        ("Byte 3", lambda b: b[3]),
        ("Byte 4", lambda b: b[4]),
        ("Bytes 3-4 (BE int16)", lambda b: bytes_to_int16(b[3], b[4], True)),
        ("Bytes 3-4 (LE int16)", lambda b: bytes_to_int16(b[3], b[4], False)),
        ("Bytes 3-4 (BE uint16)", lambda b: bytes_to_uint16(b[3], b[4], True)),
        ("Bytes 3-4 (LE uint16)", lambda b: bytes_to_uint16(b[3], b[4], False)),
        ("Bytes 5-6 (BE int16)", lambda b: bytes_to_int16(b[5], b[6], True)),
        ("Bytes 5-6 (LE int16)", lambda b: bytes_to_int16(b[5], b[6], False)),
        ("Bytes 5-6 (BE uint16)", lambda b: bytes_to_uint16(b[5], b[6], True)),
        ("Bytes 5-6 (LE uint16)", lambda b: bytes_to_uint16(b[5], b[6], False)),
        ("Bytes 3-6 (BE float32)", lambda b: bytes_to_float32(b[3], b[4], b[5], b[6], True)),
        ("Bytes 3-6 (LE float32)", lambda b: bytes_to_float32(b[3], b[4], b[5], b[6], False)),
        ("Bytes 4-7 (BE float32)", lambda b: bytes_to_float32(b[4], b[5], b[6], b[7], True)),
        ("Bytes 4-7 (LE float32)", lambda b: bytes_to_float32(b[4], b[5], b[6], b[7], False)),
    ]

    print("Sample CAN frames and VCM data:")
    print("CAN timestamp (ms) | Bytes [3-8] | VCM time (s) | Torque (lb-ft)")
    print("-" * 80)

    # Show first 20 correlated samples
    time_offset = (can_start_ms / 1000.0) - vcm_start_s

    for i, (ts_ms, can_id, byte_vals) in enumerate(can_frames[:20]):
        ts_s = ts_ms / 1000.0
        vcm_ts = ts_s - time_offset

        # Find closest VCM sample
        closest_vcm = min(vcm_data, key=lambda x: abs(x[0] - vcm_ts))
        vcm_time, vcm_rpm, vcm_torque = closest_vcm

        bytes_str = ' '.join(f'{b:02X}' for b in byte_vals[3:])
        print(f"{ts_ms:6d} ({ts_s:5.1f}s) | {bytes_str} | {vcm_time:6.2f}s | {vcm_torque:7.2f}")

    print()
    print("Byte interpretation analysis:")
    print("-" * 80)

    # For each interpretation, show value range and see if it matches torque range
    for name, extract_func in interpretations:
        try:
            values = [extract_func(frame[2]) for frame in can_frames]
            min_val = min(values)
            max_val = max(values)

            print(f"{name:25s}: min={min_val:8.2f}, max={max_val:8.2f}")
        except Exception as e:
            print(f"{name:25s}: ERROR - {e}")

    print()
    print(f"VCM torque range: min={min(t for _, _, t in vcm_data):8.2f}, max={max(t for _, _, t in vcm_data):8.2f}")

    # Show detailed correlation for most promising candidate (bytes 3-6 LE float)
    print()
    print("Detailed correlation for Bytes 3-6 (LE float32):")
    print("-" * 80)
    print(f"{'CAN time (s)':>12} | {'CAN value':>10} | {'VCM time (s)':>12} | {'VCM torque':>10} | {'Diff':>8}")
    print("-" * 80)

    time_offset = (can_start_ms / 1000.0) - vcm_start_s

    # Sample every 100th frame to show range
    for i in range(0, len(can_frames), max(1, len(can_frames) // 50)):
        ts_ms, can_id, byte_vals = can_frames[i]
        ts_s = ts_ms / 1000.0
        vcm_ts = ts_s - time_offset

        try:
            can_value = bytes_to_float32(byte_vals[3], byte_vals[4], byte_vals[5], byte_vals[6], False)

            # Find closest VCM sample
            closest_vcm = min(vcm_data, key=lambda x: abs(x[0] - vcm_ts))
            vcm_time, vcm_rpm, vcm_torque = closest_vcm

            diff = can_value - vcm_torque

            print(f"{ts_s:12.2f} | {can_value:10.2f} | {vcm_time:12.2f} | {vcm_torque:10.2f} | {diff:8.2f}")
        except Exception as e:
            pass

if __name__ == '__main__':
    if len(sys.argv) != 3:
        print("Usage: python3 analyze_torque.py <can_capture.csv> <vcm_log.csv>")
        sys.exit(1)

    can_file = sys.argv[1]
    vcm_file = sys.argv[2]

    print("Loading CAN capture...")
    can_frames = parse_can_log(can_file)

    print("Loading VCM log...")
    vcm_data = parse_vcm_log(vcm_file)

    print()
    analyze_correlation(can_frames, vcm_data)
