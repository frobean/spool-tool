#!/usr/bin/env python3
"""
Analyze both 0x6A0 and 0x6A1 separately
"""

import sys
import struct

def bytes_to_float32(b1, b2, b3, b4, big_endian=True):
    """Convert four bytes to IEEE 754 float"""
    if big_endian:
        bytes_data = bytes([b1, b2, b3, b4])
        return struct.unpack('>f', bytes_data)[0]
    else:
        bytes_data = bytes([b4, b3, b2, b1])
        return struct.unpack('>f', bytes_data)[0]

def parse_can_log(filename):
    """Parse CAN capture file, return dict of id -> [(timestamp_ms, bytes), ...]"""
    frames = {'0x6A0': [], '0x6A1': []}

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

            if can_id in frames:
                frames[can_id].append((timestamp, byte_values))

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

if __name__ == '__main__':
    can_file = sys.argv[1]
    vcm_file = sys.argv[2]

    print("Loading CAN capture...")
    can_frames = parse_can_log(can_file)

    print("Loading VCM log...")
    vcm_data = parse_vcm_log(vcm_file)

    can_start_ms = can_frames['0x6A0'][0][0] if can_frames['0x6A0'] else 0
    vcm_start_s = vcm_data[0][0] if vcm_data else 0
    time_offset = (can_start_ms / 1000.0) - vcm_start_s

    print()
    print("=" * 80)
    print("0x6A0 Analysis (bytes 3-6 LE float)")
    print("=" * 80)
    print(f"{'CAN time':>10} | {'CAN value':>10} | {'VCM time':>10} | {'VCM torque':>10} | {'Diff':>8}")
    print("-" * 80)

    step = max(1, len(can_frames['0x6A0']) // 50)
    for i in range(0, len(can_frames['0x6A0']), step):
        ts_ms, byte_vals = can_frames['0x6A0'][i]
        ts_s = ts_ms / 1000.0
        vcm_ts = ts_s - time_offset

        can_value = bytes_to_float32(byte_vals[3], byte_vals[4], byte_vals[5], byte_vals[6], False)

        closest_vcm = min(vcm_data, key=lambda x: abs(x[0] - vcm_ts))
        vcm_time, vcm_rpm, vcm_torque = closest_vcm

        diff = can_value - vcm_torque

        print(f"{ts_s:10.2f} | {can_value:10.2f} | {vcm_time:10.2f} | {vcm_torque:10.2f} | {diff:8.2f}")

    print()
    print("=" * 80)
    print("0x6A1 Analysis - Testing multiple byte positions")
    print("=" * 80)

    # Try different byte interpretations for 0x6A1
    interpretations = [
        ("Bytes 1-4 (LE float)", lambda b: bytes_to_float32(b[1], b[2], b[3], b[4], False)),
    ]

    for name, extract_func in interpretations:
        print()
        print(f"{name}:")
        print(f"{'CAN time':>10} | {'CAN value':>10} | {'VCM time':>10} | {'VCM torque':>10} | {'Diff':>8}")
        print("-" * 80)

        step2 = max(1, len(can_frames['0x6A1']) // 50)
        for i in range(0, len(can_frames['0x6A1']), step2):
            ts_ms, byte_vals = can_frames['0x6A1'][i]
            ts_s = ts_ms / 1000.0
            vcm_ts = ts_s - time_offset

            try:
                can_value = extract_func(byte_vals)

                closest_vcm = min(vcm_data, key=lambda x: abs(x[0] - vcm_ts))
                vcm_time, vcm_rpm, vcm_torque = closest_vcm

                diff = can_value - vcm_torque

                print(f"{ts_s:10.2f} | {can_value:10.2f} | {vcm_time:10.2f} | {vcm_torque:10.2f} | {diff:8.2f}")
            except:
                pass
