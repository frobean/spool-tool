#!/usr/bin/env python3
"""
Verify dual torque correlation with BOTH VCM columns
"""

import sys
import struct

def bytes_to_float32(b1, b2, b3, b4):
    """Convert four bytes to IEEE 754 float (LE)"""
    bytes_data = bytes([b1, b2, b3, b4])
    return struct.unpack('<f', bytes_data)[0]

def parse_can_log(filename):
    """Parse CAN capture"""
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
    """Parse VCM log with BOTH torque columns"""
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
                if len(parts) >= 4:
                    try:
                        timestamp = float(parts[0])
                        rpm = float(parts[1])
                        desired_torque = float(parts[2])
                        engine_torque = float(parts[3])
                        data.append((timestamp, rpm, desired_torque, engine_torque))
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
    print("=" * 100)
    print("0x6A0 bytes 3-6 (LE float) vs VCM DESIRED Torque")
    print("=" * 100)
    print(f"{'CAN time':>10} | {'CAN value':>10} | {'VCM Desired':>12} | {'Diff':>8}")
    print("-" * 100)

    step = max(1, len(can_frames['0x6A0']) // 30)
    for i in range(0, len(can_frames['0x6A0']), step):
        ts_ms, byte_vals = can_frames['0x6A0'][i]
        ts_s = ts_ms / 1000.0
        vcm_ts = ts_s - time_offset

        can_value = bytes_to_float32(byte_vals[3], byte_vals[4], byte_vals[5], byte_vals[6])

        closest_vcm = min(vcm_data, key=lambda x: abs(x[0] - vcm_ts))
        vcm_time, vcm_rpm, vcm_desired, vcm_engine = closest_vcm

        diff = can_value - vcm_desired

        print(f"{ts_s:10.2f} | {can_value:10.2f} | {vcm_desired:12.2f} | {diff:8.2f}")

    print()
    print("=" * 100)
    print("0x6A1 bytes 1-4 (LE float) vs VCM ENGINE Torque")
    print("=" * 100)
    print(f"{'CAN time':>10} | {'CAN value':>10} | {'VCM Engine':>12} | {'Diff':>8}")
    print("-" * 100)

    step2 = max(1, len(can_frames['0x6A1']) // 30)
    for i in range(0, len(can_frames['0x6A1']), step2):
        ts_ms, byte_vals = can_frames['0x6A1'][i]
        ts_s = ts_ms / 1000.0
        vcm_ts = ts_s - time_offset

        can_value = bytes_to_float32(byte_vals[1], byte_vals[2], byte_vals[3], byte_vals[4])

        closest_vcm = min(vcm_data, key=lambda x: abs(x[0] - vcm_ts))
        vcm_time, vcm_rpm, vcm_desired, vcm_engine = closest_vcm

        diff = can_value - vcm_engine

        print(f"{ts_s:10.2f} | {can_value:10.2f} | {vcm_engine:12.2f} | {diff:8.2f}")
