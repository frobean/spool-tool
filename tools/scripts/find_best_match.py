#!/usr/bin/env python3
"""
Systematically search all byte positions and interpretations for 0x6A1
"""

import sys
import struct

def bytes_to_float32_le(b1, b2, b3, b4):
    return struct.unpack('<f', bytes([b1, b2, b3, b4]))[0]

def bytes_to_float32_be(b1, b2, b3, b4):
    return struct.unpack('>f', bytes([b1, b2, b3, b4]))[0]

def bytes_to_int16_le(b1, b2):
    val = (b2 << 8) | b1
    return val - 65536 if val >= 32768 else val

def bytes_to_int16_be(b1, b2):
    val = (b1 << 8) | b2
    return val - 65536 if val >= 32768 else val

def bytes_to_uint16_le(b1, b2):
    return (b2 << 8) | b1

def bytes_to_uint16_be(b1, b2):
    return (b1 << 8) | b2

def parse_can_log(filename):
    frames = []
    with open(filename, 'r') as f:
        for line in f:
            if not line.startswith('RAW,') or '0x6A1' not in line:
                continue
            parts = line.strip().split(',')
            if len(parts) < 11:
                continue
            timestamp = int(parts[1])
            byte_values = [int(b, 16) for b in parts[5:13]]
            frames.append((timestamp, byte_values))
    return frames

def parse_vcm_log(filename):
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

def calculate_rmse(predictions, actuals):
    """Root mean squared error"""
    if len(predictions) != len(actuals):
        return float('inf')
    squared_diffs = [(p - a) ** 2 for p, a in zip(predictions, actuals)]
    return (sum(squared_diffs) / len(squared_diffs)) ** 0.5

if __name__ == '__main__':
    can_file = sys.argv[1]
    vcm_file = sys.argv[2]

    print("Loading data...")
    can_frames = parse_can_log(can_file)
    vcm_data = parse_vcm_log(vcm_file)

    can_start_ms = can_frames[0][0]
    vcm_start_s = vcm_data[0][0]
    time_offset = (can_start_ms / 1000.0) - vcm_start_s

    # All interpretations to test
    interpretations = []

    # Float32 LE/BE at different positions
    for i in range(5):  # bytes 0-3, 1-4, 2-5, 3-6, 4-7
        interpretations.append((
            f"Bytes {i}-{i+3} (LE float32)",
            lambda b, idx=i: bytes_to_float32_le(b[idx], b[idx+1], b[idx+2], b[idx+3])
        ))
        interpretations.append((
            f"Bytes {i}-{i+3} (BE float32)",
            lambda b, idx=i: bytes_to_float32_be(b[idx], b[idx+1], b[idx+2], b[idx+3])
        ))

    # Int16/Uint16 at different positions with various scales
    for i in range(7):  # bytes 0-1 through 6-7
        for scale in [0.01, 0.1, 0.25, 0.5, 1.0, 2.0]:
            interpretations.append((
                f"Bytes {i}-{i+1} (LE int16) * {scale}",
                lambda b, idx=i, s=scale: bytes_to_int16_le(b[idx], b[idx+1]) * s
            ))
            interpretations.append((
                f"Bytes {i}-{i+1} (BE int16) * {scale}",
                lambda b, idx=i, s=scale: bytes_to_int16_be(b[idx], b[idx+1]) * s
            ))
            interpretations.append((
                f"Bytes {i}-{i+1} (LE uint16) * {scale}",
                lambda b, idx=i, s=scale: bytes_to_uint16_le(b[idx], b[idx+1]) * s
            ))
            interpretations.append((
                f"Bytes {i}-{i+1} (BE uint16) * {scale}",
                lambda b, idx=i, s=scale: bytes_to_uint16_be(b[idx], b[idx+1]) * s
            ))

    # Single byte scaled
    for i in range(8):
        for scale in [0.1, 0.5, 1.0, 2.0, 5.0, 10.0]:
            interpretations.append((
                f"Byte {i} * {scale}",
                lambda b, idx=i, s=scale: b[idx] * s
            ))

    print(f"Testing {len(interpretations)} interpretations...")

    results = []

    for name, extract_func in interpretations:
        try:
            can_values = []
            vcm_values = []

            for ts_ms, byte_vals in can_frames:
                ts_s = ts_ms / 1000.0
                vcm_ts = ts_s - time_offset

                can_value = extract_func(byte_vals)

                # Skip obviously wrong values
                if abs(can_value) > 10000:
                    continue

                closest_vcm = min(vcm_data, key=lambda x: abs(x[0] - vcm_ts))
                vcm_time, vcm_rpm, vcm_desired, vcm_engine = closest_vcm

                can_values.append(can_value)
                vcm_values.append(vcm_engine)

            if len(can_values) > 100:
                rmse = calculate_rmse(can_values, vcm_values)
                results.append((rmse, name, can_values, vcm_values))
        except:
            pass

    # Sort by RMSE (best first)
    results.sort(key=lambda x: x[0])

    print()
    print("=" * 100)
    print("Top 20 Best Matches (by RMSE)")
    print("=" * 100)
    print(f"{'Rank':>4} | {'RMSE':>10} | Interpretation")
    print("-" * 100)

    for i, (rmse, name, _, _) in enumerate(results[:20], 1):
        print(f"{i:>4} | {rmse:>10.2f} | {name}")

    # Show detailed comparison for top 3
    print()
    print("=" * 100)
    print("Detailed Comparison - Top 3 Candidates")
    print("=" * 100)

    for rank, (rmse, name, can_values, vcm_values) in enumerate(results[:3], 1):
        print()
        print(f"Rank {rank}: {name} (RMSE={rmse:.2f})")
        print("-" * 100)
        print(f"{'Sample':>6} | {'CAN Value':>10} | {'VCM Engine':>12} | {'Diff':>10} | {'% Error':>10}")
        print("-" * 100)

        # Show every 200th sample
        step = max(1, len(can_values) // 30)
        for i in range(0, len(can_values), step):
            can_val = can_values[i]
            vcm_val = vcm_values[i]
            diff = can_val - vcm_val
            pct_err = (diff / vcm_val * 100) if vcm_val != 0 else 0

            print(f"{i:>6} | {can_val:>10.2f} | {vcm_val:>12.2f} | {diff:>10.2f} | {pct_err:>9.1f}%")
