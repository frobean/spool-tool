#!/usr/bin/env python3
import csv
import math
import struct
from bisect import bisect_left

VCM_PATH = "data/vcm_log-extended.csv"
CAN_PATH = "data/after-extended"


def load_vcm(path):
    vcm_time = []
    vcm_rpm = []
    vcm_des = []
    vcm_eng = []

    with open(path, newline="") as f:
        header = None
        for line in f:
            if line.startswith("Offset,"):
                header = [h.strip() for h in line.strip("\n").split(",")]
                break
        if header is None:
            raise RuntimeError("VCM header not found")

        reader = csv.DictReader(f, fieldnames=header)
        for row in reader:
            if not row.get("Offset"):
                continue
            if row["Offset"] in ("s", "[Channel Data]"):
                continue
            try:
                t = float(row["Offset"])
                rpm = float(row["Engine RPM"])
                des = float(row.get("Desired Brake Torque", "nan"))
                eng = float(row.get("Engine Brake Torque", "nan"))
            except ValueError:
                continue
            vcm_time.append(t)
            vcm_rpm.append(rpm)
            vcm_des.append(des)
            vcm_eng.append(eng)

    return vcm_time, vcm_rpm, vcm_des, vcm_eng


def load_can(path):
    can_time = []
    can_rpm = []
    can_des = []
    can_eng_pairs = []

    with open(path) as f:
        for line in f:
            line = line.strip("\n")
            if not line:
                continue
            parts = line.split(",")
            if len(parts) < 6 or parts[0] != "RAW":
                continue
            try:
                ts_ms = int(parts[1])
                can_id = int(parts[2], 16)
                dlc = int(parts[4])
            except ValueError:
                continue
            if dlc < 8:
                continue
            try:
                data = [int(b, 16) for b in parts[5:13]]
            except ValueError:
                continue

            t = ts_ms / 1000.0
            if can_id == 0x6A0:
                rpm_raw = (data[1] << 8) | data[2]
                rpm = rpm_raw * 0.25
                des_val = struct.unpack("<f", bytes(data[3:7]))[0]
                can_time.append(t)
                can_rpm.append(rpm)
                can_des.append(des_val)
            elif can_id == 0x6A1:
                eng_val = struct.unpack("<f", bytes(data[1:5]))[0]
                can_eng_pairs.append((t, eng_val))

    can_eng_pairs.sort()
    eng_times = [t for t, _ in can_eng_pairs]
    eng_vals = [v for _, v in can_eng_pairs]

    def nearest_eng(t):
        i = bisect_left(eng_times, t)
        if i == 0:
            return eng_vals[0]
        if i >= len(eng_times):
            return eng_vals[-1]
        if abs(eng_times[i] - t) < abs(eng_times[i - 1] - t):
            return eng_vals[i]
        return eng_vals[i - 1]

    can_eng = [nearest_eng(t) for t in can_time]
    return can_time, can_rpm, can_des, can_eng


def interp(x_list, y_list, x):
    i = bisect_left(x_list, x)
    if i == 0:
        return y_list[0]
    if i >= len(x_list):
        return y_list[-1]
    x0, x1 = x_list[i - 1], x_list[i]
    y0, y1 = y_list[i - 1], y_list[i]
    if x1 == x0:
        return y0
    return y0 + (y1 - y0) * ((x - x0) / (x1 - x0))


def best_rpm_alignment(can_time, can_rpm, vcm_time, vcm_rpm):
    best = None
    for step in range(-10000, 1):
        offset = step / 100.0
        xs = []
        ys = []
        for t, rpm in zip(can_time, can_rpm):
            vt = t + offset
            if vt < vcm_time[0] or vt > vcm_time[-1]:
                continue
            xs.append(rpm)
            ys.append(interp(vcm_time, vcm_rpm, vt))
        if len(xs) < 100:
            continue
        mx = sum(xs) / len(xs)
        my = sum(ys) / len(ys)
        num = sum((x - mx) * (y - my) for x, y in zip(xs, ys))
        denx = math.sqrt(sum((x - mx) ** 2 for x in xs))
        deny = math.sqrt(sum((y - my) ** 2 for y in ys))
        if denx == 0 or deny == 0:
            continue
        r = num / (denx * deny)
        if best is None or r > best[0]:
            best = (r, offset)
    if best is None:
        raise RuntimeError("No alignment found")
    return best


def compute_fit(can_time, can_vals, vcm_time, vcm_vals, offset):
    xs = []
    ys = []
    for t, cv in zip(can_time, can_vals):
        vt = t + offset
        if vt < vcm_time[0] or vt > vcm_time[-1]:
            continue
        vv = interp(vcm_time, vcm_vals, vt)
        if math.isnan(vv):
            continue
        xs.append(cv)
        ys.append(vv)

    n = len(xs)
    if n == 0:
        return 0, float("nan"), float("nan"), float("nan")

    mx = sum(xs) / n
    my = sum(ys) / n
    sxx = sum((x - mx) ** 2 for x in xs)
    sxy = sum((x - mx) * (y - my) for x, y in zip(xs, ys))
    a = sxy / sxx if sxx != 0 else float("nan")
    b = my - a * mx if sxx != 0 else float("nan")
    denx = math.sqrt(sum((x - mx) ** 2 for x in xs))
    deny = math.sqrt(sum((y - my) ** 2 for y in ys))
    r = (sxy / (denx * deny)) if denx and deny else float("nan")
    return n, a, b, r


def main():
    vcm_time, vcm_rpm, vcm_des, vcm_eng = load_vcm(VCM_PATH)
    can_time, can_rpm, can_des, can_eng = load_can(CAN_PATH)

    best_r, best_offset = best_rpm_alignment(can_time, can_rpm, vcm_time, vcm_rpm)
    n1, a1, b1, r1 = compute_fit(can_time, can_des, vcm_time, vcm_des, best_offset)
    n2, a2, b2, r2 = compute_fit(can_time, can_eng, vcm_time, vcm_eng, best_offset)

    print("Best RPM alignment: R=%.4f offset=%.2fs" % (best_r, best_offset))
    print(
        "Desired torque fit (CAN raw vs VCM Desired): n=%d slope=%.4f intercept=%.4f R=%.4f"
        % (n1, a1, b1, r1)
    )
    print(
        "Engine torque fit (CAN raw vs VCM Engine): n=%d slope=%.4f intercept=%.4f R=%.4f"
        % (n2, a2, b2, r2)
    )


if __name__ == "__main__":
    main()
