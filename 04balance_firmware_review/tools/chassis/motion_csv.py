"""Export a frozen chassis_motion_trace memory dump in chronological order."""
import argparse
import csv
from pathlib import Path
import struct

HEADER = struct.Struct("<3I")
SAMPLE = struct.Struct("<3I24f2hH10B")
CAPACITY = 160
FIELDS = (
    "ms period_us can_rejected vx_m_s vy_m_s wz_rad_s speed_ref_m_s yaw_ref_rad_s "
    "speed_m_s position_error_m pitch_rad roll_rad yaw_rate_rad_s wheel_l_m_s wheel_r_m_s "
    "length_l_m length_r_m support_l_n support_r_n balance_l_nm balance_r_nm "
    "motion_l_nm motion_r_nm output_l_nm output_r_nm radial_error_l_n radial_error_r_n "
    "current_l current_r drive_states ground_mask mode "
    "faults fresh_mask mit_mask wheel_limit_mask flags collision speed_owner motion_link"
).split()
FLAGS = "sample_valid fusion_valid locked manual stopping roll_limited wait_neutral trip".split()


def export(data, output):
    if len(data) != HEADER.size + CAPACITY * SAMPLE.size:
        raise ValueError("Unexpected motion trace size. Check firmware and export the entire structure.")
    next_slot, count, freeze = HEADER.unpack_from(data)
    if next_slot >= CAPACITY or count > CAPACITY or freeze > 1 or (count < CAPACITY and next_slot != count):
        raise ValueError("Inconsistent trace header. Freeze the trace before reading.")
    writer = csv.writer(output)
    writer.writerow(["elapsed_ms", *FIELDS, *FLAGS])
    for i in range(count):
        slot = (next_slot - count + i) % CAPACITY
        row = SAMPLE.unpack_from(data, HEADER.size + slot * SAMPLE.size)
        if i == 0:
            start = row[0]
        flags = row[-4]
        writer.writerow([(row[0] - start) & 0xffffffff, *row, *((flags >> j) & 1 for j in range(8))])
    return count


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("dump", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    raw = args.dump.read_bytes()
    with args.output.open("w", encoding="utf-8", newline="") as output:
        print(f"{export(raw, output)} motion samples")
