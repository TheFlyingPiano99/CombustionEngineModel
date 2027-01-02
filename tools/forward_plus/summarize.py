"""Summarize one compare_lights CSV, keeping current and summary samples paired."""

import csv
import math
import statistics
import sys


def read_pairs(path):
    scenes = {}
    with open(path, newline="", encoding="utf-8-sig") as file:
        reader = csv.DictReader(file)
        stages = ("cull", "shade", "total")
        if "frame_ms" in (reader.fieldnames or ()):
            stages += ("pack", "host", "frame")
        for row in reader:
            key = row["scene"], int(row["lights"]), int(row["pixels"])
            pairs = scenes.setdefault(key, {})
            sample = pairs.setdefault(int(row["pair"]), {})
            mode = row["mode"]
            if mode in sample or mode not in ("current", "summary"):
                raise ValueError(f"Unexpected or duplicate mode for {key}")
            times = tuple(float(row[f"{stage}_ms"]) for stage in stages)
            if not all(math.isfinite(x) and x >= 0 for x in times) or times[2] <= 0:
                raise ValueError(f"Invalid timestamps for {key}")
            if len(times) > 3 and not 0 < times[3] <= times[4] <= times[5]:
                raise ValueError(f"Invalid host intervals for {key}")
            sample[mode] = times

    expected = {"empty", "small", "partial", "sparse", "shuffled", "overlap"}
    if {key[0] for key in scenes} != expected or len(scenes) != len(expected):
        raise ValueError("Expected one complete run of all six scenes")
    if len({len(pairs) for pairs in scenes.values()}) != 1:
        raise ValueError("Missing or unequal sample counts")
    for key, pairs in scenes.items():
        if set(pairs) != set(range(len(pairs))) or any(len(p) != 2 for p in pairs.values()):
            raise ValueError(f"Incomplete pairs for {key}")
    return scenes


def summarize(pairs, mode):
    cull, shade, total = zip(*(p[mode][:3] for p in pairs.values()))
    p95 = sorted(total)[math.ceil(.95 * len(total)) - 1]
    return statistics.median(cull), statistics.median(shade), statistics.median(total), p95


def main(path):
    print("scene lights pixels pairs mode cull_p50_ms shade_p50_ms total_p50_ms total_p95_ms")
    for key, pairs in read_pairs(path).items():
        medians = []
        for mode in ("current", "summary"):
            values = summarize(pairs, mode)
            medians.append(values[2])
            print(*key, len(pairs), mode, *(f"{v:.3f}" for v in values))
        wins = sum(p["summary"][2] < p["current"][2] for p in pairs.values())
        print(f"  total median change {100*(medians[1]/medians[0]-1):+.1f}%"
              f"   summary faster in {wins}/{len(pairs)} pairs")


if __name__ == "__main__":
    main(sys.argv[1])
