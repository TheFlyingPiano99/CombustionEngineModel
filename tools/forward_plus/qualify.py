"""Reduce three complete traversal runs on one adapter to per-run p50/p95 rows."""
import argparse
import csv
import math
from pathlib import Path
import re
import statistics
import sys

from summarize import read_pairs


def collect(paths):
    rows = []
    baseline = None
    for run, path in enumerate(paths, 1):
        scenes = read_pairs(path)
        counts = {"empty": 0, "small": 64, "partial": 4503, "sparse": 16384, "shuffled": 16384, "overlap": 16384}
        expected = {(name, lights, 32 * 32 if name == "overlap" else 1920 * 1080) for name, lights in counts.items()}
        if set(scenes) != expected:
            raise ValueError(f"Unexpected light counts or extent in {path}")
        log = path.with_suffix(".log").read_text(encoding="utf-8-sig", errors="replace")
        device = re.fullmatch(r"(.+) driver=(\d+) timestamp_ns=\S+ warmup=120 pairs=600", log.splitlines()[0])
        if not device or "Validation Error" in log or "SYNC-HAZARD" in log:
            raise ValueError(f"Check adapter, validation or sample count in {path}")
        memory = re.search(r"^extent=1920x1080 rebase=0 allocated_bytes=(\d+) local_bytes=(\d+)$", log, re.MULTILINE)
        stages = ("cull", "shade", "total")
        if memory:
            stages += ("pack", "host", "frame")
        inputs = device.groups(), set(scenes), memory.groups() if memory else None
        if baseline is None:
            baseline = inputs
        if inputs != baseline:
            raise ValueError(f"Adapter, driver or workload differs in {path}")
        for (scene, lights, pixels), pairs in scenes.items():
            probe = re.search(rf"^{scene} intersections/pixel: current=(\S+) summary=(\S+) fine=(\S+) candidates=(\S+)",
                              log, re.MULTILINE)
            if not probe or len(pairs) != 600 or f"{scene} matched {pixels} pixels," not in log:
                raise ValueError(f"Missing pairs, mask probe or pixel check for {scene} in {path}")
            linear, coarse, fine, candidates = map(float, probe.groups())
            for mode in ("current", "summary"):
                row = dict(device=device[1], driver=device[2], run=run, scene=scene, lights=lights, pixels=pixels,
                           pairs=len(pairs), mode="linear" if mode == "current" else mode,
                           mask_words=linear if mode == "current" else coarse + fine, candidates=candidates)
                if memory:
                    row.update(allocated_bytes=int(memory[1]), local_bytes=int(memory[2]))
                for stage, values in zip(stages, zip(*(p[mode] for p in pairs.values())), strict=True):
                    row[stage + "_median_ms"] = round(statistics.median(values), 6)
                    row[stage + "_p95_ms"] = sorted(values)[math.ceil(.95 * len(values)) - 1]
                rows.append(row)
    return rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", type=Path, nargs=3, help="three CSVs with corresponding .log files")
    args = parser.parse_args()
    if len({path.resolve() for path in args.runs}) != 3:
        parser.error("Use three separate runs")
    rows = collect(args.runs)
    writer = csv.DictWriter(sys.stdout, fieldnames=rows[0], lineterminator="\n")
    writer.writeheader()
    writer.writerows(rows)
    extended = "host_p95_ms" in rows[0]
    passed = True
    for scene in dict.fromkeys(r["scene"] for r in rows):
        labels = ["total", "host", "frame"] if extended else ["total"]
        for label in labels:
            linear, summary = (statistics.median(r[label + "_p95_ms"] for r in rows
                                                 if r["scene"] == scene and r["mode"] == mode)
                               for mode in ("linear", "summary"))
            if scene == "sparse" and label == "total":
                passed &= summary <= .85 * linear
            elif scene in ("small", "shuffled", "overlap"):
                passed &= summary <= 1.05 * linear
            print(f"{scene} {label} p95 {linear:.4f} to {summary:.4f} ms ({100*(summary/linear-1):+.1f}%)",
                  file=sys.stderr)
    status = ("PASS" if passed else "FAIL") if extended else "incomplete, missing CPU data"
    print(f"Traversal benchmark {status}", file=sys.stderr)
    if not passed or not extended:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
