"""Capture the four native Vulkan reference scenes and check independent runs."""
import argparse
import csv
import math
import os
from pathlib import Path
import re
import statistics
import subprocess

SCENES = ("workshop", "night-drive", "dock", "globe")


def read_run(log, name, timings, compare):
    lines = log.read_text(encoding="utf-8", errors="replace").splitlines()

    def single(prefix):
        values = [line for line in lines if line.startswith(prefix)]
        if len(values) != 1:
            raise RuntimeError(f"Expected one {prefix} record in {log}")
        return values[0]

    def fields(prefix):
        return dict(re.findall(r"(\w+)=(\d+)", single(prefix)))

    start = int(single("[sample-start]").split()[1])
    capture = fields("[capture] lights=")
    summary = fields(f"[reference] {name} ")
    if int(summary["seed"]) != 0x5EED or int(summary["traffic"]) != (64 if name in ("night-drive", "intersection") else 0):
        raise RuntimeError(f"Unexpected reference inputs in {log}")
    if compare and int(fields("[capture] max_channel_delta=")["max_channel_delta"]) > 1:
        raise RuntimeError(f"Image exceeds one code value in {log}")
    display = single("[display]")
    if "visible=0" not in display or "size=1920x1080" not in display:
        raise RuntimeError(f"Unexpected reference display in {log}")
    if "0 online bytes" not in single("[sky]") or any("WinHTTP" in line for line in lines):
        raise RuntimeError(f"Expected offline resources in {log}")
    if any("Validation Error" in line or "SYNC-HAZARD" in line for line in lines):
        raise RuntimeError(f"Vulkan validation failed in {log}")

    def frames(prefix):
        return {int(parts[1]): list(map(float, parts[2:])) for line in lines
                if line.startswith(prefix) for parts in [line.split()]}

    cpu, gpu = frames("[vulkan-ms]"), frames("[gpu-ms]")
    # Final frame carries the transfer, and is never part of the baseline.
    samples = range(start, int(summary["frames"]))
    if len(samples) != (600 if timings else 12) or not cpu.keys() >= set(samples):
        raise RuntimeError(f"Incomplete CPU sample in {log}")
    if gpu and not gpu.keys() >= set(samples):
        raise RuntimeError(f"Incomplete GPU sample in {log}")
    adapter = "[render] Vulkan adapter "
    result = dict(scene=name, device=single(adapter)[len(adapter):],
                  frames=len(samples), lights=capture["lights"], mask_bytes=capture["mask_bytes"],
                  faces=capture["shadow_faces"], local_peak_bytes=summary["local_peak"]
                  if int(capture["memory_budget"]) else "unavailable")

    def record(label, data):
        values = sorted(data)
        result[label + "_median_ms"] = round(statistics.median(values), 4) if values else "unavailable"
        result[label + "_p95_ms"] = values[math.ceil(.95 * len(values)) - 1] if values else "unavailable"

    if timings:
        extraction = frames("[extract-ms]")
        if not extraction.keys() >= set(samples):
            raise RuntimeError(f"Incomplete extraction sample in {log}")
        record("cpu_extract", (extraction[i][0] for i in samples))
    record("cpu_scene", (cpu[i][0] for i in samples))
    record("cpu_draw", (cpu[i][-1] for i in samples))
    for label, lo, hi in (("cull", 0, 1), ("shadow", 1, 2), ("scene", 2, 5), ("gpu", 0, 6)):
        record(label, (round(sum(gpu[i][lo:hi]), 4) for i in samples if gpu))
    if timings:
        exposure = frames("[exposure-ms]")
        if gpu and not exposure.keys() >= set(samples):
            raise RuntimeError(f"Incomplete resolve sample in {log}")
        for index, name in enumerate(("character_glass", "internal", "rotor", "resolve_output")):
            record(name, (exposure[i][index] for i in samples if gpu))
    return result


def check_shadow_work(log, name, args, row):
    lines = log.read_text(encoding="utf-8", errors="replace").splitlines()
    reports = [{k: int(v) for k, v in re.findall(r"(\w+)=(\d+)", line)}
               for line in lines if line.startswith("[shadow-work]")]
    layers, faces, texels = args.shadow_budget or (8, 32, 8388608)
    frames = int(re.search(r"frames=(\d+)", next(line for line in lines if line.startswith("[reference]")))[1])
    if len(reports) != frames:
        raise RuntimeError(f"Missing shadow work in {log}")
    for i, work in enumerate(reports, 1):
        if (work["updated"] > faces or work["texels"] > texels or work["layers"] > layers
                or work["bytes"] > 32 << 20 or (work["updated"] == 0 and (work["draws"] or work["texels"]))):
            raise RuntimeError(f"Excess shadow work on frame {i} in {log}")
    for key in ("updated", "texels", "draws", "layers", "bytes"):
        row["peak_shadow_" + key] = max(work[key] for work in reports)
    if args.shadow_failure and reports[4]["allocation"] != 1:
        raise RuntimeError(f"Missing allocation fallback in {log}")
    if args.shadow_motion:
        for i in range(6, 19):
            work = reports[i]
            if (work["updated"] != 6 or work["reused"] != 6 or
                    work["texels"] != 393216 or not work["draws"]):
                raise RuntimeError(f"Moving lantern did not update independently on frame {i+1} in {log}")
    if args.shadow_reuse and not args.shadow_budget and not args.optional_passes:
        if any(work["updated"] or work["draws"] for work in reports[-12:]):
            raise RuntimeError(f"Static local depth redrawn after warm-up in {log}")
    if args.shadow_budget == [1, 6, 393216] and name == "dock" and not args.optional_passes:
        if reports[0]["updated"] != 6 or reports[0]["face_limit"] != 1:
            raise RuntimeError(f"Expected one funded lantern on the first frame in {log}")
        if args.shadow_reuse:
            if (reports[1]["updated"] != 6 or reports[1]["reused"] != 6 or
                    any(w["reused"] != 12 or w["updated"] for w in reports[-12:])):
                raise RuntimeError(f"Failed to warm both lanterns within the six-face budget in {log}")
        elif any(w["updated"] != 6 or w["reused"] for w in reports):
            raise RuntimeError(f"Expected a single lantern under forced redraw in {log}")
    if args.shadow_budget == [0, 0, 0] and name in ("workshop", "dock"):
        if int(row["lights"]) == 0 or any(work["updated"] or work["reused"] for work in reports):
            raise RuntimeError(f"Zero shadow budget did not preserve direct lighting in {log}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("executable", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--timings", action="store_true", help="120 warm-up frames, 600 samples, three runs")
    parser.add_argument("--compare", type=Path, help="directory with the original four PNGs")
    parser.add_argument("--scene", choices=(*SCENES, "intersection"))
    parser.add_argument("--gpu", choices=("integrated", "discrete"), help="require this Vulkan device type")
    parser.add_argument("--shadow-budget", type=int, nargs=3, metavar=("LAYERS", "FACES", "TEXELS"),
                        help="lower the offline depth budgets for all local lights")
    parser.add_argument("--shadow-motion", action="store_true", help="move one of the two dock lanterns")
    parser.add_argument("--shadow-failure", action="store_true", help="inject a dock shadow atlas growth failure")
    parser.add_argument("--shadow-reuse", action="store_true", help="verify preserved depth against forced redraw")
    parser.add_argument("--shadow-history", action="store_true", help="track depth revisions alongside forced redraw")
    parser.add_argument("--split-check", action="store_true", help="compare the night drive at a 48 m split, including opaque depth")
    parser.add_argument("--optional-passes", action="store_true", help="workshop with a fixed shutter interval and open inventory")
    parser.add_argument("--capture-ui", action="store_true", help="save versioned final overlay inputs and separate live BGRA output")
    parser.add_argument("--verify-ui", nargs=2, type=Path, metavar=("REPLAY", "SHADERS"),
                        help="capture the interface and check it using an independent windowless renderer")
    parser.add_argument("--verify-globe", nargs=2, type=Path, metavar=("REPLAY", "SHADERS"),
                        help="reconstruct the entire globe frame from captured renderer inputs")
    args = parser.parse_args()
    if args.shadow_budget and any(not 0 <= v <= cap for v, cap in zip(args.shadow_budget, (8, 32, 8388608))):
        parser.error("Use nonnegative shadow limits up to 8 layers, 32 faces, 8388608 texels")
    if args.timings and (args.shadow_history or args.shadow_budget or args.shadow_failure):
        parser.error("Collect readback, custom budget and fault diagnostics separately from timings")
    if args.shadow_failure or args.shadow_motion:
        if args.shadow_budget:
            parser.error("Use the default shadow budget for the paired lantern tests")
        if args.scene not in (None, "dock") or args.verify_globe or args.optional_passes or args.split_check:
            parser.error("The motion and allocation tests use the paired dock lanterns")
        if not args.timings:
            args.shadow_reuse = True
        args.scene = "dock"
    if args.shadow_reuse:
        if not args.compare:
            parser.error("--shadow-reuse requires a forced-redraw reference")
        args.shadow_history = not args.timings
    if args.verify_globe:
        if (args.capture_ui or args.verify_ui or args.timings or args.optional_passes or args.split_check
                or args.scene not in (None, "globe")):
            parser.error("--verify-globe requires the globe fixture alone")
        args.scene = "globe"
        replay, shaders = (path.resolve(strict=True) for path in args.verify_globe)
    mode = "globe" if args.verify_globe else "interface"
    verify = args.verify_globe or args.verify_ui
    if args.verify_ui:
        args.capture_ui = True
        replay, shaders = (path.resolve(strict=True) for path in args.verify_ui)
    if args.capture_ui and (args.timings or not (args.scene or args.optional_passes)):
        parser.error("--capture-ui requires one scene and no timing run")
    if args.optional_passes:
        if args.split_check or (args.scene and args.scene != "workshop"):
            parser.error("--optional-passes uses the workshop fixture")
        args.scene = "workshop"
    if args.split_check:
        if args.scene and args.scene != "night-drive":
            parser.error("--split-check uses the night-drive fixture")
        args.scene = "night-drive"
    exe = args.executable.resolve(strict=True)
    root = args.output.resolve()
    root.mkdir(parents=True, exist_ok=True)
    baseline = args.compare.resolve(strict=True) if args.compare else root / "run-1"
    inputs = {}
    runs = range(1, 4 if args.timings else 3)
    if args.compare and any((root / f"run-{i}").resolve() == baseline for i in runs):
        parser.error("Use a separate output directory for comparisons")
    with (root / "reference.csv").open("w", newline="", encoding="utf-8") as csvfile:
        writer = None
        for run in runs:
            directory = root / f"run-{run}"
            directory.mkdir(exist_ok=True)
            for name in (args.scene,) if args.scene else SCENES:
                env = {k: v for k, v in os.environ.items() if not k.startswith("ENGINE_TEST_")}
                env.update(ENGINE_TEST_RENDER_REFERENCE=name, ENGINE_TEST_REFERENCE_DIR=str(directory),
                           ENGINE_PRESENT_MODE="fifo")
                if args.gpu:
                    env["ENGINE_TEST_REFERENCE_GPU"] = args.gpu
                if args.shadow_history:
                    env["ENGINE_TEST_SHADOW_HISTORY"] = "1"
                if args.shadow_reuse:
                    env["ENGINE_TEST_SHADOW_REUSE"] = "1"
                if args.shadow_motion:
                    env["ENGINE_TEST_SHADOW_MOTION"] = "1"
                if args.shadow_budget:
                    env["ENGINE_TEST_SHADOW_BUDGET"] = " ".join(map(str, args.shadow_budget))
                if args.shadow_failure:
                    env["ENGINE_TEST_SHADOW_FAILURE"] = "1"
                if args.capture_ui or args.verify_globe:
                    env["ENGINE_TEST_CAPTURE_GLOBE" if args.verify_globe else "ENGINE_TEST_CAPTURE_UI"] = "1"
                    package = directory / ("globe.ptgl" if args.verify_globe else "interface.ptui")
                    expected = directory / f"{mode}.bgra"
                    if verify and (package.exists() or expected.exists()):
                        parser.error("Use a fresh output directory for replay verification")
                if args.split_check:
                    env["ENGINE_TEST_SPLIT_DEPTH"] = "1"
                if args.optional_passes:
                    env["ENGINE_TEST_OPTIONAL_PASSES"] = "1"
                if args.timings:
                    env["ENGINE_TEST_REFERENCE_TIMINGS"] = "1"
                compare = run > 1 or args.compare is not None
                if compare:
                    env["ENGINE_TEST_REFERENCE_COMPARE"] = str(baseline)
                log = directory / (name + ".log")
                with log.open("wb") as stream:
                    proc = subprocess.run([exe, "--engine-baseline"], env=env, cwd=exe.parent,
                                          stdout=stream, stderr=subprocess.STDOUT, timeout=300)
                if proc.returncode:
                    raise RuntimeError(f"Capture failed ({proc.returncode}), see {log}")
                row = dict(run=run, **read_run(log, name, args.timings, compare))
                if args.timings:
                    text = log.read_text(encoding="utf-8", errors="replace")
                    if "[shadow-work]" in text or "[shadow-history]" in text:
                        raise RuntimeError(f"Shadow diagnostics active during timing in {log}")
                    settings = f"moving={int(args.shadow_motion)} warmup=120 samples=600"
                    if f"[timed-shadow] reuse={int(args.shadow_reuse)} {settings}" not in text:
                        raise RuntimeError(f"Unexpected shadow configuration in {log}")
                    row.update(reuse=int(args.shadow_reuse), moving=int(args.shadow_motion))
                    if args.shadow_reuse:
                        original = baseline / (name + ".log")
                        if f"[timed-shadow] reuse=0 {settings}" not in original.read_text(encoding="utf-8", errors="replace"):
                            raise RuntimeError(f"Expected matching forced redraw in {original}")
                        forced = read_run(original, name, True, False)
                        if any(row[k] != forced[k] for k in ("device", "lights", "mask_bytes", "faces")):
                            raise RuntimeError(f"Unmatched forced shadow workload in {log}")
                if args.shadow_history or args.shadow_budget:
                    check_shadow_work(log, name, args, row)
                if args.shadow_history:
                    reports = re.findall(r"\[shadow-history\] frame=(\d+) forced=(\d+) unchanged=(\d+) reused=(\d+)",
                                         log.read_text(encoding="utf-8", errors="replace"))
                    if (not reports or int(reports[0][2]) or
                            any(not int(r) <= int(u) <= int(f) for _, f, u, r in reports)):
                        raise RuntimeError(f"Invalid shadow history in {log}")
                    row.update(local_faces=int(reports[-1][1]), unchanged=int(reports[-1][2]), reused=int(reports[-1][3]))
                    if args.shadow_failure:
                        diagnostic = "[shadow-failure] resident=12 denied=1 direct=1"
                        if (log.read_text(encoding="utf-8", errors="replace").count(diagnostic) != 1
                                or ("5", "12", "12", "12") not in reports):
                            raise RuntimeError(f"Shadow growth failure lost prior assignments in {log}")
                    if args.shadow_reuse and not args.shadow_budget and name == "dock" and not any(
                            int(f) == 12 and int(r) == 6 for _, f, _, r in reports):
                        raise RuntimeError(f"Missing partial lantern update in {log}")
                    if args.shadow_reuse and not args.shadow_budget and name in ("workshop", "dock") and not args.optional_passes:
                        expected_faces = 12 if name == "dock" else 1
                        if any(int(r) != expected_faces for _, _, _, r in reports[-12:]):
                            raise RuntimeError(f"Static local depth redrawn after warm-up in {log}")
                    print(f"{name} local faces {row['local_faces']}, unchanged {row['unchanged']}, reused {row['reused']}")
                if (args.capture_ui or args.verify_globe) and (not package.is_file() or expected.stat().st_size != 1920 * 1080 * 4):
                    raise RuntimeError(f"Missing {mode} capture in {directory}")
                if verify:
                    check = subprocess.run([replay, f"--{mode}", package, shaders, expected],
                                           stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=120)
                    result = check.stdout.decode("utf-8", errors="replace")
                    (directory / "replay.log").write_text(result, encoding="utf-8")
                    if check.returncode or any(tag in result for tag in ("VUID-", "SYNC-HAZARD", "Validation Error")):
                        raise RuntimeError(f"{mode} replay failed in {directory}")
                    print(result.strip())
                if args.optional_passes:
                    report = next((line for line in log.read_text(encoding="utf-8", errors="replace").splitlines()
                                   if line.startswith("[passes]")), "")
                    counts = dict(re.findall(r"(\w+)=(\d+)", report))
                    if any(int(counts.get(key, 0)) <= 0 for key in ("glass", "rotor", "inventory", "ui")):
                        raise RuntimeError(f"Missing optional workshop pass in {log}")
                if args.split_check:
                    depth = (directory / "night-drive.depth").read_bytes()
                    if len(depth) != 1920 * 1080 * 4 or (compare and depth != (baseline / "night-drive.depth").read_bytes()):
                        raise RuntimeError(f"Reversed-Z depth changed in {log}")
                workload = tuple(row[key] for key in ("device", "lights", "mask_bytes", "faces"))
                if inputs.setdefault(name, workload) != workload:
                    raise RuntimeError(f"Workload changed between runs in {log}")
                if not writer:
                    writer = csv.DictWriter(csvfile, fieldnames=row)
                    writer.writeheader()
                writer.writerow(row)
                csvfile.flush()
                print(f"{name} run {run} GPU median {row['gpu_median_ms']} ms", flush=True)


if __name__ == "__main__":
    main()
