"""Run matching packaged game builds with linear and summary lighting shaders."""
import argparse
import csv
import os
from pathlib import Path
import re
import shutil
import subprocess

from reference import SCENES, read_run


def stage(exe, compiler, root):
    """Use one binary and one asset set. Never replace the installed shaders."""
    shaders = Path(__file__).resolve().parents[2] / "src/shaders"
    programs = {}
    for mode in ("linear", "summary"):
        package = root / mode
        binary = package / "Release"
        binary.mkdir(parents=True)
        for file in [exe, *exe.parent.glob("*.dll")]:
            shutil.copyfile(file, binary / file.name)
        data = package / "share/PassingThrough"
        shutil.copytree(exe.parent.parent / "share/PassingThrough", data)
        flags = ["-DFORWARD_PLUS_SUMMARY=1"] if mode == "summary" else []
        for source in sorted(shaders.iterdir()):
            if source.suffix not in (".vert", ".frag", ".comp"):
                continue
            if '#include "lighting.glsl"' in source.read_text(encoding="utf-8"):
                target = data / "shaders" / (source.name + ".spv")
                subprocess.run([compiler, *flags, source, "-o", target], check=True)
        programs[mode] = binary / exe.name
    scene = "share/PassingThrough/shaders/scene.frag.spv"
    if (root / "linear" / scene).read_bytes() == (root / "summary" / scene).read_bytes():
        raise ValueError("Both scene shaders are identical")
    return programs


def capture(exe, directory, gpu, name, timings, baseline):
    directory.mkdir(parents=True)
    env = {k: v for k, v in os.environ.items() if not k.startswith("ENGINE_TEST_")}
    env.update(ENGINE_TEST_RENDER_REFERENCE=name, ENGINE_TEST_REFERENCE_DIR=str(directory),
               ENGINE_PRESENT_MODE="fifo", ENGINE_TEST_REFERENCE_GPU=gpu)
    if timings:
        env["ENGINE_TEST_REFERENCE_TIMINGS"] = "1"
    if baseline:
        env["ENGINE_TEST_REFERENCE_COMPARE"] = str(baseline)
    log = directory / (name + ".log")
    with log.open("wb") as stream:
        result = subprocess.run([exe, "--engine-baseline"], cwd=exe.parent, env=env, stdout=stream,
                                stderr=subprocess.STDOUT, timeout=300)
    if result.returncode:
        raise RuntimeError(f"Native replay failed, see {log}")
    row = read_run(log, name, timings, bool(baseline))
    text = log.read_text(encoding="utf-8", errors="replace")
    if "VUID-" in text or not (directory / (name + ".png")).is_file():
        raise RuntimeError(f"Invalid replay in {log}")
    if timings and ("[timed-shadow] reuse=0 moving=0 warmup=120 samples=600" not in text or
                    "[shadow-work]" in text or "[shadow-history]" in text):
        raise RuntimeError(f"Unexpected shadow settings in {log}")
    delta = re.search(r"\[capture\] max_channel_delta=(\d+)", text)
    row["max_channel_delta"] = int(delta[1]) if delta else "reference"
    return row


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("executable", type=Path)
    parser.add_argument("compiler", type=Path, help="glslc or a compatible wrapper")
    parser.add_argument("output", type=Path, help="fresh working directory")
    parser.add_argument("--timings", action="store_true", help="three runs of 600 samples per mode")
    parser.add_argument("--gpu", nargs="+", choices=("discrete", "integrated"), default=["discrete", "integrated"])
    parser.add_argument("--scene", nargs="+", choices=(*SCENES, "intersection"), default=[*SCENES, "intersection"])
    args = parser.parse_args()
    if args.timings and "VK_LAYER_KHRONOS_validation" in os.environ.get("VK_INSTANCE_LAYERS", ""):
        parser.error("Run validation separately from timing")
    root = args.output.resolve()
    root.mkdir(parents=True, exist_ok=False)
    programs = stage(args.executable.resolve(strict=True), args.compiler.resolve(strict=True), root)
    with (root / "paired.csv").open("w", newline="", encoding="utf-8") as file:
        writer = None
        for gpu in args.gpu:
            for scene in args.scene:
                baseline = workload = None
                for run in range(1, 4 if args.timings else 2):
                    for mode in (("linear", "summary") if run % 2 else ("summary", "linear")):
                        directory = root / gpu / scene / f"run-{run}" / mode
                        row = capture(programs[mode], directory, gpu, scene, args.timings, baseline)
                        inputs = tuple(row[k] for k in ("device", "lights", "mask_bytes", "faces"))
                        if baseline is None:
                            baseline, workload = directory, inputs
                        if workload != inputs:
                            raise ValueError(f"Different admissions or adapter in {directory}")
                        row.update(mode=mode, run=run)
                        if writer is None:
                            writer = csv.DictWriter(file, fieldnames=row, lineterminator="\n")
                            writer.writeheader()
                        writer.writerow(row)
                        file.flush()
                        print(gpu, scene, mode, run, row["gpu_p95_ms"], row["max_channel_delta"], flush=True)


if __name__ == "__main__":
    main()
