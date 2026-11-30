#!/usr/bin/env python3
"""Collect existing UR5e U-stage evidence and a user-recorded demo."""

import argparse
import hashlib
import json
import shutil
import subprocess
import tempfile
from pathlib import Path


JOINTS = (
    "shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
    "wrist_1_joint", "wrist_2_joint", "wrist_3_joint",
)
EVIDENCE_SUFFIXES = {".json", ".csv", ".log", ".yaml", ".txt"}


def joint_positions(snapshot):
    joints = json.loads(snapshot.read_text(encoding="utf-8"))["robot_state"]["joint_state"]
    return dict(zip(joints["name"], joints["position"], strict=True))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("original", type=Path)
    parser.add_argument("replay", type=Path)
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--demo", required=True, type=Path)
    parser.add_argument("--lin-run", type=Path)
    parser.add_argument("--controller-log", type=Path)
    args = parser.parse_args()

    if args.out.exists():
        parser.error(f"Output already exists: {args.out}")
    if not args.demo.is_file() or not args.demo.stat().st_size:
        parser.error(f"Demo recording missing or empty: {args.demo}")
    if args.controller_log is not None and not args.controller_log.is_file():
        parser.error(f"Controller log missing: {args.controller_log}")

    lin = args.lin_run
    if lin is None:
        matches = [p for p in args.original.glob("u08-bin-b-*")
                   if (p / "lin-execution/execution_result.json").is_file()]
        if len(matches) != 1:
            parser.error(f"Specify --lin-run. Found {len(matches)} U08 execution directories.")
        lin = matches[0]

    sections = {
        "u05": (args.original / "u05", "results.csv", args.original / "u05.log"),
        "u06": (args.original / "u06-configured", "results.csv", args.original / "u06-configured.log"),
        "u07": (args.original / "u07", "results.csv", args.original / "u07.log"),
        "u07-exhausted": (args.original / "u07-exhausted", "results.csv", args.original / "u07-exhausted.log"),
        "u07-execution": (args.original / "u07-execution-retry", "execution_result.json",
                          args.original / "u07-execution-retry.log"),
        "u08": (lin / "lin", "results.csv", lin / "lin.log"),
        "u08-execution": (lin / "lin-execution", "execution_result.json", lin / "lin-execution.log"),
        "u09": (args.replay / "u05", "results.csv", args.replay / "replay.log"),
    }
    for directory, required_name, _ in sections.values():
        if not (directory / required_name).is_file():
            parser.error(f"Required evidence missing: {directory / required_name}")

    before = joint_positions(sections["u05"][0] / "initial_scene.json")
    after = joint_positions(sections["u09"][0] / "initial_scene.json")
    differences = {name: abs(before[name] - after[name]) for name in JOINTS}
    largest = max(differences.values())

    duration = "not measured"
    ffprobe = shutil.which("ffprobe")
    if ffprobe:
        result = subprocess.run(
            [ffprobe, "-v", "error", "-show_entries", "format=duration",
             "-of", "default=noprint_wrappers=1:nokey=1", str(args.demo.resolve())],
            capture_output=True, text=True, check=True,
        )
        seconds = float(result.stdout.strip())
        if not 60 <= seconds <= 90:
            parser.error(f"Expected a 60–90 second recording, found {seconds:.1f} seconds.")
        duration = f"{seconds:.3f}"

    args.out.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix=".u-stage-", dir=args.out.parent) as temp:
        staging = Path(temp) / "archive"
        staging.mkdir()
        missing = []
        for stage, (directory, _, terminal_log) in sections.items():
            destination = staging / stage
            destination.mkdir()
            for source in sorted(directory.iterdir()):
                if source.is_file() and source.suffix in EVIDENCE_SUFFIXES:
                    shutil.copy2(source, destination / source.name)
            if terminal_log.is_file():
                shutil.copy2(terminal_log, destination / "terminal.log")
            else:
                missing.append(str(terminal_log))

        planner_log = args.original / "u06_planners_configured.log"
        if planner_log.is_file():
            shutil.copy2(planner_log, staging / "u06" / "planner_registration.log")
        else:
            missing.append(str(planner_log))
        if args.controller_log is not None:
            shutil.copy2(args.controller_log, staging / "u05" / "controller_status.log")

        lines = [f"{name}: {before[name]:.9f} -> {after[name]:.9f}, delta_rad={delta:.9f}"
                 for name, delta in differences.items()]
        lines.extend([f"max_delta_rad={largest:.9f}", f"within_0.01_rad={largest <= 0.01}"])
        (staging / "u09" / "start_comparison.txt").write_text(
            "\n".join(lines) + "\n", encoding="utf-8"
        )
        shutil.copy2(args.demo, staging / f"ur5e_u_stage_demo{args.demo.suffix}")
        notes = [f"video_duration_seconds: {duration}",
                 f"controller_status_log_included: {args.controller_log is not None}"]
        notes.extend(f"missing_terminal_log: {path}" for path in missing)
        (staging / "archive_notes.txt").write_text("\n".join(notes) + "\n", encoding="utf-8")

        manifest = []
        for file in sorted(staging.rglob("*")):
            if file.is_file():
                with file.open("rb") as stream:
                    digest = hashlib.file_digest(stream, "sha256").hexdigest()
                manifest.append(f"{digest}  {file.relative_to(staging).as_posix()}")
        (staging / "MANIFEST.sha256").write_text("\n".join(manifest) + "\n", encoding="utf-8")
        staging.rename(args.out)

    print(f"Archive: {args.out.resolve()}")
    print(f"U09 max_delta_rad={largest:.9f}, within_0.01_rad={largest <= 0.01}")
    print(f"Video duration (s): {duration}")
    for path in missing:
        print(f"Terminal log not found: {path}")


if __name__ == "__main__":
    main()
