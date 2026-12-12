#!/usr/bin/env python3
"""
run_all.py - One-command three-track independent verification.

Runs the precision, business and performance tracks as separate Python
processes (independent interpreters / RSS measurements), collects their JSON
reports, aggregates data/full_report.json and prints a final verdict.

Exit code is 0 only when every track passes every gate.
"""
from __future__ import annotations

import json
import os
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
PYDIR = ROOT / "python"
DATA = ROOT / "data"

TRACKS = [
    ("precision", PYDIR / "verify_precision.py", "precision_report.json"),
    ("business", PYDIR / "verify_business.py", "business_report.json"),
    ("performance", PYDIR / "bench_perf.py", "perf_report.json"),
]


def run_track(name: str, script: Path) -> tuple[int, dict | None, float]:
    env = dict(os.environ)
    env["PYTHONPATH"] = str(PYDIR) + (os.pathsep + env["PYTHONPATH"] if env.get("PYTHONPATH") else "")
    env.setdefault("OMP_NUM_THREADS", "1")
    print(f"\n########## TRACK {name}: {script.name} ##########", flush=True)
    t0 = time.perf_counter()
    proc = subprocess.run([sys.executable, str(script)], cwd=str(ROOT), env=env)
    elapsed = time.perf_counter() - t0
    report_path = DATA / {
        "precision": "precision_report.json",
        "business": "business_report.json",
        "performance": "perf_report.json",
    }[name]
    report = None
    if report_path.exists():
        report = json.loads(report_path.read_text())
    return proc.returncode, report, elapsed


def main() -> int:
    DATA.mkdir(parents=True, exist_ok=True)
    # Make sure the compiled library exists (build.sh normally does this).
    lib = ROOT / "build" / "libwengine.so"
    if not lib.exists():
        print("[run_all] build/libwengine.so missing -> running build.sh")
        subprocess.run(["bash", str(ROOT / "build.sh")], check=True, cwd=str(ROOT))

    summary = {"started": time.strftime("%Y-%m-%dT%H:%M:%S"), "tracks": {}}
    overall = True
    for name, script, _report_file in TRACKS:
        rc, report, elapsed = run_track(name, script)
        passed = (rc == 0) and bool(report and report.get("all_pass"))
        overall &= passed
        summary["tracks"][name] = {
            "returncode": rc, "all_pass": bool(report and report.get("all_pass")),
            "elapsed_s": round(elapsed, 2),
            "report": str((DATA / f"{name}_report.json") if name != "performance"
                          else (DATA / "perf_report.json")),
        }
        print(f"\n[run_all] track '{name}' -> {'PASS' if passed else 'FAIL'} "
              f"({elapsed:.1f}s, rc={rc})")

    summary["overall_pass"] = overall
    summary["finished"] = time.strftime("%Y-%m-%dT%H:%M:%S")
    (DATA / "full_report.json").write_text(
        json.dumps(summary, ensure_ascii=False, indent=2))

    print("\n" + "=" * 72)
    print("FINAL VERDICT")
    for name, info in summary["tracks"].items():
        print(f"  {name:<12} {'PASS' if info['all_pass'] else 'FAIL'}  "
              f"({info['elapsed_s']}s)")
    print("=" * 72)
    print("OVERALL:", "PASS" if overall else "FAIL")
    print(f"aggregate report: {DATA / 'full_report.json'}")
    return 0 if overall else 1


if __name__ == "__main__":
    raise SystemExit(main())
