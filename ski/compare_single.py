"""Run from the repository root with python3 ski/compare_single.py."""
import csv
import io
import subprocess
from pathlib import Path


def run(mode, script, drag=0):
    proc = subprocess.run(["target/release/examples/single", mode, script, "8", "6", str(drag)],
                          text=True, capture_output=True)
    if proc.returncode and not (mode == "free" and script == "release" and "rolled over" in proc.stderr):
        raise RuntimeError(proc.stderr)
    (out / f"{mode}-{script}-{drag}.csv").write_text(proc.stdout)
    rows = [{k: float(v) for k, v in row.items()} for row in csv.DictReader(io.StringIO(proc.stdout))]
    end = rows[-1]
    peak = max(abs(r["roll_Nm"]) for r in rows)
    lost = sum(r["load_N"] == 0 for r in rows)
    if script == "release":
        result = f'edge at 100 ms {rows[49]["edge_deg"]:.2f} deg, final {end["edge_deg"]:.2f} deg'
    elif script == "linked":
        errors = [abs(r["edge_deg"] - r["target_deg"]) for i, r in enumerate(rows)
                  if 150 <= i < 4150 and (i - 150) % 400 >= 200]
        result = f'max settled error {max(errors):.2f} deg, final slip {end["slip_deg"]:.2f} deg'
    elif script == "pivot":
        stop = next((r["t"] for r in rows if r["speed"] < 0.5), None)
        result = f'slip before edging {rows[549]["slip_deg"]:.2f} deg, below 0.5 m/s at {stop} s'
    else:
        result = f'final slip {end["slip_deg"]:.2f} deg'
    print(f'{mode:6} {script:7} drag {drag}  t {end["t"]:.3f}  peak {peak:6.2f} Nm  '
          f'zero load {lost:2} steps  {result}', flush=True)


if __name__ == "__main__":
    subprocess.run(["cargo", "build", "--release", "-p", "edge-ski", "--example", "single"], check=True)
    out = Path("target/single")
    out.mkdir(exist_ok=True)
    run("free", "release")
    for control in ["direct", "pads"]:
        for scenario in ["release", "linked", "pivot", "turns"]:
            run(control, scenario)
        run(control, "turns", 3)
