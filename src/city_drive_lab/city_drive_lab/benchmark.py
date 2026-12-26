"""Run isolated headless missions and summarize recorded results (Linux)."""
import argparse
import csv
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import re
import signal
import socket
import statistics
import subprocess
import time
from xml.sax.saxutils import escape


def summarize(records):
    groups = {}
    for record in records:
        groups.setdefault(record["scenario"], []).append(record)
    result = {}
    for name, runs in groups.items():
        successful = [r for r in runs if r["reached"]]
        result[name] = {
            "runs": len(runs), "successes": len(successful),
            "success_rate": len(successful)/len(runs),
            "mean_duration_s": statistics.mean(r["duration_s"] for r in successful) if successful else None,
            "mean_rmse_m": statistics.mean(r["rmse_m"] for r in successful) if successful else None,
        }
    return result


def stop_process(process):
    if process.poll() is None:
        process.send_signal(signal.SIGINT)
        try:
            process.wait(timeout=8)
        except subprocess.TimeoutExpired:
            pass
    # Clean up any remaining descendants in the session started for this run.
    for sig, wait in ((signal.SIGTERM, 2), (signal.SIGKILL, 1)):
        try:
            os.killpg(process.pid, sig)
        except ProcessLookupError:
            return
        time.sleep(wait)


def run_mission(scenario, folder, env, timeout, speed, lookahead):
    results = folder / "results"
    results.mkdir(parents=True)
    command = [
        "ros2", "launch", "city_drive_lab", "city.launch.py",
        "gui:=false", "rviz:=false", "visualize:=false", "auto_goal:=true",
        f"goal_x:={scenario['goal'][0]}", f"goal_y:={scenario['goal'][1]}",
        f"speed:={speed}", f"lookahead:={lookahead}", f"output_dir:={results.resolve()}",
    ]
    record = {"scenario": scenario["name"], "reached": False, "reason": "wall_timeout",
              "duration_s": None, "rmse_m": None, "max_error_m": None}
    with (folder / "launch.log").open("w", encoding="utf8") as log:
        process = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT,
                                   env=env, start_new_session=True)
        deadline = time.monotonic() + timeout
        try:
            while time.monotonic() < deadline:
                for report in results.glob("*.json"):
                    try:
                        data = json.loads(report.read_text(encoding="utf8"))
                    except (OSError, json.JSONDecodeError):
                        continue
                    record.update({k: data.get(k) for k in
                                   ("reached","reason","duration_s","rmse_m","max_error_m")})
                    return record
                with (folder / "launch.log").open("rb") as recent:
                    recent.seek(0, os.SEEK_END)
                    recent.seek(max(0, recent.tell()-8192))
                    log_tail = recent.read().decode("utf8", errors="replace")
                if "Planning failed:" in log_tail:
                    record["reason"] = "planning_failed"
                    return record
                if process.poll() is not None:
                    record["reason"] = "launch_exited_" + str(process.returncode)
                    return record
                time.sleep(0.5)
        finally:
            stop_process(process)
    return record


def write_report(output, records):
    summary = summarize(records)
    (output / "report.json").write_text(json.dumps({"summary": summary, "runs": records}, indent=2),
                                        encoding="utf8")
    with (output / "runs.csv").open("w", newline="", encoding="utf8") as file:
        writer = csv.DictWriter(file, fieldnames=["scenario","reached","reason","duration_s","rmse_m","max_error_m"])
        writer.writeheader()
        writer.writerows(records)
    lines = ["# Navigation benchmark", "", "| Scenario | Success | Mean time (s) | Mean RMSE (m) |",
             "|---|---:|---:|---:|"]
    fmt = lambda v: "—" if v is None else f"{v:.3f}"
    for name, s in summary.items():
        lines.append(f"| {name} | {s['successes']}/{s['runs']} | {fmt(s['mean_duration_s'])} | {fmt(s['mean_rmse_m'])} |")
    lines += ["", "Means include successful runs only. See runs.csv for failures and launch logs."]
    (output / "report.md").write_text("\n".join(lines)+"\n", encoding="utf8")
    height = 65 + 38*len(summary)
    peak = max((s["mean_rmse_m"] or 0 for s in summary.values()), default=0) or 1
    svg = [f'<svg xmlns="http://www.w3.org/2000/svg" width="720" height="{height}" viewBox="0 0 720 {height}">',
           '<rect width="100%" height="100%" fill="#f8fafc"/>',
           '<g font-family="Arial,sans-serif" font-size="14" fill="#334155">',
           '<text x="20" y="28" font-size="20">Mean path RMSE (successful runs)</text>']
    for i, (name, s) in enumerate(summary.items()):
        y = 44+i*38
        value = s["mean_rmse_m"]
        width = 360*(value or 0)/peak
        svg += [f'<text x="20" y="{y+16}">{escape(name)}</text>',
                f'<rect x="190" y="{y}" width="{width:.1f}" height="22" fill="#2563eb" rx="3"/>',
                f'<text x="{200+width:.1f}" y="{y+16}">{fmt(value)} m</text>']
    svg.append("</g></svg>")
    (output / "rmse.svg").write_text("".join(svg), encoding="utf8")


def main():
    from ament_index_python.packages import get_package_share_directory
    default = Path(get_package_share_directory("city_drive_lab")) / "config/scenarios.json"
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scenarios", type=Path, default=default)
    parser.add_argument("--only", help="Run one named scenario")
    parser.add_argument("--repeat", type=int, default=1)
    parser.add_argument("--speed", type=float, default=2.0)
    parser.add_argument("--lookahead", type=float, default=2.5)
    parser.add_argument("--timeout", type=float, default=240, help="Wall seconds per run")
    parser.add_argument("--domain", type=int, default=82)
    parser.add_argument("--gazebo-port", type=int, default=11382)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    scenarios = json.loads(args.scenarios.read_text(encoding="utf8"))
    if args.only:
        scenarios = [s for s in scenarios if s["name"] == args.only]
    names = [s["name"] for s in scenarios]
    if (not names or len(set(names)) != len(names)
            or any(not re.fullmatch(r"[a-zA-Z0-9_-]+", n) for n in names)
            or args.repeat < 1 or args.timeout <= 0 or not 0 < args.speed <= 3
            or args.lookahead <= 0 or not 0 <= args.domain <= 232
            or not 1024 <= args.gazebo_port <= 65535):
        parser.error("Invalid scenarios or benchmark parameters")
    with socket.socket() as sock:
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        sock.bind(("127.0.0.1", args.gazebo_port))
    env = os.environ.copy()
    env["ROS_DOMAIN_ID"] = str(args.domain)
    env["GAZEBO_MASTER_URI"] = f"http://127.0.0.1:{args.gazebo_port}"
    stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S%fZ")
    output = (args.output or Path.home() / "city_drive_benchmarks" / stamp).expanduser().resolve()
    output.mkdir(parents=True, exist_ok=False)
    (output / "config.json").write_text(json.dumps({
        "scenarios": scenarios, "repeat": args.repeat, "speed": args.speed,
        "lookahead": args.lookahead, "wall_timeout_s": args.timeout,
        "ros_domain_id": args.domain, "gazebo_port": args.gazebo_port
    }, indent=2), encoding="utf8")
    records = []
    print(f"Writing benchmark to {output}", flush=True)
    for scenario in scenarios:
        for i in range(args.repeat):
            folder = output / f"{scenario['name']}_{i+1}"
            folder.mkdir()
            print(f"Running {folder.name}", flush=True)
            records.append(run_mission(scenario, folder, env, args.timeout, args.speed, args.lookahead))
            write_report(output, records)
            print(records[-1], flush=True)
    print(f"Report: {output / 'report.md'}", flush=True)
    return 0 if all(r["reached"] for r in records) else 1


if __name__ == "__main__":
    raise SystemExit(main())
