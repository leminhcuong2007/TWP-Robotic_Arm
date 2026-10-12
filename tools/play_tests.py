#!/usr/bin/env python
"""Replay the C++ test suite test by test, with a verdict for each.

Tests run in the order listed in CMakeLists.txt. Each test's output is played
back line by line, followed by PASS, FAIL, or BLOCKED. A test that Windows
refuses to start is reported as BLOCKED, not FAIL. The run also writes
build/test_report.html, which opens in any browser.

Run from the project root, after building:
    python tools/play_tests.py                  # Enter before each test
    python tools/play_tests.py --auto           # run everything without pausing
    python tools/play_tests.py --skip-slow      # skip test_obstacle_course (about 3 min)
    python tools/play_tests.py --only convex    # tests whose name contains "convex"
    python tools/play_tests.py --line-delay 0.05
"""
import argparse
import datetime
import html
import pathlib
import re
import subprocess
import sys
import time

ROOT = pathlib.Path(__file__).resolve().parents[1]
SLOW_TESTS = {"test_obstacle_course"}  # matches the "slow" label in CMakeLists.txt
COLORS = {"PASS": "#2e7d32", "FAIL": "#c62828", "BLOCKED": "#ef6c00", "NOT BUILT": "#757575"}


def test_order(cmake_text):
    """Test names, in the order given by set(PUMA_TESTS ...) in CMakeLists.txt."""
    m = re.search(r"set\(PUMA_TESTS(.*?)\)", cmake_text, re.S)
    if not m:
        return []
    names = []
    for line in m.group(1).splitlines():
        line = line.strip()
        if line and not line.startswith("#"):
            names.append(line)
    return names


def find_executable(build_dir, name):
    """Windows builds end in .exe, Linux builds do not."""
    for suffix in (".exe", ""):
        candidate = build_dir / (name + suffix)
        if candidate.is_file():
            return candidate
    return None


def run_test(exe):
    """Run one test program, capturing its output. Returns verdict, lines, code, seconds."""
    start = time.perf_counter()
    try:
        proc = subprocess.run(
            [str(exe)], stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
            text=True, encoding="utf-8", errors="replace", cwd=str(ROOT))
    except OSError as err:
        return "BLOCKED", [f"could not start the program: {err}"], None, 0.0
    elapsed = time.perf_counter() - start
    verdict = "PASS" if proc.returncode == 0 else "FAIL"
    return verdict, proc.stdout.splitlines(), proc.returncode, elapsed


def render_html(results):
    rows, sections = [], []
    for name, verdict, lines, _code, elapsed in results:
        color = COLORS.get(verdict, "#000000")
        rows.append(
            f'<tr><td>{html.escape(name)}</td>'
            f'<td style="color:{color};font-weight:bold">{verdict}</td>'
            f'<td>{elapsed:.2f} s</td></tr>')
        body = html.escape("\n".join(lines))
        sections.append(
            f'<details><summary>{html.escape(name)}: {verdict}</summary>'
            f'<pre>{body}</pre></details>')
    passed = sum(1 for r in results if r[1] == "PASS")
    stamp = datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S")
    return f"""<!doctype html>
<html><head><meta charset="utf-8"><title>PUMA 560 test replay</title>
<style>
body {{ font-family: Segoe UI, Arial, sans-serif; margin: 2em; }}
table {{ border-collapse: collapse; }}
td, th {{ padding: 6px 14px; border-bottom: 1px solid #ddd; text-align: left; }}
pre {{ background: #111; color: #ddd; padding: 1em; overflow-x: auto; }}
</style></head><body>
<h1>PUMA 560 test replay</h1>
<p>{stamp}: {passed} of {len(results)} passed.</p>
<table><tr><th>Test</th><th>Verdict</th><th>Time</th></tr>{''.join(rows)}</table>
<h2>Output</h2>{''.join(sections)}
</body></html>"""


def main():
    ap = argparse.ArgumentParser(description="Replay the PUMA 560 test suite.")
    ap.add_argument("--build", default="build", help="CMake build folder (default: build)")
    ap.add_argument("--auto", action="store_true", help="do not pause between tests")
    ap.add_argument("--skip-slow", action="store_true", help="skip the slow boss test")
    ap.add_argument("--only", help="run only tests whose name contains this text")
    ap.add_argument("--line-delay", type=float, default=0.02,
                    help="seconds between replayed output lines (default 0.02)")
    args = ap.parse_args()

    build_dir = (ROOT / args.build).resolve()
    names = test_order((ROOT / "CMakeLists.txt").read_text(encoding="utf-8"))
    if not names:
        print("No set(PUMA_TESTS ...) list found in CMakeLists.txt.")
        return 2
    if args.only:
        names = [n for n in names if args.only in n]
    if args.skip_slow:
        names = [n for n in names if n not in SLOW_TESTS]
    if not names:
        print("No tests selected.")
        return 2

    print(f"Replaying {len(names)} tests from {build_dir}")
    if not args.auto:
        print("Enter = play the next test, q = quit.")
    print()

    results = []
    for i, name in enumerate(names, start=1):
        if not args.auto:
            answer = input(f"[{i}/{len(names)}] next: {name} > ").strip().lower()
            if answer == "q":
                break
        print(f"=== [{i}/{len(names)}] {name} ===", flush=True)

        exe = find_executable(build_dir, name)
        if exe is None:
            verdict, lines, code, elapsed = (
                "NOT BUILT", [f"no executable named {name} in {build_dir}"], None, 0.0)
        else:
            print("   running...", flush=True)
            verdict, lines, code, elapsed = run_test(exe)

        for line in lines:  # play the captured output back, line by line
            print("   " + line, flush=True)
            if args.line_delay > 0:
                time.sleep(args.line_delay)
        print(f"--> {verdict}  ({elapsed:.2f} s)\n", flush=True)
        results.append((name, verdict, lines, code, elapsed))

    if not results:
        return 0

    print("==== summary ====")
    for name, verdict, *_ in results:
        print(f"{verdict:10} {name}")
    counts = {}
    for _name, verdict, *_ in results:
        counts[verdict] = counts.get(verdict, 0) + 1
    print("  ".join(f"{k}: {v}" for k, v in sorted(counts.items())))

    report = build_dir / "test_report.html"
    report.parent.mkdir(parents=True, exist_ok=True)
    report.write_text(render_html(results), encoding="utf-8")
    print(f"report written to {report}")
    return 1 if counts.get("FAIL") else 0


if __name__ == "__main__":
    sys.exit(main())
