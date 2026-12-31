#!/usr/bin/env python3
# Copyright (c) 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0

"""Build required SiFli scenarios from the Zephyr repository root."""

import argparse
import json
import os
import re
import shutil
import subprocess
import sys
from pathlib import Path

SCENARIOS = {
    "sample.basic.helloworld": "samples/hello_world",
    "kernel.common": "tests/kernel/common",
    "drivers.entropy": "tests/drivers/entropy/api",
}


def boards():
    output = subprocess.check_output(["west", "boards", "-f", "{vendor} {name}"], text=True)
    found = {line.split()[1] for line in output.splitlines() if line.startswith("sifli ")}
    defined = {p.parent.name for p in Path("boards/sifli").glob("*/board.yml")}
    if not found or found != defined:
        sys.exit(f"Inconsistent SiFli boards: west={sorted(found)}, definitions={sorted(defined)}")
    return sorted(found)


def verify_build(out, board, scenario):
    suites = json.loads((out / "twister.json").read_text(encoding="utf-8"))["testsuites"]
    if len(suites) != 1:
        raise ValueError(f"Expected a single build, got {len(suites)}")
    suite = suites[0]
    if suite["platform"].split("/")[0] != board or suite["name"] != scenario:
        raise ValueError(f"Unexpected result for {suite['platform']}/{suite['name']}")
    # Build-only runs report 'not run', including cases with no execution device.
    if suite["status"] != "not run" or suite["runnable"] or suite.get("reason"):
        raise ValueError(f"Unexpected status {suite['status']}: {suite.get('reason')}")
    if not any(case.get("reason") == "Test was built only" for case in suite["testcases"]):
        raise ValueError("Missing build-only testcase results")
    (app,) = out.rglob("zephyr.hex")
    if not app.stat().st_size:
        raise ValueError("Empty application image")
    return app


def build(board, scenario, sha):
    out = Path("build-ci") / board / scenario
    args = [
        sys.executable,
        "scripts/twister",
        "-T",
        SCENARIOS[scenario],
        "-s",
        scenario,
        "-p",
        board,
        "--build-only",
        "--inline-logs",
        "--no-detailed-test-id",
        "--outdir",
        str(out),
        "-j",
        "4",
    ]
    if sha:
        # The lab agent reopens the UART after an automatic reset.
        conf = out.with_suffix(".hil.conf").resolve()
        conf.parent.mkdir(parents=True, exist_ok=True)
        conf.write_text(
            f'CONFIG_BOOT_BANNER=y\nCONFIG_BOOT_BANNER_STRING="SiFli {board} {scenario} {sha}"\n'
            'CONFIG_BOOT_DELAY=2000\n',
            encoding="utf-8",
        )
        args.extend(["-x", f"EXTRA_CONF_FILE={conf}"])
    subprocess.run(args, check=True)
    app = verify_build(out, board, scenario)
    if sha:
        (ftab,) = app.parent.glob("*_ftab.hex")
        images = Path("lab-images") / board / scenario
        images.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(app, images / app.name)
        shutil.copyfile(ftab, images / ftab.name)


def main():
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument(
        "--hil-sha", type=str, help="Build LCD images with a source-specific banner"
    )
    args = parser.parse_args()
    targets = boards()
    if args.hil_sha is not None:
        if not re.fullmatch(r"[0-9a-f]{40}", args.hil_sha):
            parser.error("Expected a full source SHA")
        targets = ["sf32lb52_devkit_lcd", "sf32lb57_devkit_lcd_n16r16"]
    summary = ["| Board | Scenario | Build |", "| --- | --- | --- |"]
    failed = False
    for board in targets:
        for scenario in SCENARIOS:
            print(f"::group::{board} / {scenario}", flush=True)
            try:
                build(board, scenario, args.hil_sha)
                result = "Passed"
            except (subprocess.CalledProcessError, OSError, KeyError, ValueError) as exc:
                failed = True
                result = "Failed"
                print(f"::error::{board} / {scenario}: {exc}", flush=True)
            print("::endgroup::", flush=True)
            summary.append(f"| {board} | {scenario} | {result} |")
    report = "\n".join(summary) + "\n"
    print(report)
    if path := os.environ.get("GITHUB_STEP_SUMMARY"):
        with open(path, "a", encoding="utf-8") as stream:
            stream.write(report)
    return int(failed)


if __name__ == "__main__":
    sys.exit(main())
