#!/usr/bin/env python3
# Copyright (c) 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0

"""Run the SiFli LCD scenarios through a trusted SDK checkout and lab agent."""

import argparse
import base64
import logging
import os
import re
import signal
import sys
import time
import xml.etree.ElementTree as ET
from contextlib import closing, contextmanager
from pathlib import Path

# Put the SDK package ahead of this similarly named script on sys.path.
sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(os.environ["SIFLI_SDK"]) / "tools"))
from lab.runner import agent_client, firmware
from lab.runner.errors import LabAgentError
from lab.runner.fixtures import testbeds_from_descriptions
from lab_firmware import TARGETS, package

HELLO = "sample.basic.helloworld"
SCENARIOS = (HELLO, "kernel.common", "drivers.entropy")
QUEUE_TIMEOUT = 300
CONSOLE_TIMEOUT = 120


def release(client, group, holder, device):
    logging.info("Releasing group=%s holder=%s device=%s", group, holder, device)
    for _ in range(3):
        try:
            released = client.release(group, holder)
            if device in released:
                return
            # A previous release may have succeeded despite a lost response.
            for bed in client.testbeds():
                if bed["id"] == device and bed.get("holder") != holder:
                    return
        except LabAgentError as exc:
            logging.warning("Release failed: %s", exc)
        time.sleep(1)
    raise RuntimeError(f"Verify release manually: group={group} holder={holder} device={device}")


@contextmanager
def reserve(client, platform, holder):
    health = client.health()
    agent_client.check_protocol(health)
    if health.get("runner") == "transit_scheduler":
        raise RuntimeError("Configure the SDK lab agent URL. Transit uses a different lease API.")
    beds = testbeds_from_descriptions(client.testbeds())
    candidates = {bed.id: bed for bed in beds if bed.supports_platform(platform)}
    if not candidates:
        raise RuntimeError(f"No testbed for {platform}")
    if any(bed.raw.get("holder") == holder for bed in beds):
        raise RuntimeError(f"Holder already in use: {holder}")

    roles = [{"role": "dut", "platform": platform, "fixtures": []}]
    deadline = time.monotonic() + QUEUE_TIMEOUT
    group = device = None
    logging.info(
        "Requesting platform=%s holder=%s candidates=%s", platform, holder, list(candidates)
    )
    try:
        while True:
            try:
                allocation = client.allocate(roles, holder=holder)
                break
            except LabAgentError as exc:
                if exc.status != 409 or time.monotonic() >= deadline:
                    raise
                logging.info("Waiting for %s", platform)
                time.sleep(5)

        group = agent_client.require_group(allocation)
        entry = agent_client.require_duts(allocation, ["dut"])["dut"]
        device = entry["testbed"]
        logging.info(
            "Allocated group=%s device=%s revision=%s", group, device, allocation["revision"]
        )
        if allocation.get("holder") != holder or entry.get("platform") != platform:
            raise RuntimeError("Agent returned a different holder or platform")
        if device not in candidates or entry.get("reset") not in {
            "auto",
            "jlink",
            "sftool",
            "switch",
        }:
            raise RuntimeError(f"Unexpected device or unsupported reset method: {device}")
        console = candidates[device].console
        if not console or console.baud != 1_000_000:
            raise RuntimeError(f"{device}: expected a 1000000 baud console")
        yield entry
    finally:
        if group:
            release(client, group, holder, device or group)
        else:
            # A lost allocation response can still leave a single DUT claimed.
            # Protocol 4 accepts the full testbed ID as its single-DUT group.
            for bed in client.testbeds():
                if bed.get("holder") == holder and bed["id"] in candidates:
                    release(client, bed["id"], holder, bed["id"])


def verify_ztest(scenario, output):
    # Match tc_util.h's actual case results and ztest.c's final suite counts.
    # printk may skip under CONFIG_LOG_PRINTK and constructor is conditional.
    if scenario == "kernel.common":
        required = {
            "atomic",
            "bitarray",
            "boot_delay",
            "byteorder",
            "clock",
            "common",
            "common_1cpu",
            "common_errno",
            "irq_offload",
            "multilib",
            "pow2",
        }
        case = "test_version"
    else:
        required = {"entropy_api"}
        case = "test_entropy_get_entropy"
    passed = set(
        re.findall(r"^SUITE PASS - 100\.00% \[(\w+)\]: pass = [1-9]\d*, fail = 0,", output, re.M)
    )
    if missing := required - passed:
        raise RuntimeError(f"Missing passing ztest suites: {sorted(missing)}")
    if not re.search(rf"^ PASS - {case} in \d+\.\d+ seconds$", output, re.M):
        raise RuntimeError(f"Missing passing ztest case: {case}")


def capture(console, log, board, scenario, banner):
    deadline = time.monotonic() + CONSOLE_TIMEOUT
    output = ""
    while time.monotonic() < deadline:
        cursor = console.cursor
        chunk = console.read(timeout=1, request_timeout=10)
        log.write(chunk)
        if console.cursor != cursor + len(chunk) or console.cursor > 1024 * 1024:
            raise RuntimeError("Lost or excessive console output")
        output += chunk.replace("\r", "")
        if "\n" not in chunk:
            continue
        lines = output[: output.rfind("\n")]
        if re.search(r"^PROJECT EXECUTION FAILED|^ FAIL - |^SUITE FAIL |FATAL ERROR", lines, re.M):
            raise RuntimeError("Firmware reported a failure")
        if scenario == HELLO:
            done = f"Hello World! {board}/{TARGETS[board].soc}"
        else:
            done = "PROJECT EXECUTION SUCCESSFUL"
        if done not in lines.splitlines():
            continue
        prefix = f"*** {banner} "
        before, _, _ = lines.partition(done)
        if not any(
            line.startswith(prefix) and line.endswith(" ***") for line in before.splitlines()
        ):
            raise RuntimeError(f"Missing boot banner: {banner}")
        if scenario != HELLO:
            verify_ztest(scenario, before.split(prefix)[-1])
        return
    raise TimeoutError(f"Timed out waiting for {scenario} on {board}")


def run_scenario(client, entry, args, scenario, banner, payload):
    device = entry["testbed"]
    platform = TARGETS[args.board].platform
    token = firmware.digest(payload)
    logging.info("Uploading %s sha256=%s", scenario, token)
    uploaded = client.upload_firmware(device, payload)
    if uploaded.get("token") != token or uploaded.get("platform") != platform:
        raise RuntimeError("Firmware upload identity mismatch")

    # In auto mode the download itself boots the DUT. CONFIG_BOOT_DELAY gives
    # the agent time to reopen the shared UART, with a fresh cursor at zero.
    auto = entry["reset"] == "auto"
    result = client.prepare(device, firmware=token, reset=auto, board=platform)
    if result.get("prepared") is not True or result["program"]["token"] != token:
        raise RuntimeError("Firmware preparation failed or flashed a different package")
    with closing(client.console_for(device)) as console:
        console.open()
        if not auto:
            console.skip_to_end()
            if client.reset(device).get("reset") is not True:
                raise RuntimeError("Device did not reset")
        if flash_log := result.get("flash_log"):
            data = base64.b64decode(flash_log["data"], validate=True)
            (args.output / f"{scenario}.flash.log").write_bytes(data)
        with (args.output / f"{scenario}.log").open("w", encoding="utf-8") as log:
            capture(console, log, args.board, scenario, banner)


def run(args):
    suite = ET.Element("testsuite", name=args.board, tests=str(len(SCENARIOS)))
    cases = {
        name: ET.SubElement(suite, "testcase", classname=args.board, name=name)
        for name in SCENARIOS
    }
    pending = set(SCENARIOS)
    current = HELLO
    logging.info("Board=%s source=%s holder=%s", args.board, args.sha, args.holder)
    try:
        packages = {}
        for current in SCENARIOS:
            banner = f"SiFli {args.board} {current} {args.sha}"
            packages[current] = (banner, package(args.images / current, args.board, banner))
        current = HELLO
        client = agent_client.LabAgentClient(args.agent)
        with reserve(client, TARGETS[args.board].platform, args.holder) as entry:
            for current in SCENARIOS:
                run_scenario(client, entry, args, current, *packages[current])
                pending.remove(current)
                logging.info("PASS %s", current)
    except (Exception, KeyboardInterrupt) as exc:
        if not pending:
            current = "release"
            cases[current] = ET.SubElement(suite, "testcase", classname=args.board, name=current)
            suite.set("tests", str(len(cases)))
        pending.discard(current)
        logging.exception("%s failed", current)
        ET.SubElement(cases[current], "failure", message=ascii(exc))
        raise SystemExit(f"{args.board}: failed during {current}, see device.log") from exc
    finally:
        for name in pending:
            ET.SubElement(cases[name], "skipped")
        suite.set("skipped", str(len(pending)))
        suite.set("failures", str(len(suite.findall("testcase/failure"))))
        ET.ElementTree(suite).write(
            args.output / "junit.xml", encoding="utf-8", xml_declaration=True
        )


def cancel(signum, frame):
    raise KeyboardInterrupt(f"Cancelled by signal {signum}")


def main():
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("--board", required=True, choices=TARGETS)
    parser.add_argument(
        "--images", type=Path, required=True, help="Board directory of scenario HEX pairs"
    )
    parser.add_argument("--output", type=Path, required=True, help="Log and JUnit directory")
    parser.add_argument("--sha", required=True, help="Full source commit in the boot banners")
    parser.add_argument("--holder", required=True, help="Unique job and attempt identifier")
    parser.add_argument("--agent", required=True, help="Trusted SDK Lab Agent URL")
    args = parser.parse_args()
    if not re.fullmatch(r"[a-f0-9]{40}", args.sha) or not args.holder.strip():
        parser.error("A full SHA and a nonempty holder are required")
    args.output.mkdir(parents=True, exist_ok=True)
    logging.basicConfig(filename=args.output / "device.log", level=logging.INFO, encoding="utf-8")
    signal.signal(signal.SIGTERM, cancel)
    run(args)


if __name__ == "__main__":
    main()
