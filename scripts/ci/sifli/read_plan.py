#!/usr/bin/env python3
# Copyright (c) 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0

"""Validate test_plan_v2 output before scheduling hosted Twister jobs."""

import json
import os
import re
from pathlib import Path


def main():
    summary = Path(".testplan").read_text(encoding="utf-8")
    match = re.fullmatch(
        r"TWISTER_TESTS=(\d+)\nTWISTER_NODES=(\d+)\nTWISTER_FULL=(True|False)\n?", summary
    )
    if not match:
        raise ValueError("Invalid Twister plan summary")
    count, nodes = map(int, match.groups()[:2])
    full = match[3] == "True"
    if bool(count) != bool(nodes) or nodes > count:
        raise ValueError("Inconsistent Twister suite and builder counts")
    if count:
        suites = json.loads(Path("testplan.json").read_text(encoding="utf-8"))["testsuites"]
        if not isinstance(suites, list) or len(suites) != count:
            raise ValueError(f"Expected {count} suites in testplan.json")

    # Unclassified files can request full integration alongside a partial plan.
    jobs = []
    messages = []
    if full:
        jobs.extend(shards("integration", 30))
        messages.append("Twister requested full integration and module tests.")
    if count:
        nodes = min(nodes, 200)
        jobs.extend(shards("targeted", nodes))
        messages.append(f"Twister selected {count} targeted suites for {nodes} builders.")
    message = " ".join(messages) or "Twister selected no tests for the changed files."
    print(message)
    with open(os.environ["GITHUB_STEP_SUMMARY"], "a", encoding="utf-8") as stream:
        print(message, file=stream)
    with open(os.environ["GITHUB_OUTPUT"], "a", encoding="utf-8") as stream:
        print(f"subset={json.dumps(jobs)}", file=stream)
        print(f"targeted={str(bool(count)).lower()}", file=stream)


def shards(mode, total):
    return [{"mode": mode, "index": i, "total": total} for i in range(1, total + 1)]


if __name__ == "__main__":
    main()
