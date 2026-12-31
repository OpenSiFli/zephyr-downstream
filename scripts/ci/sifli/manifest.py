#!/usr/bin/env python3
# SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
# SPDX-License-Identifier: Apache-2.0

"""Validate the west manifest and confirm changed GitHub revisions exist."""

from __future__ import annotations

import json
import os
import re
import sys
import urllib.error
import urllib.request
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from urllib.parse import urlparse

from west.manifest import ImportFlag, Manifest

REVISION_RE = re.compile(r"[0-9a-fA-F]{40}")
GITHUB_REPO_RE = re.compile(r"^/([\w-]+)/([\w.-]+?)(?:\.git)?/?$")


def projects(path: Path) -> dict[str, tuple[str, str]]:
    """Resolve self imports with west, without downloading any project imports."""
    manifest = Manifest.from_file(path, import_flags=ImportFlag.IGNORE_PROJECTS)
    # The first entry represents the manifest repository itself.
    return {project.name: (project.url, project.revision) for project in manifest.projects[1:]}


class RejectRedirects(urllib.request.HTTPRedirectHandler):
    """Keep the repository token on the original GitHub API endpoint."""

    def redirect_request(self, req, fp, code, msg, headers, newurl):
        return None


def revision_exists(owner: str, repository: str, revision: str, token: str) -> bool:
    """Check a public GitHub repository for a commit with this revision."""
    endpoint = f"https://api.github.com/repos/{owner}/{repository}/commits/{revision}"
    headers = {
        "Accept": "application/vnd.github+json",
        "X-GitHub-Api-Version": "2022-11-28",
    }
    if token:
        headers["Authorization"] = f"Bearer {token}"
    request = urllib.request.Request(endpoint, headers=headers)
    try:
        with urllib.request.build_opener(RejectRedirects).open(request, timeout=15) as response:
            commit = json.load(response)
    except urllib.error.HTTPError as error:
        if error.code in {404, 422}:
            return False
        raise RuntimeError(f"GitHub returned HTTP {error.code} for {owner}/{repository}") from error
    return commit.get("sha", "").lower() == revision.lower()


def main() -> int:
    """Validate manifest syntax and changed GitHub project revisions."""
    base = projects(Path(sys.argv[1]))
    head = projects(Path("west.yml"))
    token = os.environ.get("GITHUB_TOKEN", "")
    checks = []
    for name, (url, revision) in head.items():
        if base.get(name) == (url, revision):
            continue
        if not REVISION_RE.fullmatch(revision):
            raise ValueError(f"{name} revision must be a full SHA")
        parsed = urlparse(url)
        if parsed.hostname not in {"github.com", "www.github.com"}:
            print(f"Skipping non-GitHub project {name}")
            continue
        remote = GITHUB_REPO_RE.fullmatch(parsed.path)
        if not remote:
            raise ValueError(f"Invalid GitHub project URL for {name}")
        checks.append((name, remote.groups(), revision))

    with ThreadPoolExecutor(max_workers=8) as executor:
        results = executor.map(lambda item: revision_exists(*item[1], item[2], token), checks)
        for (name, remote, revision), exists in zip(checks, results, strict=True):
            if not exists:
                raise ValueError(
                    f"{name} revision {revision} was not found "
                    f"in github.com/{remote[0]}/{remote[1]}"
                )
            print(f"{name}: revision {revision} exists")

    print(f"Resolved {len(head)} projects and checked {len(checks)} changed GitHub revisions")
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (OSError, RuntimeError, ValueError) as error:
        print(f"manifest validation failed: {error}", file=sys.stderr)
        sys.exit(1)
