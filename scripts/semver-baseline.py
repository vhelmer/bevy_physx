#!/usr/bin/env python3
"""Select the release baseline and compare Cargo versions for the CI API check."""

import re
import subprocess
import sys
import tomllib
from pathlib import Path


ROOT = Path(__file__).resolve().parent.parent
RELEASE_TAG = re.compile(r"v[0-9]+\.[0-9]+\.[0-9]+")


def git(*args):
    return subprocess.check_output(["git", *args], cwd=ROOT, text=True).strip()


def version(manifest):
    value = tomllib.loads(manifest)["workspace"]["package"]["version"]
    major, minor, patch = re.split(r"[-+]", value, maxsplit=1)[0].split(".")
    return int(major), int(minor), int(patch)


def release_type(baseline, current):
    if current < baseline:
        sys.exit(f"Current version {current} is older than baseline {baseline}")
    if current[0] != baseline[0] or (current[0] == 0 and current[1] != baseline[1]):
        return "major"
    if current[1] != baseline[1]:
        return "minor"
    return "patch"


def main():
    baseline = sys.argv[1] if len(sys.argv) > 1 else ""
    if not baseline:
        tags = git("tag", "--merged", "HEAD", "--sort=-version:refname", "--list", "v*")
        baseline = next(
            (f"refs/tags/{tag}" for tag in tags.splitlines() if RELEASE_TAG.fullmatch(tag)), ""
        )
    if not baseline:
        print("No vX.Y.Z release tag in this history. API comparison skipped.", file=sys.stderr)
        return

    revision = git("rev-parse", "--verify", "--end-of-options", f"{baseline}^{{commit}}")
    baseline_version = version(git("show", f"{revision}:Cargo.toml"))
    current_version = version((ROOT / "Cargo.toml").read_text())
    print(f"revision={revision}")
    print(f"release_type={release_type(baseline_version, current_version)}")


if __name__ == "__main__":
    main()
