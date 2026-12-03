# release_prepare.py for teknic_motor_controller
#
# SPDX-FileCopyrightText: Copyright (c) 2025-2026, Jared W. Cook
# SPDX-License-Identifier: GPL-3.0-or-later

"""Prepare a reviewed version patch without modifying the repository."""

import argparse
import difflib
import json
import subprocess
import sys
import tempfile
import tomllib
from pathlib import Path
from typing import Any

from release_plan import (
    committed_adapter,
    git,
    parse_version,
    release_plan,
    verify_version_fields,
)


def source(root: Path, head: str, path: str) -> str:
    """Read exact committed regular file bytes, retaining final newlines."""
    entry = git(root, "ls-tree", head, "--", path)
    if not entry.startswith(("100644 ", "100755 ")):
        raise ValueError(f"Not a regular tracked file: {path}")
    return subprocess.check_output(
        ["git", "-C", str(root), "show", f"{head}:{path}"], text=True
    )


def prepared_patch(root: Path, plan: dict[str, Any], directory: Path) -> str:
    """Run the declared bump tool in an isolated directory and verify output."""
    head = plan["target_commit"]
    old = plan["current_version"]
    new = plan["proposed_version"]
    if not plan["version_change_required"]:
        return ""
    if parse_version(new) <= parse_version(old):
        raise ValueError("Version must increase")
    config = tomllib.loads(source(root, head, "pyproject.toml"))["tool"]["bumpversion"]
    if config["current_version"] != old or config.get("commit") or config.get("tag"):
        raise ValueError("Unsafe or inconsistent bump configuration")
    allowed = {field.split(":", 1)[0] for field in plan["version_files"]}
    files = config["files"]
    names = [item["filename"] for item in files]
    if (
        set(names) != allowed
        or len(set(names)) != len(names)
        or any("glob" in item for item in files)
    ):
        raise ValueError(
            "Bump configuration must cover exactly the supported version files"
        )
    before = {name: source(root, head, name) for name in sorted(allowed)}
    for name, text in before.items():
        path = directory / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(text)
    subprocess.run(
        [
            sys.executable,
            "-m",
            "bumpversion",
            "bump",
            "--config-file",
            "pyproject.toml",
            "--no-commit",
            "--no-tag",
            "--no-push-tag",
            "--no-ignore-missing-files",
            "--no-ignore-missing-version",
            "--new-version",
            new,
            "patch",
        ],
        cwd=directory,
        check=True,
        stdin=subprocess.DEVNULL,
    )
    after = {name: (directory / name).read_text() for name in before}
    kind = "source"
    if git(root, "ls-tree", head, "--", "release-policy.json"):
        kind = str(committed_adapter(root, head)["kind"])
    verify_version_fields(allowed, after.__getitem__, new, kind)
    # The configured exact search/replace is the only permitted change.
    for item in files:
        name = item["filename"]
        search = item["search"].format(current_version=old, new_version=new)
        replacement = item["replace"].format(current_version=old, new_version=new)
        if before[name].count(search) != 1:
            raise ValueError(f"Ambiguous version selector: {name}")
        expected = before[name].replace(search, replacement, 1)
        if name == "pyproject.toml":
            marker = f'current_version = "{old}"'
            if expected.count(marker) != 1:
                raise ValueError("Ambiguous bump configuration version")
            expected = expected.replace(marker, f'current_version = "{new}"', 1)
        if after[name] != expected:
            raise ValueError(f"Unexpected bump tool modification: {name}")
    return "".join(
        "".join(
            difflib.unified_diff(
                before[name].splitlines(keepends=True),
                after[name].splitlines(keepends=True),
                fromfile=f"a/{name}",
                tofile=f"b/{name}",
            )
        )
        for name in before
    )


def prepare(
    root: Path, baseline: str, published: str, current: str, output: Path
) -> dict[str, Any]:
    """Export a deterministic release plan and local version patch for review."""
    if output.resolve().is_relative_to(root.resolve()):
        raise ValueError("Preparation output must be outside the repository")
    if output.exists():
        raise ValueError("Preparation output already exists")
    if git(root, "status", "--porcelain"):
        raise ValueError("A clean feature checkout is required")
    branch = git(root, "branch", "--show-current")
    if not branch.startswith("feat-") or not branch[5:].isdigit():
        raise ValueError("Prepare versions on a numbered feature branch")
    plan: dict[str, Any] = release_plan(root, baseline, published, current)
    if not plan["release_candidate"]:
        raise ValueError("No new release candidate is required")
    with tempfile.TemporaryDirectory() as tmp:
        patch = prepared_patch(root, plan, Path(tmp))
    if patch:
        subprocess.run(
            ["git", "-C", str(root), "apply", "--check", "-"],
            input=patch,
            text=True,
            check=True,
        )
    if git(root, "status", "--porcelain"):
        raise ValueError("Repository changed during version preparation")
    output.mkdir(parents=True, exist_ok=False)
    (output / "plan.json").write_text(json.dumps(plan, indent=2) + "\n")
    (output / "version.patch").write_text(patch)
    changes = plan["changes"]
    lines = [
        f"# Release {plan['proposed_version']}",
        "",
        f"Published baseline: `{plan['baseline_commit']}`",
        "",
        f"Prepared source: `{plan['target_commit']}`",
        "",
        "## Changes",
        "",
    ]
    lines.extend(f"- {item['subject']} (`{item['commit'][:12]}`)" for item in changes)
    (output / "release-notes.md").write_text("\n".join(lines) + "\n")
    return plan


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--baseline", required=True)
    parser.add_argument("--published-version", required=True)
    parser.add_argument("--current-version", required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    try:
        print(
            json.dumps(
                prepare(
                    Path.cwd(),
                    args.baseline,
                    args.published_version,
                    args.current_version,
                    args.output,
                ),
                indent=2,
            )
        )
    except (ValueError, KeyError, subprocess.CalledProcessError) as error:
        parser.error(str(error))


if __name__ == "__main__":
    main()
