# release_publish.py for teknic_motor_controller
#
# SPDX-FileCopyrightText: Copyright (c) 2025-2026, Jared W. Cook
# SPDX-License-Identifier: GPL-3.0-or-later

"""Publish only an explicitly approved, verified production package candidate."""

import argparse
import hashlib
import json
import os
import re
import subprocess
import tempfile
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from release_plan import (
    candidate_manifest,
    candidate_names,
    git,
    manifest_bytes,
    manifest_checksums,
    parse_version,
    verify_versions,
)


def require(condition: bool, message: str) -> None:
    """Fail closed on an unexpected release state."""
    if not condition:
        raise ValueError(message)


def command(*args: str) -> str:
    return subprocess.check_output(args, text=True, stdin=subprocess.DEVNULL).strip()


def api(endpoint: str) -> Any:
    return json.loads(command("gh", "api", "--method", "GET", endpoint))


def pages(endpoint: str, key: str = "") -> list[dict[str, Any]]:
    """Use successful paginated reads; do not mistake API errors for absence."""
    result: list[dict[str, Any]] = []
    for page in range(1, 101):
        separator = "&" if "?" in endpoint else "?"
        data = api(f"{endpoint}{separator}per_page=100&page={page}")
        records = data[key] if key else data
        require(isinstance(records, list), "Invalid GitHub listing")
        result.extend(records)
        if len(records) < 100:
            return result
    raise ValueError("GitHub listing exceeded safety limit")


def sha256(path: Path) -> str:
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def verify_main(root: Path, repo: str, commit: str) -> None:
    require(
        git(root, "rev-parse", "HEAD") == commit, "Checkout does not match approval"
    )
    require(
        api(f"repos/{repo}/git/ref/heads/main")["object"]["sha"] == commit,
        "Main moved; a new release approval is required",
    )


def verify_ci(root: Path, repo: str, commit: str) -> int:
    """Require the merged production PR, CLA and successful exact-main CI."""
    policy = json.loads(git(root, "show", f"{commit}:release-policy.json"))
    checks = set(policy["required_pr_checks"])
    workflows = set(policy["required_push_workflows"])
    require(
        "CLAAssistant" in checks and bool(workflows), "Release CI policy is incomplete"
    )
    pulls = [
        item
        for item in pages(f"repos/{repo}/commits/{commit}/pulls")
        if item["merge_commit_sha"] == commit
        and item["merged_at"]
        and item["base"]["ref"] == "main"
        and item["head"]["ref"] == "develop"
        and item["base"]["repo"]["full_name"] == repo
        and item["head"]["repo"]["full_name"] == repo
    ]
    require(len(pulls) == 1, "No unique approved production promotion PR")
    number = pulls[0]["number"]
    pr = json.loads(
        command(
            "gh",
            "pr",
            "view",
            str(number),
            "--repo",
            repo,
            "--json",
            "state,mergeCommit,headRefOid,statusCheckRollup",
        )
    )
    require(
        pr["state"] == "MERGED"
        and pr["mergeCommit"]["oid"] == commit
        and pr["headRefOid"] == pulls[0]["head"]["sha"],
        "Production PR does not match the approved commit",
    )
    rollup = pr["statusCheckRollup"]
    require(
        checks <= {item["name"] for item in rollup}, "Required PR checks are missing"
    )
    require(
        all(
            item["status"] == "COMPLETED" and item["conclusion"] == "SUCCESS"
            for item in rollup
        ),
        "Production PR checks have not all passed",
    )
    runs = pages(
        f"repos/{repo}/actions/runs?branch=main&event=push&head_sha={commit}",
        "workflow_runs",
    )
    latest: dict[str, dict[str, Any]] = {}
    for run in sorted(runs, key=lambda item: item["id"], reverse=True):
        if (
            run["head_sha"] == commit
            and run["head_branch"] == "main"
            and run["event"] == "push"
            and run["repository"]["full_name"] == repo
        ):
            latest.setdefault(run["path"], run)
    require(workflows <= latest.keys(), "Required production workflows are missing")
    require(
        all(
            latest[path]["status"] == "completed"
            and latest[path]["conclusion"] == "success"
            for path in workflows
        ),
        "Required production workflows have not all passed",
    )
    return int(number)


def download_candidate(repo: str, commit: str, run_id: str, destination: Path) -> None:
    run = api(f"repos/{repo}/actions/runs/{run_id}")
    require(
        run["head_sha"] == commit
        and run["head_branch"] == "main"
        and run["repository"]["full_name"] == repo
        and run["head_repository"]["full_name"] == repo
        and run["path"] == ".github/workflows/release-preparation.yml"
        and run["event"] in ("push", "workflow_dispatch")
        and run["status"] == "completed"
        and run["conclusion"] == "success",
        "Artifact run is not a successful exact-main release preparation",
    )
    name = f"release-candidate-{commit}"
    artifacts = pages(f"repos/{repo}/actions/runs/{run_id}/artifacts", "artifacts")
    matches = [item for item in artifacts if item["name"] == name]
    require(
        len(matches) == 1 and not matches[0]["expired"],
        "Candidate artifact unavailable",
    )
    command(
        "gh",
        "run",
        "download",
        run_id,
        "--repo",
        repo,
        "--name",
        name,
        "--dir",
        str(destination),
    )


def release_adapter(root: Path, commit: str) -> dict[str, object]:
    """Read the package allowlist from the exact approved production commit."""
    policy = json.loads(git(root, "show", f"{commit}:release-policy.json"))
    adapter = policy["candidate_adapter"]
    require(isinstance(adapter, dict), "Invalid package adapter policy")
    return dict(adapter)


def verify_candidate(
    directory: Path,
    commit: str,
    version: str,
    digest: str,
    adapter: dict[str, object],
) -> list[Path]:
    names = candidate_names(version, adapter)
    files = [directory / item for item in (*names, "SHA256SUMS", "release.json")]
    require(
        all(p.is_file() and not p.is_symlink() for p in files),
        "Candidate files missing",
    )
    require(
        {p.name for p in directory.iterdir()}
        <= {*names, "SHA256SUMS", "release.json", "plan.json"},
        "Unexpected candidate files",
    )
    plan = directory / "plan.json"
    require(
        not plan.is_symlink() and (not plan.exists() or plan.is_file()),
        "Unexpected candidate plan",
    )
    require(sha256(files[-1]) == digest, "Candidate manifest checksum mismatch")
    expected = candidate_manifest(directory, commit, version, adapter)
    require(
        files[-1].read_bytes() == manifest_bytes(expected),
        "Candidate manifest differs from assets or provenance",
    )
    require(
        files[-2].read_text() == manifest_checksums(directory, version, adapter),
        "Candidate checksum manifest mismatch",
    )
    return files


def existing_release(repo: str, tag: str) -> dict[str, Any] | None:
    matches = [
        item for item in pages(f"repos/{repo}/releases") if item["tag_name"] == tag
    ]
    require(len(matches) <= 1, "Multiple releases for the same tag")
    return matches[0] if matches else None


def tag_commit(repo: str, tag: str) -> str | None:
    refs = pages(f"repos/{repo}/git/matching-refs/tags/{tag}")
    exact = [item["object"] for item in refs if item["ref"] == f"refs/tags/{tag}"]
    require(len(exact) <= 1, "Multiple exact tag refs")
    if not exact:
        return None
    obj = exact[0]
    for _ in range(8):
        if obj["type"] == "commit":
            return str(obj["sha"])
        require(obj["type"] == "tag", "Tag does not resolve to a commit")
        obj = api(f"repos/{repo}/git/tags/{obj['sha']}")["object"]
    raise ValueError("Tag chain is too deep")


def verify_assets(
    repo: str, record: dict[str, Any], files: list[Path], destination: Path
) -> None:
    assets = record["assets"]
    require(
        len(assets) == len(files)
        and {a["name"] for a in assets} == {p.name for p in files}
        and all(a["state"] == "uploaded" for a in assets),
        "Release asset set does not match the approved candidate",
    )
    destination.mkdir()
    by_name = {asset["name"]: asset for asset in assets}
    for path in files:
        asset_id = int(by_name[path.name]["id"])
        received = destination / path.name
        with received.open("xb") as stream:
            subprocess.run(
                [
                    "gh",
                    "api",
                    "--method",
                    "GET",
                    "-H",
                    "Accept: application/octet-stream",
                    f"repos/{repo}/releases/assets/{asset_id}",
                ],
                stdout=stream,
                stdin=subprocess.DEVNULL,
                check=True,
            )
        require(sha256(received) == sha256(path), f"Release asset differs: {path.name}")


@dataclass(frozen=True)
class ReleaseRequest:
    """Exact release inputs approved by the operator."""

    repo: str
    commit: str
    version: str
    run_id: str
    digest: str


def publish(
    root: Path, request: ReleaseRequest, directory: Path, *, write: bool
) -> str:
    """Verify a release, or create a draft and publish it only after verification."""
    repo, commit, version, run_id, digest = (
        request.repo,
        request.commit,
        request.version,
        request.run_id,
        request.digest,
    )
    parse_version(version)
    require(bool(re.fullmatch(r"[0-9a-f]{40}", commit)), "Invalid commit ID")
    require(
        bool(re.fullmatch(r"[0-9a-f]{64}", digest)),
        "Invalid candidate manifest checksum",
    )
    require(bool(re.fullmatch(r"[1-9][0-9]*", run_id)), "Invalid artifact run ID")
    require(
        bool(re.fullmatch(r"[A-Za-z0-9_.-]+/[A-Za-z0-9_.-]+", repo)),
        "Invalid repository",
    )
    verify_main(root, repo, commit)
    verify_versions(root, commit, version)
    pr = verify_ci(root, repo, commit)
    candidate = directory / "candidate"
    download_candidate(repo, commit, run_id, candidate)
    files = verify_candidate(
        candidate, commit, version, digest, release_adapter(root, commit)
    )
    tag = f"v{version}"
    record = existing_release(repo, tag)
    target = tag_commit(repo, tag)
    require(
        target is None or target == commit, "Existing tag points to a different commit"
    )
    if record is not None:
        require(
            not record["draft"] and not record["prerelease"] and target == commit,
            "Existing draft or release requires manual reconciliation",
        )
        verify_assets(repo, record, files, directory / "existing")
        return "Existing release matches the approved candidate; no changes"
    if not write:
        return f"Verified release candidate from production PR #{pr}; no changes"
    verify_main(root, repo, commit)
    require(existing_release(repo, tag) is None, "Release appeared during verification")
    require(tag_commit(repo, tag) == target, "Tag changed during verification")
    notes = directory / "notes.md"
    notes.write_text(
        f"Source commit: `{commit}`\n\nCandidate manifest SHA-256: `{digest}`\n\n"
        f"Production PR: #{pr}\n\n[Full source]("
        f"https://github.com/{repo}/tree/{commit})\n"
    )
    command(
        "gh",
        "release",
        "create",
        tag,
        *(str(path) for path in files),
        "--repo",
        repo,
        "--draft",
        "--target",
        commit,
        "--title",
        tag,
        "--notes-file",
        str(notes),
    )
    record = existing_release(repo, tag)
    require(
        record is not None and record["draft"] and not record["prerelease"],
        "Expected a new draft release",
    )
    assert record is not None
    require(
        record["target_commitish"] == commit or tag_commit(repo, tag) == commit,
        "Draft target does not match approved commit",
    )
    verify_assets(repo, record, files, directory / "draft")
    verify_main(root, repo, commit)
    require(tag_commit(repo, tag) in (None, commit), "Tag changed before publication")
    # No retries or overwrites if a write is ambiguous. Inspect the draft first.
    command("gh", "release", "edit", tag, "--repo", repo, "--draft=false")
    record = existing_release(repo, tag)
    require(
        record is not None
        and not record["draft"]
        and not record["prerelease"]
        and tag_commit(repo, tag) == commit,
        "Publication state requires reconciliation",
    )
    assert record is not None
    verify_assets(repo, record, files, directory / "published")
    return f"Published and verified {tag}"


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--version", required=True)
    parser.add_argument("--commit", required=True)
    parser.add_argument("--artifact-run", required=True)
    parser.add_argument("--candidate-sha256", required=True)
    parser.add_argument("--publish", action="store_true")
    args = parser.parse_args()
    require(os.environ.get("GITHUB_REF") == "refs/heads/main", "Only main may release")
    require(
        os.environ.get("GITHUB_SHA") == args.commit,
        "Workflow commit differs from approval",
    )
    require(
        os.environ.get("GITHUB_EVENT_NAME") == "workflow_dispatch",
        "Manual dispatch required",
    )
    require(
        os.environ.get("RELEASE_CONFIRMATION") == "PUBLISH GITHUB RELEASE",
        "Explicit release approval required",
    )
    with tempfile.TemporaryDirectory() as temp:
        print(
            publish(
                Path.cwd(),
                ReleaseRequest(
                    os.environ["GITHUB_REPOSITORY"],
                    args.commit,
                    args.version,
                    args.artifact_run,
                    args.candidate_sha256,
                ),
                Path(temp),
                write=args.publish,
            )
        )


if __name__ == "__main__":
    main()
