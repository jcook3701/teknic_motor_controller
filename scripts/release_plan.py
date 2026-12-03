# release_plan.py for teknic_motor_controller
#
# SPDX-FileCopyrightText: Copyright (c) 2025-2026, Jared W. Cook
# SPDX-License-Identifier: GPL-3.0-or-later

"""Calculate a release plan without changing files, tags, branches or remotes."""

import argparse
import ast
import base64
import csv
import hashlib
import io
import json
import posixpath
import re
import stat
import subprocess
import tarfile
import tomllib
import zipfile
from collections.abc import Callable
from email.parser import BytesParser
from pathlib import Path
from typing import Any

VERSION = re.compile(r"(0|[1-9][0-9]*)\.(0|[1-9][0-9]*)\.(0|[1-9][0-9]*)")
COMMIT = re.compile(r"^[a-z]+(?:\([^\n()]+\))?(!)?: .+")
BREAKING = re.compile(r"^BREAKING(?: CHANGE|-CHANGE):\s*\S", re.MULTILINE)
LEVELS = ("none", "patch", "minor", "major")


def parse_version(value: str) -> tuple[int, int, int]:
    """Accept only stable semantic versions."""
    match = VERSION.fullmatch(value)
    if not match:
        raise ValueError(f"Invalid stable version: {value}")
    return int(match[1]), int(match[2]), int(match[3])


def severity(message: str) -> int:
    """Classify a Conventional Commit; unrelated maintenance does not bump."""
    subject = message.splitlines()[0] if message else ""
    match = COMMIT.fullmatch(subject)
    if BREAKING.search(message) or (match and match[1]):
        return 3
    if match and subject.startswith(("feat:", "feat(")):
        return 2
    if match and subject.startswith(("fix:", "fix(", "perf:", "perf(")):
        return 1
    return 0


def bumped(version: tuple[int, int, int], level: int) -> tuple[int, int, int]:
    """Apply the highest required change to the published version."""
    major, minor, patch = version
    return (
        (major, minor, patch),
        (major, minor, patch + 1),
        (major, minor + 1, 0),
        (major + 1, 0, 0),
    )[level]


def git(root: Path, *args: str) -> str:
    """Read local repository history only."""
    return subprocess.check_output(["git", "-C", str(root), *args], text=True).strip()


def verify_versions(root: Path, head: str, expected: str) -> dict[str, str]:
    """Check known project version fields in the exact committed snapshot.

    Generator defaults in cookiecutter.json and dependency versions are
    deliberately not project release versions.
    """
    paths = set(git(root, "ls-tree", "-r", "--name-only", head).splitlines())
    kind = "source"
    if "release-policy.json" in paths:
        adapter = committed_adapter(root, head)
        candidate_names(expected, adapter)
        kind = str(adapter["kind"])
        verify_adapter_identity(
            paths, lambda path: git(root, "show", f"{head}:{path}"), adapter
        )
    return verify_version_fields(
        paths, lambda path: git(root, "show", f"{head}:{path}"), expected, kind
    )


def verify_adapter_identity(
    paths: set[str], content: Callable[[str], str], adapter: dict[str, object]
) -> None:
    """Bind the configured package identity to authoritative committed metadata."""
    kind = adapter["kind"]
    if kind == "python":
        if "pyproject.toml" not in paths:
            raise ValueError("Required package version metadata missing")
        name = tomllib.loads(content("pyproject.toml")).get("project", {}).get("name")
        if (
            not isinstance(name, str)
            or normalized_distribution(name) != adapter["package"]
        ):
            raise ValueError("Python package identity mismatch")
    elif kind == "wxt":
        if "package.json" not in paths:
            raise ValueError("Required package version metadata missing")
        name = json.loads(content("package.json")).get("name")
        if not isinstance(name, str) or name.lower() != adapter["package"]:
            raise ValueError("Browser package identity mismatch")
        if "package-lock.json" not in paths:
            raise ValueError("Required package version metadata missing")
        lock = json.loads(content("package-lock.json"))
        if (
            lock.get("name") != name
            or lock.get("packages", {}).get("", {}).get("name") != name
        ):
            raise ValueError("Browser lockfile identity mismatch")
    elif kind == "galaxy":
        if "galaxy.yml" not in paths:
            raise ValueError("Required package version metadata missing")
        for field, key in (("namespace", "namespace"), ("name", "collection")):
            matches = re.findall(
                rf"""^{field}:\s*["']?([a-z][a-z0-9_]*)["']?\s*$""",
                content("galaxy.yml"),
                re.MULTILINE,
            )
            if matches != [adapter[key]]:
                raise ValueError("Collection identity mismatch")


def text_version_fields(
    paths: set[str], content: Callable[[str], str], kind: str
) -> dict[str, str]:
    """Read plain text version declarations without executing project files."""
    values: dict[str, str] = {}
    for name, pattern in (
        ("Makefile", r"""^VERSION\s*[:?]?=\s*["']?([0-9.]+)["']?\s*$"""),
        ("docs/jekyll/Makefile", r"""^VERSION\s*[:?]?=\s*["']?([0-9.]+)["']?\s*$"""),
        ("docs/jekyll/_config.yml", r"""^version:\s*["']?([0-9.]+)["']?\s*$"""),
        ("galaxy.yml", r"""^version:\s*["']?([0-9.]+)["']?\s*$"""),
    ):
        if name in paths:
            text = content(name)
            matches = re.findall(pattern, text, re.MULTILINE)
            if (
                kind == "wxt"
                and name == "Makefile"
                and not matches
                and not re.search(r"^VERSION\s*[:?+!]?=", text, re.MULTILINE)
            ):
                continue
            if len(matches) != 1:
                raise ValueError(f"Ambiguous or missing project version in {name}")
            values[f"{name}:version"] = matches[0]
    return values


def sphinx_release(content: str) -> str:
    """Read a literal Sphinx release declaration without executing configuration."""
    try:
        tree = ast.parse(content)
    except SyntaxError as error:
        raise ValueError("Invalid Sphinx configuration syntax") from error
    values: list[ast.expr | None] = []
    for node in tree.body:
        if isinstance(node, ast.Assign) and any(
            isinstance(target, ast.Name) and target.id == "release"
            for target in node.targets
        ):
            values.append(node.value)
        elif (
            isinstance(node, ast.AnnAssign)
            and isinstance(node.target, ast.Name)
            and node.target.id == "release"
        ):
            values.append(node.value)
    if len(values) != 1 or not isinstance(values[0], ast.Constant):
        raise ValueError("Ambiguous or nonliteral Sphinx release declaration")
    value = values[0].value
    if not isinstance(value, str):
        raise ValueError("Sphinx release must be a string")
    return value


def verify_version_fields(
    paths: set[str], content: Callable[[str], str], expected: str, kind: str = "source"
) -> dict[str, str]:
    """Validate version metadata using an explicit snapshot reader."""
    values: dict[str, str] = {}

    def add(label: str, value: object) -> None:
        if not isinstance(value, str) or value != expected:
            raise ValueError(
                f"Version mismatch: {label} (expected {expected}, found {value})"
            )
        values[label] = value

    required = {
        "wxt": {"package.json", "package-lock.json"},
        "python": {"pyproject.toml"},
        "galaxy": {"galaxy.yml"},
    }.get(kind, set())
    if not required <= paths:
        raise ValueError("Required package version metadata missing")
    if "pyproject.toml" in paths:
        data = tomllib.loads(content("pyproject.toml"))
        add("pyproject.toml:project.version", data.get("project", {}).get("version"))
        bump = data.get("tool", {}).get("bumpversion")
        if bump is not None:
            add(
                "pyproject.toml:tool.bumpversion.current_version",
                bump.get("current_version"),
            )
    for name in ("package.json", "package-lock.json", "docs/cookiecutter_input.json"):
        if name in paths:
            data = json.loads(content(name))
            add(f"{name}:version", data.get("version"))
            if name == "package-lock.json" and (kind == "wxt" or "packages" in data):
                add(
                    f"{name}:packages.root.version",
                    data.get("packages", {}).get("", {}).get("version"),
                )
    if kind == "wxt" and "manifest.json" in paths:
        add(
            "manifest.json:version", json.loads(content("manifest.json")).get("version")
        )
    if "Cargo.toml" in paths:
        add(
            "Cargo.toml:package.version",
            tomllib.loads(content("Cargo.toml")).get("package", {}).get("version"),
        )
    for label, value in text_version_fields(paths, content, kind).items():
        add(label, value)
    if kind == "python" and "docs/sphinx/conf.py" in paths:
        add(
            "docs/sphinx/conf.py:release",
            sphinx_release(content("docs/sphinx/conf.py")),
        )
    if not values:
        raise ValueError("No supported project version fields found")
    return values


def release_plan(
    root: Path, baseline: str, published: str, current: str, target: str = "HEAD"
) -> dict[str, object]:
    """Require an explicit verified baseline; never infer publication from tags."""
    if not re.fullmatch(r"[0-9a-f]{40}", baseline):
        raise ValueError("Baseline must be a full commit ID")
    if git(root, "rev-parse", "--is-shallow-repository") != "false":
        raise ValueError("Complete Git history is required")
    base = git(root, "rev-parse", "--verify", baseline + "^{commit}")
    head = git(root, "rev-parse", "--verify", "--end-of-options", target + "^{commit}")
    if (
        subprocess.run(
            ["git", "-C", str(root), "merge-base", "--is-ancestor", base, head],
            check=False,
        ).returncode
        != 0
    ):
        raise ValueError("Published baseline is not an ancestor of the target")
    old = parse_version(published)
    existing = parse_version(current)
    if existing < old:
        raise ValueError("Source version is older than published version")
    version_files = verify_versions(root, head, current)
    records = git(
        root, "log", "--no-merges", "--format=%H%x00%B%x00", f"{base}..{head}"
    )
    fields = records.split("\x00") if records else []
    changes = []
    level = 0
    for index in range(0, len(fields) - 1, 2):
        commit = fields[index].strip()
        message = fields[index + 1]
        impact = severity(message)
        level = max(level, impact)
        changes.append(
            {
                "commit": commit,
                "subject": message.splitlines()[0] if message else "",
                "impact": LEVELS[impact],
            }
        )
    required = bumped(old, level)
    proposed = max(required, existing)
    return {
        "baseline_commit": base,
        "target_commit": head,
        "published_version": published,
        "current_version": current,
        "impact": LEVELS[level],
        "proposed_version": ".".join(map(str, proposed)),
        "version_change_required": proposed != existing,
        "release_candidate": proposed > old,
        "changes": changes,
        "version_files": version_files,
        "nonconventional_commits": [
            change["commit"]
            for change in changes
            if not COMMIT.fullmatch(change["subject"])
        ],
    }


def normalized_distribution(name: str) -> str:
    """Normalize a Python distribution name for its archive filename."""
    return re.sub(r"[-_.]+", "_", name).lower()


def package_identity(adapter: dict[str, object]) -> str:
    """Accept only explicitly supported package identities."""
    kind = adapter.get("kind")
    if kind == "python" and set(adapter) == {"kind", "package"}:
        name = adapter["package"]
        if isinstance(name, str) and re.fullmatch(r"[a-z0-9]+(?:_[a-z0-9]+)*", name):
            return name
    if kind == "galaxy" and set(adapter) == {"kind", "namespace", "collection"}:
        namespace, collection = adapter["namespace"], adapter["collection"]
        if (
            isinstance(namespace, str)
            and isinstance(collection, str)
            and re.fullmatch(r"[a-z][a-z0-9_]*", namespace)
            and re.fullmatch(r"[a-z][a-z0-9_]*", collection)
        ):
            return f"{namespace}-{collection}"
    raise ValueError("Invalid package identity policy")


def candidate_names(version: str, adapter: dict[str, object]) -> list[str]:
    """Resolve only explicitly supported, policy-approved package sets."""
    parse_version(version)
    kind = adapter.get("kind")
    if adapter == {"kind": "source"}:
        return [f"source-v{version}.zip"]
    if kind == "python":
        name = package_identity(adapter)
        return [f"{name}-{version}-py3-none-any.whl", f"{name}-{version}.tar.gz"]
    if kind == "galaxy":
        return [f"{package_identity(adapter)}-{version}.tar.gz"]
    if set(adapter) != {"kind", "package", "targets"} or kind != "wxt":
        raise ValueError("Unsupported package adapter")
    package, targets = adapter["package"], adapter["targets"]
    if (
        not isinstance(package, str)
        or not re.fullmatch(r"[a-z0-9]+(?:-[a-z0-9]+)*", package)
        or not isinstance(targets, list)
        or targets not in (["chrome", "sources"], ["chrome", "firefox", "sources"])
    ):
        raise ValueError("Invalid browser package policy")
    return [f"{package}-{version}-{target}.zip" for target in targets]


def unsafe_archive_path(name: str) -> bool:
    """Reject traversal, credential paths and platform-specific absolute paths."""
    parts = name.rstrip("/").split("/")
    return (
        not name
        or name.startswith("/")
        or chr(92) in name
        or any(
            part in ("", ".", "..", ".git", ".venv", "node_modules") for part in parts
        )
        or any(part.startswith(".env") for part in parts)
        or bool(re.match(r"^[A-Za-z]:", name))
        or Path(name).suffix.lower() in (".pem", ".key", ".p12", ".pfx")
    )


def verify_zip_paths(archive: zipfile.ZipFile) -> None:
    """Allow ordinary files and directories, never links or special files."""
    for entry in archive.infolist():
        mode = (entry.external_attr >> 16) & 0o170000
        if unsafe_archive_path(entry.filename) or mode not in (0, 0o100000, 0o040000):
            raise ValueError("Unsafe package archive entry")


def verify_python_metadata(data: bytes, package: str, version: str) -> None:
    """Check the embedded distribution identity and version."""
    metadata = BytesParser().parsebytes(data)
    names = metadata.get_all("Name", [])
    versions = metadata.get_all("Version", [])
    if (
        len(names) != 1
        or normalized_distribution(str(names[0])) != package
        or versions != [version]
    ):
        raise ValueError("Python package metadata mismatch")


def verify_wheel_record(archive: zipfile.ZipFile, record: str) -> None:
    """Verify the wheel's complete file inventory and embedded SHA-256 hashes."""
    expected = {entry.filename for entry in archive.infolist() if not entry.is_dir()}
    seen: set[str] = set()
    rows = csv.reader(io.StringIO(archive.read(record).decode("utf-8"), newline=""))
    for row in rows:
        if len(row) != 3 or row[0] in seen or row[0] not in expected:
            raise ValueError("Invalid wheel RECORD inventory")
        name, digest, size = row
        seen.add(name)
        if name == record:
            if digest or size:
                raise ValueError("Invalid wheel RECORD self entry")
            continue
        data = archive.read(name)
        encoded = (
            base64.urlsafe_b64encode(hashlib.sha256(data).digest()).decode().rstrip("=")
        )
        if digest != f"sha256={encoded}" or size != str(len(data)):
            raise ValueError("Wheel RECORD checksum or size mismatch")
    if seen != expected:
        raise ValueError("Incomplete wheel RECORD inventory")


def verify_python_wheel(archive: zipfile.ZipFile, package: str, version: str) -> None:
    """Validate the supported pure-Python wheel and its metadata."""
    verify_zip_paths(archive)
    prefix = f"{package}-{version}.dist-info"
    if {
        name.split("/")[0]
        for name in archive.namelist()
        if name.split("/")[0].endswith(".dist-info")
    } != {prefix}:
        raise ValueError("Wheel metadata directory mismatch")
    verify_python_metadata(archive.read(f"{prefix}/METADATA"), package, version)
    wheel = BytesParser().parsebytes(archive.read(f"{prefix}/WHEEL"))
    if wheel.get_all("Tag", []) != ["py3-none-any"] or wheel.get_all(
        "Root-Is-Purelib", []
    ) != ["true"]:
        raise ValueError("Unsupported wheel platform")
    verify_wheel_record(archive, f"{prefix}/RECORD")


def tar_members(archive: tarfile.TarFile) -> dict[str, tarfile.TarInfo]:
    """Inspect tar archives without extracting any paths."""
    members: dict[str, tarfile.TarInfo] = {}
    for entry in archive.getmembers():
        if unsafe_archive_path(entry.name) or not (entry.isfile() or entry.isdir()):
            raise ValueError("Unsafe package archive entry")
        if entry.name in members:
            raise ValueError("Duplicate archive entries")
        members[entry.name] = entry
    return members


def tar_read(archive: tarfile.TarFile, name: str) -> bytes:
    """Read a regular member only, never follow an archive link."""
    entry = archive.getmember(name)
    if not entry.isfile():
        raise ValueError("Expected a regular archive member")
    stream = archive.extractfile(entry)
    if stream is None:
        raise ValueError("Missing archive member")
    with stream:
        data = stream.read()
    if len(data) != entry.size:
        raise ValueError("Archive member size mismatch")
    return data


def verify_python_sdist(archive: tarfile.TarFile, package: str, version: str) -> None:
    """Verify the expected source distribution root and metadata."""
    members = tar_members(archive)
    prefix = f"{package}-{version}"
    if {name.split("/")[0] for name in members} != {prefix}:
        raise ValueError("Python source distribution root mismatch")
    verify_python_metadata(tar_read(archive, f"{prefix}/PKG-INFO"), package, version)


def verify_collection_files(
    archive: tarfile.TarFile, files: list[Any], members: dict[str, tarfile.TarInfo]
) -> None:
    """Check every collection manifest entry against the actual tar member."""
    expected = set(members) - {"MANIFEST.json", "FILES.json"}
    seen: set[str] = set()
    roots = 0
    for item in files:
        name = item["name"]
        if name == "." and item["ftype"] == "dir":
            roots += 1
            continue
        if name in seen or name not in expected:
            raise ValueError("Collection file manifest inventory mismatch")
        seen.add(name)
        entry = members[name]
        if entry.isdir() and item["ftype"] == "dir":
            continue
        if not entry.isfile() or item["ftype"] != "file":
            raise ValueError("Collection file manifest type mismatch")
        if (
            item["chksum_type"] != "sha256"
            or hashlib.sha256(tar_read(archive, name)).hexdigest()
            != item["chksum_sha256"]
        ):
            raise ValueError("Collection member checksum mismatch")
    if seen != expected or roots != 1:
        raise ValueError("Collection file manifest inventory mismatch")


def verify_galaxy_archive(
    archive: tarfile.TarFile, adapter: dict[str, object], version: str
) -> None:
    """Validate collection identity, manifest coverage and file checksums."""
    members = tar_members(archive)
    manifest = json.loads(tar_read(archive, "MANIFEST.json"))
    info = manifest["collection_info"]
    if (info["namespace"], info["name"], info["version"]) != (
        adapter["namespace"],
        adapter["collection"],
        version,
    ):
        raise ValueError("Collection metadata mismatch")
    data = tar_read(archive, "FILES.json")
    reference = manifest["file_manifest_file"]
    if (
        reference["name"] != "FILES.json"
        or reference["ftype"] != "file"
        or reference["chksum_type"] != "sha256"
        or reference["chksum_sha256"] != hashlib.sha256(data).hexdigest()
    ):
        raise ValueError("Collection file manifest checksum mismatch")
    verify_collection_files(archive, json.loads(data)["files"], members)


def verify_browser_archive(archive: zipfile.ZipFile, name: str, version: str) -> None:
    """Reject unsafe archive entries and mismatched browser metadata."""
    try:
        verify_zip_paths(archive)
    except ValueError as error:
        raise ValueError("Unsafe browser archive entry") from error
    if name.endswith("-sources.zip"):
        metadata = json.loads(archive.read("package.json"))
        if metadata.get("version") != version:
            raise ValueError("Browser source package version mismatch")
        return
    metadata = json.loads(archive.read("manifest.json"))
    if metadata.get("version") != version:
        raise ValueError("Browser archive version mismatch")
    if name.endswith("-chrome.zip") and metadata.get("manifest_version") != 3:
        raise ValueError("Chrome manifest version mismatch")
    if name.endswith("-firefox.zip") and not metadata.get(
        "browser_specific_settings", {}
    ).get("gecko", {}).get("id"):
        raise ValueError("Firefox extension identity missing")


def safe_source_link(name: str, link: str, entries: dict[str, str]) -> None:
    """Accept links to committed regular files or entirely regular subtrees.

    Resolve only leading parent components; reject traversal through another
    link, dangling links, cycles and links to directories containing links.
    """
    parts = link.split("/")
    if (
        not link
        or posixpath.isabs(link)
        or "\\" in link
        or any(ord(char) < 32 for char in link)
        or any(part in ("", ".") for part in parts)
    ):
        raise ValueError(f"Unsafe release symlink: {name}")
    while parts and parts[0] == "..":
        parts.pop(0)
    if not parts or ".." in parts:
        raise ValueError(f"Unsafe release symlink: {name}")
    destination = posixpath.normpath(posixpath.join(posixpath.dirname(name), link))
    if destination in (".", "..") or destination.startswith("../"):
        raise ValueError(f"Unsafe release symlink: {name}")
    regular = {"100644", "100755"}
    if entries.get(destination) in regular:
        return
    descendants = [
        mode for path, mode in entries.items() if path.startswith(destination + "/")
    ]
    if (
        entries.get(destination, "040000") != "040000"
        or not any(mode in regular for mode in descendants)
        or any(mode not in regular | {"040000"} for mode in descendants)
    ):
        raise ValueError(f"Unsafe release symlink: {name}")


def verify_source_zip(archive: zipfile.ZipFile, commit: str) -> None:
    """Verify the actual archived paths and link targets, not just the tree."""
    if archive.comment != commit.encode("ascii"):
        raise ValueError("Archive commit provenance mismatch")
    entries: dict[str, str] = {}
    links: dict[str, str] = {}
    for info in archive.infolist():
        name = info.filename.rstrip("/")
        if (
            not name
            or posixpath.isabs(name)
            or posixpath.normpath(name) != name
            or name in (".", "..")
            or name.startswith("../")
            or "\\" in name
            or name in entries
        ):
            raise ValueError("Unsafe source archive path")
        kind = stat.S_IFMT(info.external_attr >> 16)
        if kind == stat.S_IFLNK and not info.is_dir():
            entries[name] = "120000"
            links[name] = archive.read(info).decode("utf-8")
        elif info.is_dir() and kind in (0, stat.S_IFDIR):
            entries[name] = "040000"
        elif not info.is_dir() and kind in (0, stat.S_IFREG):
            entries[name] = "100644"
        else:
            raise ValueError("Unsupported source archive entry")
    for name in entries:
        parent = posixpath.dirname(name)
        while parent:
            if entries.get(parent, "040000") != "040000":
                raise ValueError("Unsafe source archive parent")
            parent = posixpath.dirname(parent)
    for name, link in links.items():
        safe_source_link(name, link, entries)


def verify_candidate_archive(
    path: Path, commit: str, version: str, adapter: dict[str, object]
) -> None:
    """Validate archive integrity and adapter-specific provenance."""
    kind = adapter["kind"]
    if kind == "galaxy":
        with tarfile.open(path, "r:gz") as archive:
            verify_galaxy_archive(archive, adapter, version)
        return
    if kind == "python" and path.name.endswith(".tar.gz"):
        with tarfile.open(path, "r:gz") as archive:
            verify_python_sdist(archive, package_identity(adapter), version)
        return
    with zipfile.ZipFile(path) as archive:
        names = archive.namelist()
        if len(names) != len(set(names)):
            raise ValueError("Duplicate archive entries")
        if archive.testzip() is not None:
            raise ValueError("Archive CRC verification failed")
        if kind == "source":
            verify_source_zip(archive, commit)
        elif kind == "python":
            verify_python_wheel(archive, package_identity(adapter), version)
        else:
            verify_browser_archive(archive, path.name, version)


def candidate_manifest(
    directory: Path, commit: str, version: str, adapter: dict[str, object]
) -> dict[str, object]:
    """Verify the exact allowed assets and calculate their complete manifest."""
    if not re.fullmatch(r"[0-9a-f]{40}", commit):
        raise ValueError("Invalid candidate commit")
    assets = []
    for name in candidate_names(version, adapter):
        path = directory / name
        if not path.is_file() or path.is_symlink():
            raise ValueError(f"Candidate file missing or unsafe: {name}")
        verify_candidate_archive(path, commit, version, adapter)
        with path.open("rb") as stream:
            digest = hashlib.file_digest(stream, "sha256").hexdigest()
        assets.append({"name": name, "sha256": digest, "bytes": path.stat().st_size})
    return {
        "schema": 1,
        "commit": commit,
        "version": version,
        "adapter": adapter,
        "assets": assets,
    }


def manifest_bytes(manifest: dict[str, object]) -> bytes:
    """Use a single deterministic representation for the approval checksum."""
    return (json.dumps(manifest, indent=2, sort_keys=True) + "\n").encode("utf-8")


def manifest_checksums(
    directory: Path, version: str, adapter: dict[str, object]
) -> str:
    """Build the conventional checksum file from the exact expected assets."""
    lines = []
    for name in candidate_names(version, adapter):
        with (directory / name).open("rb") as stream:
            lines.append(
                f"{hashlib.file_digest(stream, 'sha256').hexdigest()}  {name}\n"
            )
    return "".join(lines)


def seal_candidate(
    directory: Path, commit: str, version: str, adapter: dict[str, object]
) -> dict[str, object]:
    """Seal freshly packaged assets without overwriting a previous candidate."""
    if {p.name for p in directory.iterdir()} != set(candidate_names(version, adapter)):
        raise ValueError("Unexpected candidate files")
    manifest = candidate_manifest(directory, commit, version, adapter)
    with (directory / "release.json").open("xb") as stream:
        stream.write(manifest_bytes(manifest))
    with (directory / "SHA256SUMS").open("x") as stream:
        stream.write(manifest_checksums(directory, version, adapter))
    return manifest


def package_source(
    root: Path, target: str, version: str, output: Path
) -> dict[str, object]:
    """Create a checksummed source candidate from the exact committed tree."""
    parse_version(version)
    head = git(root, "rev-parse", "--verify", "--end-of-options", target + "^{commit}")
    if git(root, "ls-tree", head, "--", "release-policy.json"):
        if committed_adapter(root, head) != {"kind": "source"}:
            raise ValueError("Source builder requires the source adapter")
    verify_versions(root, head, version)
    # Package only tracked files. Reject unsafe paths and credential-file names
    # rather than silently dropping them from a release.
    entries = {
        name: metadata.split()[0]
        for metadata, name in (
            entry.split("\t", 1)
            for entry in git(root, "ls-tree", "-rz", head).split("\x00")
            if entry
        )
    }
    for name, mode in entries.items():
        path = Path(name)
        if (
            mode == "160000"
            or path.is_absolute()
            or ".." in path.parts
            or any(part == ".git" or part.startswith(".env") for part in path.parts)
            or path.suffix.lower() in (".pem", ".key", ".p12", ".pfx")
        ):
            raise ValueError(f"Unsupported or unsafe release path: {name}")
        if mode == "120000":
            link = subprocess.check_output(
                ["git", "-C", str(root), "show", f"{head}:{name}"], text=True
            )
            safe_source_link(name, link, entries)
    if output.exists():
        raise ValueError("Release output must not already exist")
    archive = subprocess.check_output(
        ["git", "-C", str(root), "archive", "--format=zip", head]
    )
    name = f"source-v{version}.zip"
    output.mkdir(parents=True, exist_ok=False)
    path = output / name
    path.write_bytes(archive)
    return seal_candidate(output, head, version, {"kind": "source"})


def committed_adapter(root: Path, head: str) -> dict[str, object]:
    """Read the explicitly committed adapter rather than accepting a CLI override."""
    policy = json.loads(git(root, "show", f"{head}:release-policy.json"))
    adapter = policy["candidate_adapter"]
    if not isinstance(adapter, dict):
        raise ValueError("Invalid package adapter policy")
    return dict(adapter)


def seal_built_packages(
    root: Path, target: str, version: str, directory: Path
) -> dict[str, object]:
    """Seal package outputs from the exact clean tracked build checkout."""
    head = git(root, "rev-parse", "--verify", "--end-of-options", target + "^{commit}")
    if head != git(root, "rev-parse", "HEAD"):
        raise ValueError("Package checkout does not match target commit")
    if git(root, "status", "--porcelain", "--untracked-files=no"):
        raise ValueError("Tracked files changed during package build")
    adapter = committed_adapter(root, head)
    if adapter.get("kind") == "source":
        raise ValueError("Source packages must use the Git archive builder")
    verify_versions(root, head, version)
    return seal_candidate(directory, head, version, adapter)


def main() -> None:
    """Print a reviewable JSON plan; never publish or commit."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--baseline")
    parser.add_argument("--published-version")
    parser.add_argument("--current-version", required=True)
    parser.add_argument("--target", default="HEAD")
    outputs = parser.add_mutually_exclusive_group()
    outputs.add_argument("--package-dir", type=Path)
    outputs.add_argument("--seal-dir", type=Path)
    args = parser.parse_args()
    try:
        plan: dict[str, object] | dict[str, str]
        if args.seal_dir is not None:
            if args.baseline or args.published_version:
                parser.error(
                    "Package sealing and release planning are separate operations"
                )
            plan = seal_built_packages(
                Path.cwd(), args.target, args.current_version, args.seal_dir
            )
        elif args.package_dir is not None:
            if args.baseline or args.published_version:
                parser.error(
                    "Package creation and release planning are separate operations"
                )
            plan = package_source(
                Path.cwd(), args.target, args.current_version, args.package_dir
            )
        else:
            if not args.baseline or not args.published_version:
                parser.error("Planning requires baseline and published version")
            plan = release_plan(
                Path.cwd(),
                args.baseline,
                args.published_version,
                args.current_version,
                args.target,
            )
    except (
        ValueError,
        KeyError,
        OSError,
        tarfile.TarError,
        zipfile.BadZipFile,
        subprocess.CalledProcessError,
    ) as error:
        parser.error(str(error))
    print(json.dumps(plan, indent=2))


if __name__ == "__main__":
    main()
