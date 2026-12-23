#!/usr/bin/env python3
"""Release validation, changelog extraction, and release preparation for ft891-rs."""

from __future__ import annotations

import argparse
import datetime
import os
import re
import subprocess
import sys
import tempfile
import tomllib
import urllib.error
import urllib.request
from pathlib import Path

REPO_URL = "https://github.com/rwjblue/ft891-rs"
PUBLISHABLE_CRATES = (
    "ft891-cat",
    "ft891-head",
    "ft891-radiosim",
    "ft891-tft-ui",
)
VALID_CATEGORIES = frozenset(
    {"Added", "Changed", "Deprecated", "Removed", "Fixed", "Security"}
)
SEMVER_RE = re.compile(r"^(0|[1-9][0-9]*)\.(0|[1-9][0-9]*)\.(0|[1-9][0-9]*)$")
RELEASE_HEADING_RE = re.compile(
    r"^## \[(\d+\.\d+\.\d+)\] - (\d{4}-\d{2}-\d{2})$"
)
REF_LINK_RE = re.compile(r"^\[([^\]]+)\]:\s*(\S+)\s*$")


class ReleaseError(Exception):
    pass


def parse_semver(version: str) -> tuple[int, int, int]:
    match = SEMVER_RE.match(version)
    if not match:
        raise ReleaseError(f"Expected stable SemVer X.Y.Z, got {version!r}")
    return (int(match.group(1)), int(match.group(2)), int(match.group(3)))


def parse_changelog(text: str) -> tuple[str, list[tuple[str, str, str]], dict[str, str]]:
    """Parse and validate a Keep a Changelog file.

    Returns `(unreleased_body, releases, ref_links)` where `releases` is a list
    of `(version, iso_date, body)` ordered newest-first.
    """
    lines = text.splitlines()
    ref_links: dict[str, str] = {}
    body_end = len(lines)

    # Peel trailing reference link definitions and trailing blank lines.
    idx = len(lines) - 1
    while idx >= 0 and not lines[idx].strip():
        idx -= 1
    while idx >= 0:
        match = REF_LINK_RE.match(lines[idx])
        if not match:
            break
        label, url = match.group(1), match.group(2)
        if label in ref_links:
            raise ReleaseError(f"Duplicate reference link [{label}]")
        ref_links[label] = url
        body_end = idx
        idx -= 1

    sections: list[tuple[str, list[str]]] = []
    current_heading: str | None = None
    current_lines: list[str] = []
    for line in lines[:body_end]:
        if line.startswith("## "):
            if current_heading is not None:
                sections.append((current_heading, current_lines))
            current_heading = line
            current_lines = []
        elif current_heading is not None:
            current_lines.append(line)
    if current_heading is not None:
        sections.append((current_heading, current_lines))

    if not sections or sections[0][0] != "## [Unreleased]":
        raise ReleaseError("CHANGELOG.md must start with a `## [Unreleased]` heading")

    unreleased_body = "\n".join(sections[0][1]).strip()
    validate_section_categories("Unreleased", unreleased_body)

    releases: list[tuple[str, str, str]] = []
    seen_versions: set[str] = set()
    for heading, sec_lines in sections[1:]:
        match = RELEASE_HEADING_RE.match(heading)
        if not match:
            raise ReleaseError(
                f"Invalid release heading {heading!r}; expected `## [X.Y.Z] - YYYY-MM-DD`"
            )
        version, iso_date = match.group(1), match.group(2)
        parse_semver(version)
        try:
            datetime.date.fromisoformat(iso_date)
        except ValueError as err:
            raise ReleaseError(f"Invalid release date {iso_date!r} for {version}") from err
        if version in seen_versions:
            raise ReleaseError(f"Duplicate release section [{version}]")
        seen_versions.add(version)

        sec_body = "\n".join(sec_lines).strip()
        if not sec_body:
            raise ReleaseError(f"Release section [{version}] is empty")
        validate_section_categories(version, sec_body)
        releases.append((version, iso_date, sec_body))

    if releases:
        latest = releases[0][0]
        expected_unreleased = f"{REPO_URL}/compare/v{latest}...HEAD"
        if ref_links.get("Unreleased") != expected_unreleased:
            raise ReleaseError(
                f"Expected [Unreleased] link {expected_unreleased!r}, "
                f"got {ref_links.get('Unreleased')!r}"
            )
        for i, (version, _, _) in enumerate(releases):
            if i == len(releases) - 1:
                expected = f"{REPO_URL}/releases/tag/v{version}"
            else:
                prev_version = releases[i + 1][0]
                expected = f"{REPO_URL}/compare/v{prev_version}...v{version}"
            if ref_links.get(version) != expected:
                raise ReleaseError(
                    f"Expected [{version}] link {expected!r}, "
                    f"got {ref_links.get(version)!r}"
                )

    return unreleased_body, releases, ref_links


def validate_section_categories(label: str, body: str) -> None:
    if not body:
        return
    current_cat: str | None = None
    has_bullet = False
    for line in body.splitlines():
        if line.startswith("### "):
            if current_cat is not None and not has_bullet:
                raise ReleaseError(
                    f"Empty category `### {current_cat}` in [{label}]"
                )
            cat = line[4:].strip()
            if cat not in VALID_CATEGORIES:
                raise ReleaseError(
                    f"Invalid Keep a Changelog category `### {cat}` in [{label}]"
                )
            current_cat = cat
            has_bullet = False
        elif line.lstrip().startswith("- "):
            has_bullet = True
    if current_cat is not None and not has_bullet:
        raise ReleaseError(f"Empty category `### {current_cat}` in [{label}]")


def check_versions(cargo_toml: Path) -> str:
    data = tomllib.loads(cargo_toml.read_text(encoding="utf-8"))
    version = data.get("workspace", {}).get("package", {}).get("version")
    if not isinstance(version, str):
        raise ReleaseError("Missing [workspace.package].version in Cargo.toml")
    parse_semver(version)

    deps = data.get("workspace", {}).get("dependencies", {})
    for crate in PUBLISHABLE_CRATES:
        spec = deps.get(crate)
        if not isinstance(spec, dict) or spec.get("version") != version:
            raise ReleaseError(
                f"[workspace.dependencies].{crate} must pin version = {version!r} "
                f"(found {spec!r})"
            )
    return version


def extract_notes(changelog_path: Path, version: str) -> str:
    _, releases, _ = parse_changelog(changelog_path.read_text(encoding="utf-8"))
    for rel_version, _, body in releases:
        if rel_version == version:
            return body
    raise ReleaseError(f"Version [{version}] not found in {changelog_path}")


def update_cargo_toml_version(text: str, new_version: str) -> str:
    # Update [workspace.package].version
    def replace_pkg_version(match: re.Match[str]) -> str:
        return f"{match.group(1)}{new_version}{match.group(3)}"

    updated, count = re.subn(
        r'(\[workspace\.package\][\s\S]*?^version\s*=\s*")([^"]+)(")',
        replace_pkg_version,
        text,
        count=1,
        flags=re.MULTILINE,
    )
    if count != 1:
        raise ReleaseError("Could not locate [workspace.package].version in Cargo.toml")

    for crate in PUBLISHABLE_CRATES:
        pattern = rf'(^{re.escape(crate)}\s*=\s*\{{[^\n]*?\bversion\s*=\s*")([^"]+)(")'
        updated, dep_count = re.subn(
            pattern,
            lambda m: f"{m.group(1)}{new_version}{m.group(3)}",
            updated,
            count=1,
            flags=re.MULTILINE,
        )
        if dep_count != 1:
            raise ReleaseError(
                f"Could not update [workspace.dependencies].{crate} version in Cargo.toml"
            )
    return updated


def promote_changelog(text: str, new_version: str, iso_date: str) -> str:
    parse_semver(new_version)
    datetime.date.fromisoformat(iso_date)
    unreleased_body, releases, _ = parse_changelog(text)
    if not unreleased_body:
        raise ReleaseError(
            "## [Unreleased] is empty; add user-visible entries before preparing a release"
        )
    if any(v == new_version for v, _, _ in releases):
        raise ReleaseError(f"Version {new_version} is already listed in CHANGELOG.md")

    # Preserve header above `## [Unreleased]`.
    marker = "## [Unreleased]"
    marker_idx = text.index(marker)
    header = text[:marker_idx].rstrip()

    all_releases = [(new_version, iso_date, unreleased_body), *releases]
    out_parts = [header, "", "## [Unreleased]"]
    for version, rel_date, body in all_releases:
        out_parts.extend(["", f"## [{version}] - {rel_date}", "", body])

    link_lines = [f"[Unreleased]: {REPO_URL}/compare/v{all_releases[0][0]}...HEAD"]
    for i, (version, _, _) in enumerate(all_releases):
        if i == len(all_releases) - 1:
            link_lines.append(f"[{version}]: {REPO_URL}/releases/tag/v{version}")
        else:
            prev_version = all_releases[i + 1][0]
            link_lines.append(
                f"[{version}]: {REPO_URL}/compare/v{prev_version}...v{version}"
            )

    out_parts.extend(["", "\n".join(link_lines), ""])
    result = "\n".join(out_parts)
    # Re-validate generated changelog before returning.
    parse_changelog(result)
    return result


def cmd_check_changelog(root: Path) -> None:
    parse_changelog((root / "CHANGELOG.md").read_text(encoding="utf-8"))


def cmd_check_versions(root: Path) -> None:
    check_versions(root / "Cargo.toml")


def cmd_notes(root: Path, version: str) -> None:
    print(extract_notes(root / "CHANGELOG.md", version))


def cmd_check_tag(root: Path) -> None:
    version = check_versions(root / "Cargo.toml")
    expected_ref = f"refs/tags/v{version}"
    actual_ref = os.environ.get("GITHUB_REF", "")
    if actual_ref != expected_ref:
        raise ReleaseError(
            f"Expected GITHUB_REF={expected_ref!r}, got {actual_ref!r}"
        )

    tag_commit = subprocess.check_output(
        ["git", "rev-parse", f"refs/tags/v{version}^{{commit}}"],
        cwd=root,
        text=True,
    ).strip()
    head_commit = subprocess.check_output(
        ["git", "rev-parse", "HEAD"], cwd=root, text=True
    ).strip()
    if tag_commit != head_commit:
        raise ReleaseError(
            f"Tag v{version} ({tag_commit}) does not match HEAD ({head_commit})"
        )

    ancestor = subprocess.run(
        ["git", "merge-base", "--is-ancestor", tag_commit, "refs/remotes/origin/main"],
        cwd=root,
        check=False,
    )
    if ancestor.returncode != 0:
        raise ReleaseError("Release tag commit must be on origin/main")

    notes = extract_notes(root / "CHANGELOG.md", version)
    print(notes)


def cmd_prepare(root: Path, version: str, iso_date: str, run_cargo_update: bool) -> None:
    changelog_path = root / "CHANGELOG.md"
    cargo_path = root / "Cargo.toml"

    new_changelog = promote_changelog(
        changelog_path.read_text(encoding="utf-8"), version, iso_date
    )
    new_cargo = update_cargo_toml_version(
        cargo_path.read_text(encoding="utf-8"), version
    )

    changelog_path.write_text(new_changelog, encoding="utf-8")
    cargo_path.write_text(new_cargo, encoding="utf-8")

    # Confirm versions validate cleanly after writing.
    check_versions(cargo_path)

    if run_cargo_update:
        subprocess.run(["cargo", "update", "--workspace"], cwd=root, check=True)


def is_crate_version_published(crate: str, version: str) -> bool:
    url = f"https://crates.io/api/v1/crates/{crate}/{version}"
    req = urllib.request.Request(
        url,
        headers={"User-Agent": f"ft891-rs-release ({REPO_URL})"},
    )
    try:
        with urllib.request.urlopen(req, timeout=20) as resp:
            return resp.status == 200
    except urllib.error.HTTPError as err:
        if err.code == 404:
            return False
        raise ReleaseError(
            f"Unexpected HTTP {err.code} checking {crate}@{version} on crates.io"
        ) from err
    except urllib.error.URLError as err:
        raise ReleaseError(
            f"Network error checking {crate}@{version} on crates.io: {err.reason}"
        ) from err


def build_publish_command(
    already_published: list[str], dry_run: bool = False
) -> list[str] | None:
    pending = [c for c in PUBLISHABLE_CRATES if c not in already_published]
    if not pending:
        return None
    cmd = ["cargo", "publish", "--workspace", "--locked"]
    if dry_run:
        cmd.append("--dry-run")
    for crate in already_published:
        cmd.extend(["--exclude", crate])
    return cmd


def cmd_publish(root: Path, dry_run: bool) -> None:
    version = check_versions(root / "Cargo.toml")
    already_published = [
        crate
        for crate in PUBLISHABLE_CRATES
        if is_crate_version_published(crate, version)
    ]
    if already_published:
        print(
            f"Skipping already-published v{version} crates: "
            + ", ".join(already_published)
        )
    cmd = build_publish_command(already_published, dry_run=dry_run)
    if cmd is None:
        print(f"All workspace crates are already published at v{version}; nothing to upload.")
        return
    print("Running:", " ".join(cmd))
    subprocess.run(cmd, cwd=root, check=True)


def run_self_test() -> None:
    sample_changelog = f"""# Changelog

All notable changes to this project will be documented in this file.

## [Unreleased]

### Added

- Add new CAT frequency query helper.

## [0.1.0] - 2026-12-23

### Added

- Initial release.

[Unreleased]: {REPO_URL}/compare/v0.1.0...HEAD
[0.1.0]: {REPO_URL}/releases/tag/v0.1.0
"""
    sample_cargo = """[workspace]
members = ["crates/ft891-head"]

[workspace.package]
version = "0.1.0"
edition = "2024"

[workspace.dependencies]
ft891-cat = { version = "0.1.0", path = "crates/ft891-cat", default-features = false }
ft891-head = { version = "0.1.0", path = "crates/ft891-head", default-features = false }
ft891-radiosim = { version = "0.1.0", path = "crates/ft891-radiosim" }
ft891-tft-ui = { version = "0.1.0", path = "crates/ft891-tft-ui" }
"""

    with tempfile.TemporaryDirectory() as tmp:
        tmp_path = Path(tmp)
        cl = tmp_path / "CHANGELOG.md"
        ct = tmp_path / "Cargo.toml"
        cl.write_text(sample_changelog, encoding="utf-8")
        ct.write_text(sample_cargo, encoding="utf-8")

        # 1. Valid changelog + notes extraction selects only requested version.
        notes_010 = extract_notes(cl, "0.1.0")
        assert notes_010 == "### Added\n\n- Initial release.", notes_010

        # 2. Missing release link is rejected.
        bad_missing_link = sample_changelog.replace(
            f"[0.1.0]: {REPO_URL}/releases/tag/v0.1.0\n", ""
        )
        try:
            parse_changelog(bad_missing_link)
            raise AssertionError("Expected missing release link to fail")
        except ReleaseError:
            pass

        # 3. Empty category is rejected.
        bad_empty_cat = sample_changelog.replace(
            "- Initial release.", "### Fixed\n"
        )
        try:
            parse_changelog(bad_empty_cat)
            raise AssertionError("Expected empty category to fail")
        except ReleaseError:
            pass

        # 4. Prepare promotes Unreleased, bumps Cargo.toml, and updates compare links.
        cmd_prepare(tmp_path, "0.2.0", "2027-01-05", run_cargo_update=False)
        assert check_versions(ct) == "0.2.0"
        notes_020 = extract_notes(cl, "0.2.0")
        assert "Add new CAT frequency query helper." in notes_020
        assert "Initial release." not in notes_020
        updated_text = cl.read_text(encoding="utf-8")
        assert f"[Unreleased]: {REPO_URL}/compare/v0.2.0...HEAD" in updated_text
        assert f"[0.2.0]: {REPO_URL}/compare/v0.1.0...v0.2.0" in updated_text
        assert f"[0.1.0]: {REPO_URL}/releases/tag/v0.1.0" in updated_text

        # 5. Publish command builder handles fresh, partial, and complete states.
        assert build_publish_command([]) == [
            "cargo",
            "publish",
            "--workspace",
            "--locked",
        ]
        assert build_publish_command(["ft891-cat", "ft891-head"]) == [
            "cargo",
            "publish",
            "--workspace",
            "--locked",
            "--exclude",
            "ft891-cat",
            "--exclude",
            "ft891-head",
        ]
        assert build_publish_command(list(PUBLISHABLE_CRATES)) is None


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)
    sub.add_parser("check-changelog")
    sub.add_parser("check-versions")
    sub.add_parser("check-tag")
    sub.add_parser("self-test")

    pub_p = sub.add_parser("publish")
    pub_p.add_argument(
        "--dry-run",
        action="store_true",
        help="Pass --dry-run to cargo publish",
    )

    notes_p = sub.add_parser("notes")
    notes_p.add_argument("version")

    prep_p = sub.add_parser("prepare")
    prep_p.add_argument("version")
    prep_p.add_argument(
        "--date",
        default=datetime.date.today().isoformat(),
        help="Release date in YYYY-MM-DD (defaults to today)",
    )
    prep_p.add_argument(
        "--no-lock-update",
        action="store_true",
        help="Skip running `cargo update --workspace`",
    )

    args = parser.parse_args()
    root = Path(__file__).resolve().parent.parent

    try:
        if args.command == "check-changelog":
            cmd_check_changelog(root)
        elif args.command == "check-versions":
            cmd_check_versions(root)
        elif args.command == "check-tag":
            cmd_check_tag(root)
        elif args.command == "notes":
            cmd_notes(root, args.version)
        elif args.command == "prepare":
            cmd_prepare(root, args.version, args.date, not args.no_lock_update)
        elif args.command == "publish":
            cmd_publish(root, dry_run=args.dry_run)
        elif args.command == "self-test":
            run_self_test()
    except ReleaseError as err:
        print(f"error: {err}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
