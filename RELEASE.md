# Release ft891-rs

Push a version tag (`vX.Y.Z`) to publish. That tag is the release approval.
The [Release workflow](.github/workflows/release.yml) verifies that the tagged
commit is on `main`, matches `[workspace.package].version` and all internal
`[workspace.dependencies]` pins, passes full checks and
`cargo publish --dry-run --workspace --locked`, publishes all four library
crates in lockstep to crates.io, and creates the GitHub Release from
[CHANGELOG.md](CHANGELOG.md).

## Crates that ship together

All four publishable library crates share the workspace version in root
[Cargo.toml](Cargo.toml) and publish in dependency order via
`cargo publish --workspace --locked`:

1. `ft891-cat` and `ft891-head` (roots)
2. `ft891-tft-ui` (depends on `ft891-head`) and `ft891-radiosim` (depends on
   `ft891-head` and `ft891-cat`)

`ft891-wasm` and all `examples/*` set `publish = false` and are skipped.

## Prepare a release

Record noteworthy user-visible changes under `## [Unreleased]` in
[CHANGELOG.md](CHANGELOG.md) using [Keep a Changelog](https://keepachangelog.com/en/1.1.0/)
headings (`Added`, `Changed`, `Deprecated`, `Removed`, `Fixed`, `Security`).

1. From a clean checkout on `main`, promote `Unreleased` and bump versions +
   `Cargo.lock`:
   ```sh
   mise run release:prepare -- X.Y.Z
   ```
   Review `CHANGELOG.md`, `Cargo.toml`, and `Cargo.lock` (and update the
   `version = "..."` snippet in `README.md` if the major or minor version
   changed).
2. Run local verification without publishing credentials:
   ```sh
   mise run check
   mise run release:check
   ```
3. Commit and open a PR for the release bump. Merge to `main` after CI passes.
4. When ready to publish, tag the merged commit on `main` as `vX.Y.Z` and push
   **just that tag**:
   ```sh
   jj git fetch --remote origin
   jj tag set --revision main@origin vX.Y.Z
   jj git push --remote origin --tag vX.Y.Z
   ```
   Watch the **Release** workflow in GitHub Actions. Once green, verify all four
   crates on crates.io and their docs.rs build queues.

## One-time `0.1.0` bootstrap and Trusted Publishing setup

crates.io Trusted Publishing (OIDC) can only be configured on crates that
already exist on crates.io. For the initial `0.1.0` publish:

1. Create a GitHub environment named `crates-release` in repository settings and
   restrict its deployment branches/tags to tags matching `v*`.
2. Protect `main`, and add tag rulesets for `v[0-9]*` so only trusted
   maintainers can create release tags and nobody can move or delete them.
3. Publish `0.1.0` once using a short-lived scoped crates.io API token
   (`publish-new` + `publish-update`, scoped to `ft891-*`), either:
   - **Via Actions:** temporarily add `CRATES_BOOTSTRAP_TOKEN` as an environment
     secret on `crates-release`, then push tag `v0.1.0`; **or**
   - **Locally:** run `CARGO_REGISTRY_TOKEN="<token>" cargo publish --workspace --locked`
     from the tagged `main` commit.
4. On crates.io, open **Settings → Trusted Publishing** on each of the four
   crates (`ft891-head`, `ft891-cat`, `ft891-tft-ui`, `ft891-radiosim`) and
   configure:
   - **Repository owner:** `rwjblue`
   - **Repository name:** `ft891-rs`
   - **Workflow filename:** `release.yml`
   - **Environment:** `crates-release`
5. **Revoke** the bootstrap token on crates.io and delete the
   `CRATES_BOOTSTRAP_TOKEN` GitHub environment secret (if created). Every
   subsequent `vX.Y.Z` tag automatically authenticates via OIDC with no stored
   secrets.

## Retry safely

If a release run fails partway through, **rerun the failed GitHub Actions
workflow on the same tag** — never move the tag or try to replace a published
version. `scripts/release.py publish` checks crates.io and passes `--exclude`
for any crates whose version is already published (skipping upload completely
if all four are live), and the `release-notes` job skips creating the GitHub
Release if it already exists.
