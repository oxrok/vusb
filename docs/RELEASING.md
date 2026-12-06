# Releasing

A release is a version in `Cargo.toml`, a dated section of `CHANGELOG.md`,
an annotated `v<version>` tag, a GitHub release, and the `vusb` and
`vusb-cli` crates on crates.io. Publishing the GitHub release starts the
`crates.io` workflow (`.github/workflows/crates.yml`), which publishes both
crates from the tag.

## Where a release comes from

A minor release comes from `main`. A patch release of an older minor
version may come from its maintenance branch, `stable/X.Y`, while `main`
carries what is not released yet: 0.2.2 came from `stable/0.2`. The steps
are the same on either branch; the workflow checks out the tag, so it
publishes what the tag holds, whichever branch it is on.

GitHub runs the workflow as the tagged commit has it. A branch made before
`crates.yml` was on `main` does not have it, and publishing a release
tagged there starts nothing: run the workflow by hand
([crates.io](#4-cratesio)), or bring `crates.yml` to that branch first.

## 1. The release commit

One pull request, `Release <version>`, against the branch the release
comes from:

- `Cargo.toml`: the workspace package's `version`. Both crates take it.
- `vusb-cli/Cargo.toml`: the `vusb` requirement must accept the new
  version, or cargo refuses the path dependency. A patch release can leave
  it (`0.2.1` accepts 0.2.2); a minor release raises it (`0.3.0`). Raise it
  too when `vusb-cli` needs what an older `vusb` does not have.
- `Cargo.lock`: `cargo check`.
- `CHANGELOG.md`: the `Unreleased` entries become
  `## <version> (YYYY-MM-DD)`, with a summary on top.
- `cargo publish --dry-run --locked -p vusb` packages and builds the crate.
  `vusb-cli` cannot be dry-run before that `vusb` is on crates.io.

## 2. The tag

On the merged release commit, an annotated tag, pushed:

```sh
git switch <branch> && git pull --ff-only
git tag -a v<version> -m "vusb <version>"
git push origin v<version>
```

## 3. The GitHub release

A release on that tag, with the version's changelog section as its notes:

```sh
gh release create v<version> --title "vusb <version>" --notes-file <notes>
```

Publishing it, there or on the releases page, starts the `crates.io`
workflow. A draft starts nothing until it is published.

## 4. crates.io

The `crates.io` workflow checks that both crates have the tag's version,
then publishes `vusb` and then `vusb-cli`, which depends on it, through
crates.io's trusted publishing: no token is stored. It runs in the
`crates-io` environment. A crate version cannot be replaced, only yanked.

A version already on crates.io is skipped, so the workflow can always be
run again: Actions, `crates.io`, `Run workflow` on `main`, with the tag
(`v<version>`). It publishes only what is missing. Run on a tag whose
crates are both out (`v0.2.2`), it publishes nothing and shows that
crates.io gives the workflow its tokens.

Without the workflow, from a clean checkout of the tag:

```sh
git switch --detach v<version>
git status --short        # nothing
cargo publish --locked -p vusb
cargo publish --locked -p vusb-cli
```

### Trusted publishing, once per crate

On crates.io, for `vusb` and again for `vusb-cli`: the crate, Settings,
Trusted Publishing, Add, GitHub, with

- Repository owner: `oxrok`
- Repository name: `vusb`
- Workflow filename: `crates.yml`
- Environment: `crates-io`

GitHub creates the `crates-io` environment the first time the workflow
runs. Made beforehand in the repository's settings (Environments), it can
have protection rules, such as a reviewer who approves each publish.

## When something fails

- **The version check.** The tag and `Cargo.toml` disagree, or
  `Cargo.lock` is not up to date. Nothing was published. Fix it in a pull
  request; if the tag is wrong and nothing was published, move it
  (`git push origin :v<version>`, delete it locally, tag again), then run
  the workflow by hand with the tag.
- **The token.** The crate's trusted publishing settings do not match
  this repository, `crates.yml` or `crates-io`. Fix them on crates.io and
  run the workflow by hand with the tag.
- **A publish.** Read the step: a crate that does not build, or crates.io
  refusing it. A crate published before the failure stays and is skipped
  next time. Fix what is wrong (a fix in the tree needs a new version),
  then run the workflow by hand with the tag.
- **crates.io answered something other than 200 or 404.** It was not
  reachable; run the workflow again.
