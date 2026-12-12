# Release

A tag `v*` on GitHub starts `.github/workflows/release.yml`: format, lints and
tests on Linux, packages for Linux and Windows with a test run of an example
each, then a GitHub release with the packages and `SHA256SUMS`. A tag with a
suffix (`v0.1.0-beta.1`) becomes a pre-release; the part before the suffix must
be the version in `Cargo.toml`. The text comes from `docs/RELEASE_NOTES.md`.
Trial without a release (tests and packages only): Actions → release → Run
workflow, or a push to the branch `ci` (`git push --force origin main:ci`).

## Access to rust-fea (once)

The eigen solver comes from the private repository `twuerfl/rust-fea`. The
workflow reads it with a deploy key:

1. `ssh-keygen -t ed25519 -N "" -C mulabit-ci -f mulabit-ci`
2. Repository `rust-fea` → Settings → Deploy keys → Add: content of
   `mulabit-ci.pub`, **without** write access.
3. Repository `mulabit` → Settings → Secrets and variables → Actions → New
   repository secret `RUST_FEA_DEPLOY_KEY`: content of `mulabit-ci`.
4. Delete both files.

The secret must be the private key with its lines `BEGIN` and `END`. Line ends
lost by copy and paste are restored; the output of `base64 -w0 mulabit-ci` (one
line) works too. The step "Read access to rust-fea" checks the key, prints its
fingerprint (the one shown under Deploy keys) and tries the access.

## Licences of the libraries

`.github/third-party-licenses.py` lists the libraries linked into the programs,
stops the workflow at a licence that is not on its list, and writes
`THIRD-PARTY-LICENSES.txt` for the packages. Check before a new dependency:
`python3 .github/third-party-licenses.py x86_64-unknown-linux-gnu`. The fields
of `Cargo.toml` are compared; what a library carries beyond them (`faer`: ported
algorithms under MPL-2.0 and BSD) is in the collected texts.
