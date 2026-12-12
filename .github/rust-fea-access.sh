#!/bin/bash
# Gives git (and with it cargo) read access to twuerfl/rust-fea on a runner:
# deploy key from $DEPLOY_KEY, host key of github.com pinned. Line ends of the
# key that were lost or changed by copy and paste are restored; the key may
# also be given as one line of base64 (`base64 -w0 mulabit-ci`).
# --key-only: write and check the key, no connection (local test).
set -euo pipefail

fail() {
  echo "::error::$1 (docs/RELEASE.md)"
  exit 1
}

key="${DEPLOY_KEY:-}"
[ -n "$key" ] || fail "secret RUST_FEA_DEPLOY_KEY is missing or empty"
begin="-----BEGIN OPENSSH PRIVATE KEY-----"
end="-----END OPENSSH PRIVATE KEY-----"
case "$key" in
  "ssh-"*) fail "the secret holds the public key, it must be the private one" ;;
  *"$begin"*) ;;
  *) key=$(printf '%s' "$key" | tr -d '[:space:]' | base64 -d 2>/dev/null | tr -d '\0') ||
       fail "the secret is neither a private key nor base64 of one" ;;
esac
case "$key" in
  *"$begin"*"$end"*) ;;
  *) fail "the secret has no complete key (lines BEGIN and END)" ;;
esac
body="${key#*"$begin"}"
body="${body%%"$end"*}"
# "\n" written as two characters, then every kind of white space
body=$(printf '%s' "${body//\\n/}" | tr -d '[:space:]')

mkdir -p ~/.ssh
chmod 700 ~/.ssh
rm -f ~/.ssh/rust_fea
(umask 077; { echo "$begin"; printf '%s\n' "$body" | fold -w 70; echo "$end"; } > ~/.ssh/rust_fea)
ssh-keygen -y -P "" -f ~/.ssh/rust_fea > ~/.ssh/rust_fea.pub 2>/dev/null ||
  fail "the private key is damaged or has a passphrase"
# the fingerprint is public; compare with rust-fea, Settings, Deploy keys
echo "key: $(ssh-keygen -l -f ~/.ssh/rust_fea.pub)"
[ "${1:-}" != "--key-only" ] || exit 0

echo "github.com ssh-ed25519 AAAAC3NzaC1lZDI1NTE5AAAAIOMqqnkVzrm0SdG6UOoqKLsabgH5C9okWi0dh2l9GKJl" > ~/.ssh/rust_fea_hosts
git config --global core.sshCommand \
  "ssh -i ~/.ssh/rust_fea -o IdentitiesOnly=yes -o UserKnownHostsFile=~/.ssh/rust_fea_hosts"
git ls-remote ssh://git@github.com/twuerfl/rust-fea.git HEAD > /dev/null ||
  fail "GitHub refuses the key: add the public half as deploy key of rust-fea"
echo "read access to rust-fea: ok"
