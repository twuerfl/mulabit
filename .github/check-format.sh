#!/bin/bash
# Format check of every tracked Rust file on its own: `cargo fmt` follows the
# test modules that are not part of the public repository and stops there.
set -uo pipefail
bad=0
while IFS= read -r file; do
  if ! rustfmt --edition 2021 < "$file" | cmp -s - "$file"; then
    echo "not formatted: $file"
    bad=1
  fi
done < <(git ls-files '*.rs')
exit $bad
