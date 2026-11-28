#!/usr/bin/env bash
# Runs `cargo test` with the given arguments. On failure, the panics and compiler
# errors are also reported as a GitHub Actions annotation, which is readable without
# access to the job log.
set -uo pipefail

log="$(mktemp)"
cargo test "$@" 2>&1 | tee "$log"
status=$?
if [[ $status -ne 0 ]]; then
    summary="$(grep -E -A4 'panicked at|^error(\[|:)|^failures:$' "$log" | head -n 80)"
    # Annotation messages encode newlines and percent signs.
    summary="${summary//'%'/'%25'}"
    summary="${summary//$'\r'/}"
    summary="${summary//$'\n'/'%0A'}"
    echo "::error title=cargo test $*::${summary}"
fi
rm -f "$log"
exit $status
