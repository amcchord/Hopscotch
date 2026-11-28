#!/usr/bin/env bash
# Clean-room CI on this machine. Clones a committed ref of this repository into
# output/ci/ (ignored), uses CI-owned Python environments and the EXAMPLE
# network header, then runs ./scripts/check_project.sh. This is the project's
# CI (there is no hosted CI): run it before every push to main. It proves a
# fresh checkout builds and passes — uncommitted work, local secrets and the
# root .venv/.venv-pio are never used.
# No robot, bridge or network device is contacted.
#
#   ./scripts/ci_local.sh            # test HEAD
#   ./scripts/ci_local.sh main       # any commit-ish
#   HOP_CI_FRESH_ENV=1 ./scripts/ci_local.sh   # rebuild the Python environments too
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
REF="${1:-HEAD}"
WORK="${HOP_CI_DIR:-$ROOT/output/ci}"
SHA="$(git -C "$ROOT" rev-parse --verify "$REF^{commit}")"
SHORT="${SHA:0:9}"
CHECKOUT="$WORK/checkout"
LOG="$WORK/check_project-$SHORT.log"

# Interpreters: the analysis/host-tool environment uses the project venv's base
# (requirements pin Python 3.14-era wheels); PlatformIO 6.1.19 + espressif32
# 6.7.0 require Python 3.10-3.13, so it uses the .venv-pio base. Override with
# HOP_CI_PYTHON / HOP_CI_PIO_PYTHON.
base_of() { [ -x "$1" ] && "$1" -c 'import sys; print(sys._base_executable)'; }
BASE_PYTHON="${HOP_CI_PYTHON:-$(base_of "$ROOT/.venv/bin/python" || true)}"
BASE_PYTHON="${BASE_PYTHON:-python3.14}"
PIO_PYTHON="${HOP_CI_PIO_PYTHON:-$(base_of "$ROOT/.venv-pio/bin/python" || true)}"
PIO_PYTHON="${PIO_PYTHON:-python3.13}"

for tool in git clang++ node "${HOP_LUA_BIN:-lua}" "${HOP_LUAC_BIN:-luac}" "$BASE_PYTHON" "$PIO_PYTHON"; do
    command -v "$tool" >/dev/null 2>&1 || { echo "ci_local: missing required tool: $tool" >&2; exit 2; }
done

mkdir -p "$WORK"
echo "ci_local: commit $SHA ($REF)"

# Fresh checkout of committed content only.
rm -rf "$CHECKOUT"
git clone --quiet --no-hardlinks --no-checkout "$ROOT" "$CHECKOUT"
git -C "$CHECKOUT" checkout --quiet --detach "$SHA"

# CI-owned environments, reused while their inputs are unchanged.
env_stamp() { (cat "$CHECKOUT/requirements-dev.txt"; echo "platformio==6.1.19"; "$BASE_PYTHON" --version; "$PIO_PYTHON" --version) | shasum -a 256 | cut -c1-16; }
STAMP="$(env_stamp)"
if [ "${HOP_CI_FRESH_ENV:-0}" = 1 ] || [ "$(cat "$WORK/env.stamp" 2>/dev/null)" != "$STAMP" ]; then
    echo "ci_local: creating Python environments ($("$BASE_PYTHON" --version); PlatformIO on $("$PIO_PYTHON" --version))"
    rm -rf "$WORK/env-py" "$WORK/env-pio" "$WORK/env.stamp"
    "$BASE_PYTHON" -m venv "$WORK/env-py"
    "$WORK/env-py/bin/python" -m pip install --quiet --disable-pip-version-check -r "$CHECKOUT/requirements-dev.txt"
    "$PIO_PYTHON" -m venv "$WORK/env-pio"
    "$WORK/env-pio/bin/python" -m pip install --quiet --disable-pip-version-check platformio==6.1.19
    echo "$STAMP" > "$WORK/env.stamp"
fi
ln -s "$WORK/env-py" "$CHECKOUT/.venv"
ln -s "$WORK/env-pio" "$CHECKOUT/.venv-pio"

# Example credentials only (CI builds are never deployment artifacts).
cp "$CHECKOUT/src/network_secrets.example.h" "$CHECKOUT/src/network_secrets.h"

echo "ci_local: running ./scripts/check_project.sh (log: $LOG)"
start=$(date +%s)
set +e
(cd "$CHECKOUT" && env -u HOPSCOTCH_API_TOKEN -u HOPSCOTCH_BRIDGE_PORT PATH="$WORK/env-pio/bin:$PATH" \
    ./scripts/check_project.sh) > "$LOG" 2>&1
status=$?
set -e
elapsed=$(( $(date +%s) - start ))
grep -E "^Ran [0-9]+ tests|^(OK|FAILED)|RAM:|Flash:|Project validation passed" "$LOG" | sed 's/^/  /' || true
if [ $status -eq 0 ]; then
    echo "ci_local: PASS $SHORT in ${elapsed}s"
else
    echo "ci_local: FAIL $SHORT (exit $status) after ${elapsed}s; last lines:" >&2
    tail -25 "$LOG" >&2
fi
exit $status
