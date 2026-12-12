#!/usr/bin/env bash
set -euo pipefail
DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$DIR/../../.." && pwd)"

# Prefer the already-synced motor/.venv (PySide6 + pyserial + numpy) for instant offline startup,
# otherwise fall back to uv run.
if [[ -x "$REPO_ROOT/motor/.venv/bin/python" ]]; then
    PYTHONPATH="$DIR" exec "$REPO_ROOT/motor/.venv/bin/python" -m kati_diagnostics.main "$@"
elif command -v uv >/dev/null 2>&1; then
    exec uv run --directory "$DIR" python -m kati_diagnostics.main "$@"
else
    PYTHONPATH="$DIR" exec python3 -m kati_diagnostics.main "$@"
fi
