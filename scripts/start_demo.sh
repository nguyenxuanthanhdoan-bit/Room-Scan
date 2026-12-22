#!/bin/sh
# Start the RoomScan and AutoRoDe interfaces on one loopback origin.
set -eu
demo_root=$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)
if [ ! -x "$demo_root/.venv-t007/bin/python" ]; then
    printf '%s\n' 'Chưa có .venv-t007. Xem docs/local_demo.md để chuẩn bị môi trường.' >&2
    exit 1
fi
if [ ! -f "$demo_root/web/dist/index.html" ]; then
    printf '%s\n' 'Chưa build giao diện. Chạy npm --prefix web ci và npm --prefix web run build.' >&2
    exit 1
fi
auto_root=${AUTORODE_ROOT:-"$demo_root/../AutoRoDe"}
python="$demo_root/.venv-t007/bin/python"
export PYTHONPATH="$demo_root/backend${PYTHONPATH:+:$PYTHONPATH}"
if [ -x "$auto_root/.venv/bin/python" ] && [ -f "$auto_root/formacad/app/main.py" ]; then
    export AUTORODE_ROOT="$(cd "$auto_root" && pwd)"
    mkdir -p "$AUTORODE_ROOT/runs"
    export PYTHONPATH="$AUTORODE_ROOT:$PYTHONPATH"
    export AUTORODE_SCAN_PYTHON="$python" ROOMSCAN_PYTHON="$python"
    export ROOMSCAN_API_URL="http://127.0.0.1:${ROOMSCAN_PORT:-8000}"
    export INTERIOR_STATE="${INTERIOR_STATE:-$AUTORODE_ROOT/runs/project.json}"
    export MPLBACKEND=Agg HF_HUB_OFFLINE=1
    export HF_HOME="$AUTORODE_ROOT/runs/hf"
    export TORCH_HOME="$AUTORODE_ROOT/runs/torch"
    export OLLAMA_MODEL="${OLLAMA_MODEL:-qwen3.5:2b}"
    export OLLAMA_URL="${OLLAMA_URL:-http://127.0.0.1:11439}"
    export OLLAMA_MODELS="$AUTORODE_ROOT/runs/models" OLLAMA_NO_CLOUD=1
    python="$AUTORODE_ROOT/.venv/bin/python"
fi
exec "$python" -m uvicorn app.main:app \
    --host 127.0.0.1 --port "${ROOMSCAN_PORT:-8000}"
