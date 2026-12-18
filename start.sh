#!/usr/bin/env bash
set -e
cd "$(dirname "$0")"
PORT="${AETHER_PORT:-8765}"
echo "======================================================"
echo "  AetherRCS PRO — Industrial AGV/AMR Dispatch System"
echo "  URL: http://localhost:${PORT}"
echo "======================================================"
exec python3 -m backend.server
