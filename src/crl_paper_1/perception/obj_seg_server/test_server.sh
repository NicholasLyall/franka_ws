#!/usr/bin/env bash
set -euo pipefail

SERVER_URL="${SERVER_URL:-http://localhost:5000}"

echo "[1/2] Health check"
curl -s "${SERVER_URL}/health"
echo

echo "[2/2] Detect endpoint example request"
TMP_JSON="$(mktemp)"
python3 - <<'PY' > "${TMP_JSON}"
import base64
import json
import numpy as np

rgb = np.zeros((4, 4, 3), dtype=np.uint8)
depth = np.ones((4, 4), dtype=np.float32)

payload = {
    "prompt": "cube",
    "rgb_image": base64.b64encode(rgb.tobytes()).decode("utf-8"),
    "rgb_shape": list(rgb.shape),
    "depth_image": base64.b64encode(depth.tobytes()).decode("utf-8"),
    "depth_shape": list(depth.shape),
}
print(json.dumps(payload))
PY

curl -s -X POST "${SERVER_URL}/detect" \
  -H "Content-Type: application/json" \
  --data @"${TMP_JSON}"
echo

rm -f "${TMP_JSON}"
