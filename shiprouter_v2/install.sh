#!/usr/bin/env bash
# ShipRouter v2 — Jetson Orin Nano environment bootstrap
#
# Creates a venv that inherits system TensorRT, then installs torch +
# torchvision from NVIDIA's Jetson aarch64 wheel index, and the rest of
# the Python deps from PyPI.
#
# Target: JetPack 6.2 (L4T R36.5), CUDA 12.6, TensorRT 10.3, Python 3.10.
#
# Usage:
#   ./install.sh                       # default JP6/cu126 wheels
#   TORCH_INDEX=<url> ./install.sh     # override wheel index
#   PYTORCH_WHL=<path-or-url> \
#   TORCHVISION_WHL=<path-or-url> \
#       ./install.sh                   # install specific wheels by file/URL
#
set -euo pipefail

HERE="$(cd "$(dirname "$0")" && pwd)"
cd "$HERE"

# --- Sanity: verify we are on Jetson with TRT available ---------------------
if ! python3 -c "import tensorrt" >/dev/null 2>&1; then
    echo "ERROR: tensorrt python bindings not found in system Python." >&2
    echo "Install JetPack TensorRT first: sudo apt install python3-libnvinfer*" >&2
    exit 1
fi
echo "[ok] system TensorRT: $(python3 -c 'import tensorrt; print(tensorrt.__version__)')"

# --- 1. venv with system-site-packages so TRT bindings are visible ---------
if [ ! -d venv ]; then
    echo "[*] creating venv (with --system-site-packages for tensorrt)"
    python3 -m venv venv --system-site-packages
fi
# shellcheck disable=SC1091
source venv/bin/activate

python -m pip install --upgrade pip wheel

# --- 2. PyTorch (NVIDIA Jetson wheel for sm_87 / Orin) ----------------------
# The official torch wheels on download.pytorch.org/whl/cu126 are built for
# SBSA (sm_90+) and FAIL on Orin with "no kernel image is available for
# execution on the device". We need NVIDIA's Jetson-tuned wheel.
#
# JP6.2 ships CUDA 12.6, same as JP6.1, so the JP6.1 wheel works on JP6.2.
# Source: https://developer.download.nvidia.com/compute/redist/jp/v61/pytorch/
PYTORCH_WHL="${PYTORCH_WHL:-https://developer.download.nvidia.com/compute/redist/jp/v61/pytorch/torch-2.5.0a0+872d972e41.nv24.08.17622132-cp310-cp310-linux_aarch64.whl}"

if ! python -c "import torch" >/dev/null 2>&1; then
    echo "[*] installing Jetson torch from $PYTORCH_WHL"
    pip install --no-cache-dir "$PYTORCH_WHL"
else
    echo "[ok] torch already present: $(python -c 'import torch;print(torch.__version__)')"
fi

# The Jetson torch wheel was built against numpy < 2 and requires cuSPARSE-LT.
pip install 'numpy<2'
pip install nvidia-cusparselt-cu12

# Make pip-installed cuSPARSE-LT discoverable from this venv.
_CUSPARSELT_LIB="$VIRTUAL_ENV/lib/python3.10/site-packages/nvidia/cusparselt/lib"
export LD_LIBRARY_PATH="${_CUSPARSELT_LIB}${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
if ! grep -q 'CUSPARSELT_LIB' "$VIRTUAL_ENV/bin/activate"; then
    cat >> "$VIRTUAL_ENV/bin/activate" <<'EOF'

# --- shiprouter_v2: make pip-installed CUDA libs (cusparseLt) discoverable ---
_CUSPARSELT_LIB="$VIRTUAL_ENV/lib/python3.10/site-packages/nvidia/cusparselt/lib"
if [ -d "$_CUSPARSELT_LIB" ]; then
    export LD_LIBRARY_PATH="$_CUSPARSELT_LIB${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
fi
EOF
fi

# torchvision: PyPI wheels are ABI-incompatible with NVIDIA's Jetson torch.
# Use the wheel we pre-built and stashed in vendor/, or build from source.
TORCHVISION_VERSION="${TORCHVISION_VERSION:-0.20.0}"
VENDOR_TV_WHL="$HERE/vendor/torchvision-${TORCHVISION_VERSION}-cp310-cp310-linux_aarch64.whl"

if ! python -c "import torchvision; from torchvision.ops import nms" >/dev/null 2>&1; then
    if [ -f "$VENDOR_TV_WHL" ]; then
        echo "[*] installing torchvision from vendored wheel $VENDOR_TV_WHL"
        pip install --no-deps --force-reinstall "$VENDOR_TV_WHL"
    else
        echo "[*] building torchvision==${TORCHVISION_VERSION} from source (this takes ~15 min)"
        BUILD_DIR="$(mktemp -d)"
        git clone --depth 1 --branch "v${TORCHVISION_VERSION}" \
            https://github.com/pytorch/vision "$BUILD_DIR/vision"
        (
            cd "$BUILD_DIR/vision"
            TORCH_CUDA_ARCH_LIST="8.7" FORCE_CUDA=1 \
            BUILD_VERSION="${TORCHVISION_VERSION}" MAX_JOBS=4 \
                python setup.py bdist_wheel
            mkdir -p "$HERE/vendor"
            cp dist/torchvision-*.whl "$HERE/vendor/"
        )
        pip install --no-deps --force-reinstall "$HERE/vendor"/torchvision-*.whl
    fi
else
    echo "[ok] torchvision already present: $(python -c 'import torchvision;print(torchvision.__version__)')"
fi

# --- 3. Verify CUDA is actually visible to torch ----------------------------
python - <<'PY'
import torch
print(f"[ok] torch={torch.__version__}  cuda={torch.version.cuda}  available={torch.cuda.is_available()}")
if not torch.cuda.is_available():
    raise SystemExit("torch.cuda.is_available() == False — wrong wheel for this Jetson")
print(f"[ok] device: {torch.cuda.get_device_name(0)}")
PY

# --- 4. Everything else from requirements.txt ------------------------------
pip install -r requirements.txt

# --- 5. Final sanity check --------------------------------------------------
python - <<'PY'
import tensorrt, torch, ultralytics
print("---")
print(f"tensorrt    {tensorrt.__version__}")
print(f"torch       {torch.__version__}  (cuda {torch.version.cuda})")
print(f"ultralytics {ultralytics.__version__}")
print("---")
print("env ready: source venv/bin/activate")
PY
