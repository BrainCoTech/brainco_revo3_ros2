#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PKG_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"

VITAI_VERSION="${VITAI_SDK_VERSION:-1.0.16}"
PYTHON_BIN="${VITAI_PYTHON_BIN:-python3}"

PY_DIR="${PKG_DIR}/vendor/dist/py"
WHEEL_DIR="${PY_DIR}/wheels"
SITE_DIR="${PY_DIR}/site-packages"

VERSION_FILE="${PY_DIR}/VERSION"
LOCK_FILE="${PY_DIR}/requirements.lock.txt"

REPO="ViTai-Tech/ViTai-SDK-Release"


# ----------------------------------------------------------
# 1. Check / install basic system dependencies
# ----------------------------------------------------------

APT_PACKAGES=()

if ! command -v curl >/dev/null 2>&1; then
    APT_PACKAGES+=("curl")
fi

if ! command -v v4l2-ctl >/dev/null 2>&1; then
    APT_PACKAGES+=("v4l-utils")
fi

if [[ ! -f /etc/ssl/certs/ca-certificates.crt ]]; then
    APT_PACKAGES+=("ca-certificates")
fi

if [[ ${#APT_PACKAGES[@]} -gt 0 ]]; then
    echo "[ViTai] Installing missing system dependencies..."
    sudo apt-get update
    sudo apt-get install -y "${APT_PACKAGES[@]}"
fi


# ----------------------------------------------------------
# 2. Check Python
# ----------------------------------------------------------

if ! command -v "${PYTHON_BIN}" >/dev/null 2>&1; then
    echo "[ViTai] Python not found:"
    echo "  ${PYTHON_BIN}"
    exit 1
fi

PYTHON_BIN="$(command -v "${PYTHON_BIN}")"

PYTHON_VERSION="$(
    "${PYTHON_BIN}" -c \
        'import sys; print(f"{sys.version_info.major}.{sys.version_info.minor}")'
)"

case "${PYTHON_VERSION}" in
    3.9|3.10|3.11|3.12)
        ;;
    *)
        echo "[ViTai] Unsupported Python version:"
        echo "  ${PYTHON_VERSION}"
        echo
        echo "[ViTai] Supported versions:"
        echo "  3.9, 3.10, 3.11, 3.12"
        exit 1
        ;;
esac

echo "[ViTai] Python:"
echo "  ${PYTHON_BIN}"
echo "  $("${PYTHON_BIN}" --version)"


# ----------------------------------------------------------
# 3. Check pip
# ----------------------------------------------------------

if ! "${PYTHON_BIN}" -m pip --version >/dev/null 2>&1; then
    echo "[ViTai] pip is not available for:"
    echo "  ${PYTHON_BIN}"
    exit 1
fi

echo "[ViTai] pip:"
echo "  $("${PYTHON_BIN}" -m pip --version)"


# ----------------------------------------------------------
# 4. Detect platform architecture
# ----------------------------------------------------------

OS_TYPE="$(uname -s)"
RAW_ARCH="$(uname -m)"

if [[ "${OS_TYPE}" != "Linux" ]]; then
    echo "[ViTai] Unsupported OS:"
    echo "  ${OS_TYPE}"
    echo
    echo "[ViTai] This script currently supports Linux only."
    exit 1
fi

case "${RAW_ARCH}" in
    x86_64|amd64)
        ARCH="x86_64"
        ;;
    aarch64|arm64)
        ARCH="aarch64"
        ;;
    *)
        echo "[ViTai] Unsupported architecture:"
        echo "  ${RAW_ARCH}"
        exit 1
        ;;
esac

echo "[ViTai] Platform:"
echo "  OS:   Linux"
echo "  ARCH: ${ARCH}"


# ----------------------------------------------------------
# 5. Prepare directories
# ----------------------------------------------------------

mkdir -p "${WHEEL_DIR}"
mkdir -p "${SITE_DIR}"


# ----------------------------------------------------------
# 6. Query GitHub Release
# ----------------------------------------------------------

API="https://api.github.com/repos/${REPO}/releases/tags/${VITAI_VERSION}"

echo "[ViTai] Querying release:"
echo "  ${VITAI_VERSION}"

RELEASE_JSON="$(
    curl \
        -fsSL \
        -H "Accept: application/vnd.github+json" \
        "${API}"
)"


# ----------------------------------------------------------
# 7. Select Linux wheel for current architecture
# ----------------------------------------------------------

WHEEL_INFO="$(
    RELEASE_JSON="${RELEASE_JSON}" \
    ARCH="${ARCH}" \
    "${PYTHON_BIN}" - <<'PY'
import json
import os
import sys

data = json.loads(os.environ["RELEASE_JSON"])
arch = os.environ["ARCH"]

matches = []

for asset in data.get("assets", []):
    name = asset.get("name", "")
    url = asset.get("browser_download_url", "")

    lower = name.lower()

    # Must be a Python wheel.
    if not lower.endswith(".whl"):
        continue

    # Must be ViTai SDK.
    if "pyvitaisdk" not in lower:
        continue

    # Must be Linux.
    if "linux" not in lower:
        continue

    # Must match current CPU architecture.
    if arch == "x86_64":
        if "x86_64" not in lower:
            continue

    elif arch == "aarch64":
        if "aarch64" not in lower:
            continue

    matches.append((name, url))


if len(matches) != 1:
    print(
        f"[ViTai] Expected exactly one Linux wheel for {arch}, "
        f"found {len(matches)}",
        file=sys.stderr
    )

    print(
        "[ViTai] Release assets:",
        file=sys.stderr
    )

    for asset in data.get("assets", []):
        print(
            f"  {asset.get('name', '')}",
            file=sys.stderr
        )

    sys.exit(1)


wheel_name, wheel_url = matches[0]

print(wheel_name)
print(wheel_url)
PY
)"

WHEEL_NAME="$(printf '%s\n' "${WHEEL_INFO}" | sed -n '1p')"
WHEEL_URL="$(printf '%s\n' "${WHEEL_INFO}" | sed -n '2p')"

if [[ -z "${WHEEL_NAME}" || -z "${WHEEL_URL}" ]]; then
    echo "[ViTai] Failed to determine wheel information."
    exit 1
fi

WHEEL_PATH="${WHEEL_DIR}/${WHEEL_NAME}"

echo "[ViTai] Selected wheel:"
echo "  ${WHEEL_NAME}"


# ----------------------------------------------------------
# 8. Download wheel
# ----------------------------------------------------------

if [[ -f "${WHEEL_PATH}" ]]; then
    echo "[ViTai] Wheel already downloaded:"
    echo "  ${WHEEL_PATH}"
else
    echo "[ViTai] Downloading wheel..."

    curl \
        -fL \
        --progress-bar \
        -o "${WHEEL_PATH}" \
        "${WHEEL_URL}"

    echo "[ViTai] Download complete:"
    echo "  ${WHEEL_PATH}"
fi


# ----------------------------------------------------------
# 9. Skip reinstall if same SDK version already works
# ----------------------------------------------------------

if [[ -f "${VERSION_FILE}" ]] &&
   grep -Fq "Version: ${VITAI_VERSION}" "${VERSION_FILE}" &&
   PYTHONPATH="${SITE_DIR}" \
       "${PYTHON_BIN}" \
       -c "import pyvitaisdk" \
       >/dev/null 2>&1; then

    echo
    echo "[ViTai] SDK ${VITAI_VERSION} is already installed."
    echo "[ViTai] Nothing to do."
    exit 0
fi


# ----------------------------------------------------------
# 10. Clean previous vendored packages
# ----------------------------------------------------------

echo "[ViTai] Cleaning previous vendored packages..."

rm -rf "${SITE_DIR}"
mkdir -p "${SITE_DIR}"


# ----------------------------------------------------------
# 11. Install SDK and Python dependencies
# ----------------------------------------------------------

echo "[ViTai] Installing SDK and dependencies..."
echo "[ViTai] Target:"
echo "  ${SITE_DIR}"

"${PYTHON_BIN}" -m pip install \
    --target "${SITE_DIR}" \
    "${WHEEL_PATH}"


# ----------------------------------------------------------
# 12. Verify installation
# ----------------------------------------------------------

echo "[ViTai] Verifying installation..."

PYTHONPATH="${SITE_DIR}" \
"${PYTHON_BIN}" - <<'PY'
import sys
import pyvitaisdk

print()
print("[ViTai] Python executable:")
print(f"  {sys.executable}")

print("[ViTai] Python version:")
print(f"  {sys.version.split()[0]}")

print("[ViTai] pyvitaisdk:")
print(f"  {pyvitaisdk}")

print()
print("[ViTai] import pyvitaisdk OK")
PY


# ----------------------------------------------------------
# 13. Save vendored dependency versions
# ----------------------------------------------------------

"${PYTHON_BIN}" -m pip freeze \
    --path "${SITE_DIR}" \
    > "${LOCK_FILE}"


# ----------------------------------------------------------
# 14. Save SDK version information
# ----------------------------------------------------------

cat > "${VERSION_FILE}" <<EOF
ViTai SDK
Version: ${VITAI_VERSION}
Platform: Linux
Architecture: ${ARCH}
Python: $(${PYTHON_BIN} --version 2>&1)
Python executable: ${PYTHON_BIN}
Wheel: ${WHEEL_NAME}
EOF


# ----------------------------------------------------------
# 15. Done
# ----------------------------------------------------------

echo
echo "=================================================="
echo " ViTai SDK installed successfully"
echo "=================================================="
echo
echo "SDK version:"
echo "  ${VITAI_VERSION}"
echo
echo "Python:"
echo "  ${PYTHON_BIN}"
echo
echo "Python version:"
echo "  ${PYTHON_VERSION}"
echo
echo "Wheel:"
echo "  ${WHEEL_PATH}"
echo
echo "Packages:"
echo "  ${SITE_DIR}"
echo
echo "Dependency lock:"
echo "  ${LOCK_FILE}"
echo
echo "Version file:"
echo "  ${VERSION_FILE}"
echo
echo "Test command:"
echo "  PYTHONPATH=\"${SITE_DIR}\" ${PYTHON_BIN} -c 'import pyvitaisdk; print(pyvitaisdk)'"
echo