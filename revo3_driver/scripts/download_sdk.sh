#!/bin/bash
set -e

# BrainCo Revo3 v2 SDK downloader for revo3_driver.
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PKG_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
VENDOR_DIR="${PKG_DIR}/vendor"
DIST_DIR="${VENDOR_DIR}/dist"
VERSION_FILE="${VENDOR_DIR}/VERSION"

read -r DEFAULT_SDK_VERSION < "${SCRIPT_DIR}/sdk-version.txt"
SDK_VERSION="${BRAINCO_REVO3_SDK_VERSION:-${DEFAULT_SDK_VERSION}}"
BASE_URL="${BRAINCO_REVO3_SDK_BASE_URL:-https://app.brainco.cn/universal/bc-revo3-sdk/libs/${SDK_VERSION}}"

echo_y() { echo -e "\033[1;33m$*\033[0m"; }
echo_g() { echo -e "\033[0;32m$*\033[0m"; }
echo_r() { echo -e "\033[0;31m$*\033[0m"; }

pinned_sha256() {
  local version="$1"
  local platform="$2"
  case "${version}:${platform}" in
    "v2.3.7:linux")
      echo "4c127d9c90c0261fcf8407b34877b3c1f1d53af24e9446da11da5b2337c614ff"
      ;;
    "v2.3.7:linux-arm64")
      echo "a56434cb1e398bbaafb8d988968b2aeafabccd225f20dce2676632815e1d333c"
      ;;
    *)
      return 1
      ;;
  esac
}

compute_sha256() {
  local file_path="$1"
  if command -v sha256sum >/dev/null 2>&1; then
    sha256sum "$file_path" | awk '{print $1}'
  elif command -v shasum >/dev/null 2>&1; then
    shasum -a 256 "$file_path" | awk '{print $1}'
  else
    echo_r "Error: sha256sum or shasum is required to verify the SDK archive."
    return 1
  fi
}

OS_TYPE="$(uname -s)"
ARCH="$(uname -m)"
echo_y "Detected: OS=${OS_TYPE}, ARCH=${ARCH}"

case "$OS_TYPE" in
  Linux)
    if [[ "$ARCH" == "aarch64" || "$ARCH" == "arm64" ]]; then
      PLATFORM="linux-arm64"
    else
      PLATFORM="linux"
    fi
    LIB_RELATIVE_PATH="shared/linux/libbc_revo3_sdk.so"
    ;;
  Darwin)
    PLATFORM="mac"
    LIB_RELATIVE_PATH="shared/mac/libbc_revo3_sdk.dylib"
    ;;
  MSYS_NT*|MINGW*)
    PLATFORM="win"
    LIB_RELATIVE_PATH="shared/win/bc_revo3_sdk.dll"
    ;;
  *)
    echo_r "Unsupported OS: ${OS_TYPE}"
    exit 1
    ;;
esac

if [ -n "${BRAINCO_REVO3_SDK_SHA256:-}" ]; then
  EXPECTED_SHA256="${BRAINCO_REVO3_SDK_SHA256}"
elif EXPECTED_SHA256="$(pinned_sha256 "${SDK_VERSION}" "${PLATFORM}")"; then
  :
else
  echo_r "Error: no pinned SHA-256 checksum for ${SDK_VERSION} (${PLATFORM})."
  echo_r "Set BRAINCO_REVO3_SDK_SHA256 explicitly when testing an unpinned SDK version or platform."
  exit 1
fi

if [ -f "$VERSION_FILE" ] && grep -F --quiet "$SDK_VERSION" "$VERSION_FILE" &&
   [ -f "${DIST_DIR}/include/revo3-sdk.h" ] &&
   [ -f "${DIST_DIR}/include/revo3/revo3.hpp" ] &&
   [ -f "${DIST_DIR}/${LIB_RELATIVE_PATH}" ]; then
  echo_y "[revo3_driver SDK] ${SDK_VERSION} already installed."
  cat "$VERSION_FILE"
  exit 0
fi

ZIP_NAME="bc_revo3_sdk_${SDK_VERSION}_${PLATFORM}.zip"
ZIP_PATH="${SCRIPT_DIR}/${ZIP_NAME}"
DOWNLOAD_URL="${BASE_URL}/${PLATFORM}.zip"

mkdir -p "$VENDOR_DIR"
echo_y "[revo3_driver SDK] Downloading ${SDK_VERSION} from ${DOWNLOAD_URL}"
if command -v curl >/dev/null 2>&1; then
  curl --fail --location --progress-bar -o "$ZIP_PATH" "$DOWNLOAD_URL"
elif command -v wget >/dev/null 2>&1; then
  wget -q --show-progress -O "$ZIP_PATH" "$DOWNLOAD_URL"
else
  echo_r "Error: curl or wget is required."
  exit 1
fi

ACTUAL_SHA256="$(compute_sha256 "$ZIP_PATH")"
if [ "$ACTUAL_SHA256" != "$EXPECTED_SHA256" ]; then
  echo_r "Error: SHA-256 mismatch for ${ZIP_NAME}."
  echo_r "  expected: ${EXPECTED_SHA256}"
  echo_r "  actual  : ${ACTUAL_SHA256}"
  rm -f "$ZIP_PATH"
  exit 1
fi
echo_g "[revo3_driver SDK] SHA-256 verified: ${ACTUAL_SHA256}"

if ! unzip -tq "$ZIP_PATH" >/dev/null; then
  echo_r "Error: downloaded SDK archive is invalid."
  rm -f "$ZIP_PATH"
  exit 1
fi

rm -rf "$DIST_DIR" "${VENDOR_DIR}/licenses" "${VENDOR_DIR}/BUILD_MANIFEST.json" "${VENDOR_DIR}/LICENSE" "${VENDOR_DIR}/__MACOSX"
unzip -o -q "$ZIP_PATH" -d "$VENDOR_DIR"
rm -f "$ZIP_PATH"
rm -rf "${VENDOR_DIR}/__MACOSX" "${DIST_DIR}/__MACOSX"

if [ ! -f "${DIST_DIR}/include/revo3-sdk.h" ] ||
   [ ! -f "${DIST_DIR}/include/revo3/revo3.hpp" ]; then
  echo_r "ERROR: Revo3 v2 headers were not found after extraction."
  exit 1
fi

if [ ! -f "${DIST_DIR}/${LIB_RELATIVE_PATH}" ]; then
  echo_r "ERROR: SDK library not found at ${DIST_DIR}/${LIB_RELATIVE_PATH}"
  exit 1
fi

echo "${SDK_VERSION} ($(date '+%Y-%m-%d'))" > "$VERSION_FILE"
echo_g "[revo3_driver SDK] ${SDK_VERSION} installed successfully."
echo_g "  C header   : ${DIST_DIR}/include/revo3-sdk.h"
echo_g "  C++ header : ${DIST_DIR}/include/revo3/revo3.hpp"
echo_g "  Library    : ${DIST_DIR}/${LIB_RELATIVE_PATH}"
