#!/usr/bin/env bash
# RasPutWin - Reproducible Native ARM64 UEFI + EL3 fTPM 2.0 Firmware CI Builder & Verifier
# SPDX-License-Identifier: BSD-2-Clause-Patent
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
FW_DIR="${REPO_ROOT}/firmware"
UPSTREAM_CACHE="${UPSTREAM_CACHE:-${HOME}/.cache/rasputwin-edk2}"
WORK_DIR="${WORK_DIR:-$(mktemp -d /tmp/rasputwin-uefi-XXXXXX)}"
OUT_STAGE="${OUT_STAGE:-${FW_DIR}/out}"

source "${FW_DIR}/uefi-src/UPSTREAM_COMMITS.env"

echo "=== [1/5] Building bare-metal EL3 Firmware TPM 2.0 (libftpm_el3.a) ==="
"${FW_DIR}/ftpm-el3/build_ftpm_el3.sh"
test -s "${FW_DIR}/ftpm-el3/libftpm_el3.a"

echo "=== [2/5] Preparing pinned EDK2 / edk2-platforms / edk2-non-osi trees (${UPSTREAM_CACHE}) ==="
mkdir -p "${UPSTREAM_CACHE}" "${WORK_DIR}"

sync_pinned_repo() {
    local name="$1"
    local url="$2"
    local sha="$3"
    local with_submodules="${4:-0}"
    local cache_repo="${UPSTREAM_CACHE}/${name}"

    if [ ! -d "${cache_repo}/.git" ]; then
        echo "  Cloning ${name} (${url})..."
        git clone --filter=blob:none "${url}" "${cache_repo}"
    fi

    local cur_sha
    cur_sha="$(git -C "${cache_repo}" rev-parse HEAD 2>/dev/null || true)"
    if [ "${cur_sha}" != "${sha}" ]; then
        echo "  Checking out pinned ${name} @ ${sha}..."
        git -C "${cache_repo}" fetch --depth=1 origin "${sha}" || git -C "${cache_repo}" fetch origin
        git -C "${cache_repo}" checkout --force "${sha}"
    fi
    local verified_sha
    verified_sha="$(git -C "${cache_repo}" rev-parse HEAD)"
    if [ "${verified_sha}" != "${sha}" ]; then
        echo "FATAL: ${name} commit mismatch! Expected ${sha}, got ${verified_sha}" >&2
        exit 1
    fi
    if [ "${with_submodules}" = "1" ]; then
        # Point SubhookLib at Tianocore's official mirror (Zeex/subhook upstream URL was retired)
        git -C "${cache_repo}" submodule init
        git -C "${cache_repo}" config \
            submodule.UnitTestFrameworkPkg/Library/SubhookLib/subhook.url \
            "https://github.com/tianocore/edk2-subhook.git"
        git -C "${cache_repo}" submodule update --depth=1 \
            || git -C "${cache_repo}" submodule update
    fi
    echo "  Verified ${name} @ ${verified_sha}"

    rsync -a --delete --exclude='.git' "${cache_repo}/" "${WORK_DIR}/${name}/"
}

sync_pinned_repo "edk2"           "${EDK2_REPO}"           "${EDK2_COMMIT}"           1
sync_pinned_repo "edk2-platforms" "${EDK2_PLATFORMS_REPO}" "${EDK2_PLATFORMS_COMMIT}" 0
sync_pinned_repo "edk2-non-osi"   "${EDK2_NON_OSI_REPO}"   "${EDK2_NON_OSI_COMMIT}"   0

# Overlay RasPutWin RPi5 ACPI / SpiFlashFvbRuntimeDxe / fTPM SMC / SMBIOS modules
cp -a "${FW_DIR}/uefi-src/"* "${WORK_DIR}/"
# Copy third_party/arm-trusted-firmware into isolated WORK_DIR so repo working tree stays clean
cp -a "${FW_DIR}/third_party/arm-trusted-firmware" "${WORK_DIR}/arm-trusted-firmware-src"
if [ -d "${FW_DIR}/uefi-src/arm-trusted-firmware" ]; then
    cp -a "${FW_DIR}/uefi-src/arm-trusted-firmware/"* "${WORK_DIR}/arm-trusted-firmware-src/"
fi

echo "=== [3/5] Compiling TF-A BL31 (with ftpm-el3) + EDK2 RPi5 RELEASE ==="
pushd "${WORK_DIR}" >/dev/null
export TFA_SRC_DIR="${WORK_DIR}/arm-trusted-firmware-src"
export FTPM_EL3_LIB="${FW_DIR}/ftpm-el3/libftpm_el3.a"
chmod +x ./build.sh
./build.sh --model 5
popd >/dev/null

echo "=== [4/5] Compiling first-party nospi10.dtbo & verifying RPI_EFI.fd / config.txt invariants ==="
mkdir -p "${OUT_STAGE}/overlays"
dtc -@ -I dts -O dtb -o "${OUT_STAGE}/overlays/nospi10.dtbo" "${FW_DIR}/overlays/nospi10.dts"

BUILT_FD="${WORK_DIR}/RPI_EFI.fd"
if [ ! -s "${BUILT_FD}" ]; then
    echo "FATAL: RPI_EFI.fd was not generated at ${BUILT_FD}" >&2
    exit 1
fi

FD_SIZE="$(stat -c%s "${BUILT_FD}" 2>/dev/null || stat -f%z "${BUILT_FD}")"
echo "  Built RPI_EFI.fd size: ${FD_SIZE} bytes"
if [ "${FD_SIZE}" -lt 1048576 ] || [ "${FD_SIZE}" -gt 4194304 ]; then
    echo "FATAL: Unexpected RPI_EFI.fd size: ${FD_SIZE} bytes" >&2
    exit 1
fi

# Verify EDK2 Firmware Volume '_FVH' signature exists inside RPI_EFI.fd and nospi10.dtbo FDT header
python3 - "${BUILT_FD}" "${OUT_STAGE}/overlays/nospi10.dtbo" "${OUT_STAGE}/config.txt" << 'PY'
import struct, sys

fd_path, dtbo_path, cfg_path = sys.argv[1:4]
fd = open(fd_path, "rb").read()
assert b"_FVH" in fd, "Missing EDK2 _FVH Firmware Volume signature in RPI_EFI.fd!"
assert b"RasPutWin" in fd or b"RPi5" in fd or len(fd) >= 0x1F0000, "Unexpected RPI_EFI.fd layout!"

blob = open(dtbo_path, "rb").read()
magic, total_sz = struct.unpack(">II", blob[:8])
assert magic == 0xD00DFEED, f"Invalid FDT magic in {dtbo_path}: 0x{magic:08X}"
assert total_sz == len(blob), f"FDT size mismatch in {dtbo_path}: header={total_sz} actual={len(blob)}"
assert b"spi10\x00" in blob, f"Missing spi10 fixup in {dtbo_path}"

cfg = open(cfg_path, "r", encoding="utf-8").read()
for req in ("armstub=RPI_EFI.fd", "device_tree_address=0x1f0000", "os_check=0", "dtoverlay=nospi10"):
    assert req in cfg, f"Missing required directive '{req}' in {cfg_path}"

print("  [PASS] RPI_EFI.fd (_FVH verified), FDT magic/lengths, and config.txt invariants OK")
PY

cp -f "${BUILT_FD}" "${OUT_STAGE}/RPI_EFI.fd"
rm -rf "${FW_DIR}/ftpm-el3/obj" "${FW_DIR}/ftpm-el3/libftpm_el3.a" "${WORK_DIR}"

echo "=== [5/5] Running Portable Core Unit Suite (EEPROM / NVRAM / config.txt) on ARM64 Linux ==="
TEST_BIN="$(mktemp /tmp/test_portable_core_XXXXXX)"
g++ -std=c++17 -O2 -Wall -Wextra -Werror \
    "${REPO_ROOT}/tools/windows/rasputwin_config/tests/test_portable_core.cpp" \
    "${REPO_ROOT}/tools/windows/rasputwin_config/core/cfg_eeprom_codec.cpp" \
    "${REPO_ROOT}/tools/windows/rasputwin_config/core/cfg_configtxt.cpp" \
    -o "${TEST_BIN}"
(cd "${REPO_ROOT}" && "${TEST_BIN}")
rm -f "${TEST_BIN}"

sha256sum "${OUT_STAGE}/RPI_EFI.fd" "${OUT_STAGE}/overlays/nospi10.dtbo" "${OUT_STAGE}/config.txt"
echo "=== FIRMWARE BUILD & VERIFICATION SUCCEEDED ==="
