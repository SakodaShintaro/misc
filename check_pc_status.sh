#!/bin/bash
# Check that this PC matches the standard kernel / NVIDIA setup.
# Usage: ./check_pc_status.sh
# Exit code is non-zero if any check fails.
set -u

EXPECTED_OS="Ubuntu 24.04"
# Latest ubuntu24 generic kernel in the CrowdStrike supported kernel list
EXPECTED_KERNEL="6.8.0-100-generic"
EXPECTED_NVIDIA_DRIVER="620.73.04"

FAIL=0

check() {
    local name="$1"
    local actual="$2"
    local expected="$3"
    if [ "${actual}" = "${expected}" ]; then
        printf "[ OK ] %-16s %s\n" "${name}" "${actual}"
    else
        printf "[FAIL] %-16s %s (expected: %s)\n" "${name}" "${actual}" "${expected}"
        FAIL=1
    fi
}

echo "host: $(hostname)"

os=$(. /etc/os-release && echo "${NAME} ${VERSION_ID}")
check "os" "${os}" "${EXPECTED_OS}"

check "kernel" "$(uname -r)" "${EXPECTED_KERNEL}"

grub_default=$(grep -E '^GRUB_DEFAULT=' /etc/default/grub | cut -d= -f2- | tr -d '"')
check "grub_default" "${grub_default}" "Advanced options for Ubuntu>Ubuntu, with Linux ${EXPECTED_KERNEL}"

installed_images=$(dpkg-query -W -f='${db:Status-Abbrev} ${Package}\n' 'linux-image-*' 2>/dev/null \
    | awk '$1 ~ /^[ih]i$/ {print $2}' | sort | tr '\n' ' ' | sed 's/ $//')
check "kernel_images" "${installed_images}" "linux-image-${EXPECTED_KERNEL}"

if apt-mark showhold | grep -qx "linux-image-${EXPECTED_KERNEL}"; then
    check "kernel_hold" "held" "held"
else
    check "kernel_hold" "not held" "held"
fi

if command -v nvidia-smi > /dev/null && nvidia-smi > /dev/null 2>&1; then
    driver=$(nvidia-smi --query-gpu=driver_version --format=csv,noheader | head -n1)
    check "nvidia_driver" "${driver}" "${EXPECTED_NVIDIA_DRIVER}"
    nvidia-smi --query-gpu=index,name,memory.total --format=csv,noheader \
        | sed 's/^/       gpu            /'
    cuda=$(nvidia-smi | grep -oE 'CUDA (UMD )?Version: [0-9.]+' | grep -oE '[0-9.]+$')
    echo "       cuda_version   ${cuda}"
else
    check "nvidia_driver" "nvidia-smi failed" "${EXPECTED_NVIDIA_DRIVER}"
fi

if command -v dkms > /dev/null; then
    dkms_nvidia=$(dkms status nvidia 2>/dev/null | grep -c "${EXPECTED_KERNEL}.*installed")
    if [ "${dkms_nvidia}" -ge 1 ]; then
        check "nvidia_dkms" "installed" "installed"
    else
        check "nvidia_dkms" "not installed for ${EXPECTED_KERNEL}" "installed"
    fi
fi

exit ${FAIL}
