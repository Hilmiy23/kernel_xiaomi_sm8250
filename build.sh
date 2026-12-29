#!/usr/bin/env bash
# Build the Poco F4 (munch) kernel with Android Clang or Eva GCC.
set -Eeuo pipefail
trap 'printf "[ERROR] Build failed at line %s (exit %s).\n" "$LINENO" "$?" >&2' ERR

usage() {
    cat <<'HELP'
Usage: ./build.sh [clang|gcc] [sukisu|ksu|xxksu] [clean] [config-only] [no-lto]

  clang, gcc   Select the compiler (default: clang).
  config-only  Configure without compiling.
  no-lto       Disable link-time optimization.
  sukisu, ksu  Build with SukiSU-Ultra (default ref: nongki).
  xxksu        Build with re-noroi/KernelSU (default ref: xxksu-driver).
  clean        Remove out/ before configuring and building.
  -h, --help   Show this help without changing the checkout.

With no flavor selected, build without KernelSU.
Environment overrides:
  JOBS           Parallel make jobs (default: nproc; 12 on a 6-core/12-thread CPU).
  TOOLCHAIN_DIR  Compiler directory (defaults to the selected toolchain).
  GCC_ROOT       Eva GCC directory (default: $HOME/toolchains/eva-gcc/gcc-arm64).
  OUT_DIR        Output directory (default: out for Clang, out/gcc for GCC).
  DIST_DIR       Artifact directory (default: build for Clang, build/gcc for GCC).
  SUKISU_REF     SukiSU branch or tag.
  XXKSU_REF      Branch or tag in re-noroi/KernelSU.

Example: JOBS=12 ./build.sh gcc sukisu
GCC enables LTO and Graphite. Use no-lto for a conventional GCC build.
Clang products: build/Image and build/dtb; log: out/build.log.
GCC products: build/gcc/Image and build/gcc/dtb; log: out/gcc/build.log.
HELP
}

die() {
    printf '[ERROR] %s\n' "$*" >&2
    exit 1
}

KSU_FLAVOR=none
CLEAN_BUILD=0
COMPILER=clang
COMPILER_SELECTED=0
CONFIG_ONLY=0
USE_LTO=1
for arg in "$@"; do
    case "$arg" in
        -h|--help)
            usage
            exit 0
            ;;
        clang|gcc)
            if [[ "$COMPILER_SELECTED" -eq 1 && "$COMPILER" != "$arg" ]]; then
                die 'Select only one compiler: clang or gcc.'
            fi
            COMPILER="$arg"
            COMPILER_SELECTED=1
            ;;
        config-only) CONFIG_ONLY=1 ;;
        no-lto) USE_LTO=0 ;;
        ksu|sukisu|xxksu)
            flavor="$arg"
            [[ "$flavor" != ksu ]] || flavor=sukisu
            if [[ "$KSU_FLAVOR" != none && "$KSU_FLAVOR" != "$flavor" ]]; then
                printf '[ERROR] Select only one KSU flavor: sukisu or xxksu.\n' >&2
                exit 2
            fi
            KSU_FLAVOR="$flavor"
            ;;
        clean)
            CLEAN_BUILD=1
            ;;
        *)
            printf '[ERROR] Unknown argument: %s\n' "$arg" >&2
            usage >&2
            exit 2
            ;;
    esac
done

KERNEL_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
cd -- "$KERNEL_ROOT"
export KERNEL_ROOT
export ARCH=arm64 SUBARCH=arm64
export KBUILD_BUILD_USER="${KBUILD_BUILD_USER:-$(id -un)}"
export KBUILD_BUILD_HOST="${KBUILD_BUILD_HOST:-$(hostname)}"

JOBS="${JOBS-$(nproc)}"
[[ "$JOBS" =~ ^[1-9][0-9]*$ ]] || die 'JOBS must be a positive integer.'
if [[ "$COMPILER" = gcc ]]; then
    TOOLCHAIN_DIR="${TOOLCHAIN_DIR:-${GCC_ROOT:-${HOME}/toolchains/eva-gcc/gcc-arm64}}"
    GCC_PREFIX="${CROSS_COMPILE:-aarch64-elf-}"
    COMPAT_PREFIX="${CROSS_COMPILE_COMPAT:-arm-linux-gnueabi-}"
    COMPILER_TOOLS=(gcc ld gcc-ar gcc-nm objcopy objdump strip readelf)
else
    TOOLCHAIN_DIR="${TOOLCHAIN_DIR:-${HOME}/toolchains/clang-r614150}"
    COMPILER_TOOLS=(clang ld.lld llvm-ar llvm-nm llvm-objcopy llvm-objdump llvm-strip llvm-readelf llvm-size)
fi
[[ -d "$TOOLCHAIN_DIR" ]] || die "Compiler directory not found: $TOOLCHAIN_DIR"
TOOLCHAIN_DIR="$(cd -- "$TOOLCHAIN_DIR" && pwd -P)"
export PATH="$TOOLCHAIN_DIR/bin:$PATH"
export LD_LIBRARY_PATH="$TOOLCHAIN_DIR/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
for tool in "${COMPILER_TOOLS[@]}"; do
    if [[ "$COMPILER" = gcc ]]; then tool="${GCC_PREFIX}${tool}"; fi
    command -v "$tool" >/dev/null 2>&1 || die "Missing tool: $tool"
done
if [[ "$COMPILER" = gcc ]]; then
    export BUILD_CC="${GCC_PREFIX}gcc"
    command -v "${COMPAT_PREFIX}gcc" >/dev/null 2>&1 || die "Missing tool: ${COMPAT_PREFIX}gcc"
    command -v "${COMPAT_PREFIX}ld" >/dev/null 2>&1 || die "Missing tool: ${COMPAT_PREFIX}ld"
else
    export BUILD_CC="$TOOLCHAIN_DIR/bin/clang"
fi

# Fail before cleaning or fetching sources; install missing packages explicitly.
for tool in git make gcc g++ bc bison flex perl python3 cpio openssl lz4 dtc tee; do
    command -v "$tool" >/dev/null 2>&1 || die "Missing dependency: $tool (install it with your package manager)."
done
COMPILER_VERSION="$("$BUILD_CC" --version)"

if [[ "$COMPILER" = gcc ]]; then
    OUT_DIR="${OUT_DIR:-$KERNEL_ROOT/out/gcc}"
    BUILD_DIR="${DIST_DIR:-$KERNEL_ROOT/build/gcc}"
else
    OUT_DIR="${OUT_DIR:-$KERNEL_ROOT/out}"
    BUILD_DIR="${DIST_DIR:-$KERNEL_ROOT/build}"
fi
OUT_DIR="$(realpath -m -- "$OUT_DIR")"
BUILD_DIR="$(realpath -m -- "$BUILD_DIR")"
[[ "$OUT_DIR" != / && "$OUT_DIR" != "$KERNEL_ROOT" && "$KERNEL_ROOT" != "$OUT_DIR/"* ]] || die 'OUT_DIR must not be the source directory or its ancestor.'
if [[ "$CLEAN_BUILD" -eq 1 ]]; then
    printf '[INFO] Removing %s for a clean build.\n' "$OUT_DIR"
    rm -rf -- "$OUT_DIR"
fi
mkdir -p -- "$OUT_DIR" "$BUILD_DIR"
exec > >(tee "$OUT_DIR/build.log") 2>&1
printf '[INFO] Building munch with %s; KernelSU: %s; parallel jobs: %s\n' "$COMPILER" "$KSU_FLAVOR" "$JOBS"
printf '%s\n' "$COMPILER_VERSION"

# Arrays preserve each make argument, including paths containing spaces.
BUILD_OPTIONS=(
    -C "$KERNEL_ROOT" "O=$OUT_DIR" "-j$JOBS" ARCH=arm64
    HOSTCC=gcc HOSTCXX=g++
)
if [[ "$COMPILER" = gcc ]]; then
    BUILD_OPTIONS+=(
        "CROSS_COMPILE=$GCC_PREFIX" "CROSS_COMPILE_COMPAT=$COMPAT_PREFIX"
        "CC=${GCC_PREFIX}gcc" "LD=${GCC_PREFIX}ld"
        "AR=${GCC_PREFIX}gcc-ar" "NM=${GCC_PREFIX}gcc-nm"
        "OBJCOPY=${GCC_PREFIX}objcopy" "OBJDUMP=${GCC_PREFIX}objdump"
        "STRIP=${GCC_PREFIX}strip" "READELF=${GCC_PREFIX}readelf"
        LLVM= LLVM_IAS=
    )
else
    BUILD_OPTIONS+=(
        CROSS_COMPILE=aarch64-linux-gnu- CC=clang LD=ld.lld AR=llvm-ar
        NM=llvm-nm OBJCOPY=llvm-objcopy OBJDUMP=llvm-objdump STRIP=llvm-strip
        LLVM=1 LLVM_IAS=1 CLANG_TRIPLE=aarch64-linux-gnu-
    )
fi

cleanup_kernelsu() {
    local setup="$KERNEL_ROOT/KernelSU/kernel/setup.sh"
    local compat_patch="$KERNEL_ROOT/scripts/patches/sukisu-throne-apk-sign.patch"
    local repo_root status
    if [[ -e "$KERNEL_ROOT/KernelSU" || -L "$KERNEL_ROOT/KernelSU" ]]; then
        repo_root="$(git -C "$KERNEL_ROOT/KernelSU" rev-parse --show-toplevel 2>/dev/null)" ||
            die 'Cannot inspect KernelSU; refusing cleanup.'
        [[ "$repo_root" = "$(cd "$KERNEL_ROOT/KernelSU" && pwd -P)" ]] ||
            die 'KernelSU is not a separate repository; refusing cleanup.'
        status="$(git -C "$KERNEL_ROOT/KernelSU" status --porcelain --untracked-files=all)" ||
            die 'Cannot read KernelSU status; refusing cleanup.'
        if [[ -n "$status" ]]; then
            git -C "$KERNEL_ROOT/KernelSU" apply --reverse --check "$compat_patch" 2>/dev/null ||
                die 'KernelSU has local changes; save them before rebuilding.'
            git -C "$KERNEL_ROOT/KernelSU" apply --reverse "$compat_patch"
            if ! status="$(git -C "$KERNEL_ROOT/KernelSU" status --porcelain --untracked-files=all)"; then
                git -C "$KERNEL_ROOT/KernelSU" apply "$compat_patch"
                die 'Cannot read KernelSU status; refusing cleanup.'
            fi
            if [[ -n "$status" ]]; then
                git -C "$KERNEL_ROOT/KernelSU" apply "$compat_patch"
                die 'KernelSU has local changes; save them before rebuilding.'
            fi
        fi
    fi
    if [[ -f "$setup" ]]; then
        bash "$setup" --cleanup
    elif [[ -e "$KERNEL_ROOT/KernelSU" || -L "$KERNEL_ROOT/drivers/kernelsu" ]]; then
        die 'Incomplete KernelSU integration; clean up KernelSU and drivers/kernelsu first.'
    fi
}

prepare_kernelsu() {
    local repo ref
    local compat_patch="$KERNEL_ROOT/scripts/patches/sukisu-throne-apk-sign.patch"
    case "$KSU_FLAVOR" in
        sukisu)
            repo=https://github.com/liyafe1997/SukiSU-Ultra.git
            ref="${SUKISU_REF:-nongki}"
            ;;
        xxksu)
            repo=https://github.com/re-noroi/KernelSU.git
            ref="${XXKSU_REF:-xxksu-driver}"
            ;;
        none)
            cleanup_kernelsu
            printf '[INFO] KernelSU is disabled.\n'
            return
            ;;
    esac

    cleanup_kernelsu
    printf '[INFO] Preparing %s from %s (%s).\n' "$KSU_FLAVOR" "$repo" "$ref"
    if [[ "$KSU_FLAVOR" = sukisu ]]; then
        git clone --branch "$ref" "$repo" "$KERNEL_ROOT/KernelSU"
        git -C "$KERNEL_ROOT/KernelSU" rev-parse --verify --quiet \
            'refs/remotes/origin/main^{commit}' >/dev/null ||
            die 'SukiSU main history is missing; cannot calculate its kernel version.'
    else
        git clone --depth=1 --single-branch --branch "$ref" "$repo" "$KERNEL_ROOT/KernelSU"
    fi
    bash "$KERNEL_ROOT/KernelSU/kernel/setup.sh" "$ref"
    if [[ "$KSU_FLAVOR" = sukisu ]] &&
        ! grep -q '^#include "apk_sign\.h"' "$KERNEL_ROOT/KernelSU/kernel/throne_tracker.c"; then
        git -C "$KERNEL_ROOT/KernelSU" apply --check "$compat_patch"
        git -C "$KERNEL_ROOT/KernelSU" apply "$compat_patch"
    fi
}

prepare_kernelsu
if [[ "$KSU_FLAVOR" = sukisu ]]; then
    BUILD_OPTIONS+=(
        REPO_BRANCH=refs/remotes/origin/main
        KSU_GITHUB_VERSION=
        KSU_GITHUB_VERSION_COMMIT=
    )
fi
make "${BUILD_OPTIONS[@]}" vendor/munch_defconfig

case "$KSU_FLAVOR" in
    sukisu)
        scripts/config --file "$OUT_DIR/.config" --enable KSU --enable KSU_MANUAL_HOOK
        ;;
    xxksu)
        scripts/config --file "$OUT_DIR/.config" \
            --enable KSU \
            --enable KSU_TAMPER_SYSCALL_TABLE \
            --enable KSU_LSM_SECURITY_HOOKS \
            --enable KSU_FEATURE_ADBROOT \
            --disable KSU_HOSTSREDIRECT \
            --disable KSU_ENABLE_FULL_UID_CHECKS \
            --disable KSU_THRONE_TRACKER_ALWAYS_THREADED \
            --disable KSU_NOPRINTK \
            --disable KSU_SHELL_HAS_SU_ALWAYS \
            --disable KSU_DEBUG \
            --enable KSU_HEURISTIC_IN_TREE_BUILD
        ;;
esac
if [[ "$COMPILER" = gcc ]]; then
    scripts/config --file "$OUT_DIR/.config" \
        --disable LTO_CLANG_THIN --disable LTO_CLANG_FULL \
        --disable CFI_CLANG --disable SHADOW_CALL_STACK --disable POLLY_CLANG \
        --disable CC_OPTIMIZE_FOR_PERFORMANCE --disable CC_OPTIMIZE_FOR_SIZE \
        --enable GRAPHITE --enable CC_OPTIMIZE_FOR_PERFORMANCE_O3
    if [[ "$USE_LTO" -eq 1 ]]; then
        scripts/config --file "$OUT_DIR/.config" --disable LTO_NONE --enable LTO_GCC
    else
        scripts/config --file "$OUT_DIR/.config" --disable LTO_GCC --enable LTO_NONE
    fi
elif [[ "$USE_LTO" -eq 0 ]]; then
    scripts/config --file "$OUT_DIR/.config" \
        --disable LTO_CLANG_THIN --disable LTO_CLANG_FULL --enable LTO_NONE
fi
make "${BUILD_OPTIONS[@]}" olddefconfig
if [[ "$COMPILER" = gcc ]]; then
    grep -q '^CONFIG_CC_IS_GCC=y$' "$OUT_DIR/.config" || die 'Configuration did not select GCC.'
    grep -q '^CONFIG_GRAPHITE=y$' "$OUT_DIR/.config" || die 'Graphite is unavailable in this GCC toolchain.'
    if [[ "$USE_LTO" -eq 1 ]]; then
        grep -q '^CONFIG_LTO_GCC=y$' "$OUT_DIR/.config" || die 'GCC LTO is unavailable for this configuration.'
    fi
fi
if [[ "$CONFIG_ONLY" -eq 1 ]]; then
    printf '[INFO] Configuration ready: %s/.config\n' "$OUT_DIR"
    exit 0
fi

make "${BUILD_OPTIONS[@]}" Image dtbs

# Reject missing outputs rather than reporting a successful but incomplete build.
IMAGE="$OUT_DIR/arch/arm64/boot/Image"
[[ -s "$IMAGE" ]] || die "Kernel image is missing or empty: $IMAGE"
shopt -s nullglob
DTBS=("$OUT_DIR"/arch/arm64/boot/dts/vendor/qcom/*.dtb)
[[ "${#DTBS[@]}" -gt 0 ]] || die 'No Qualcomm device tree blobs were built.'
cat -- "${DTBS[@]}" > "$BUILD_DIR/dtb"
cp -- "$IMAGE" "$BUILD_DIR/Image"
printf '[INFO] Build finished: %s/Image and %s/dtb\n' "$BUILD_DIR" "$BUILD_DIR"
