#!/usr/bin/env bash
# Build the Poco F4 (munch) kernel with Android Clang.
set -Eeuo pipefail
trap 'printf "[ERROR] Build failed at line %s (exit %s).\n" "$LINENO" "$?" >&2' ERR

usage() {
    cat <<'HELP'
Usage: ./build.sh [sukisu|ksu|xxksu] [clean]

  sukisu, ksu  Build with SukiSU-Ultra (default ref: nongki).
  xxksu        Build with backslashxx/KernelSU (default ref: master).
  clean        Remove out/ before configuring and building.
  -h, --help   Show this help without changing the checkout.

With no flavor selected, build without KernelSU.
Environment overrides:
  JOBS           Parallel make jobs (default: nproc; 12 on a 6-core/12-thread CPU).
  TOOLCHAIN_DIR  Clang directory (default: $HOME/toolchains/clang-r614150).
  SUKISU_REF     SukiSU branch or tag.
  XXKSU_REF      KernelSU branch or tag.

Example: JOBS=12 ./build.sh sukisu clean
Build products: build/Image and build/dtb. Full log: out/build.log.
HELP
}

die() {
    printf '[ERROR] %s\n' "$*" >&2
    exit 1
}

KSU_FLAVOR=none
CLEAN_BUILD=0
for arg in "$@"; do
    case "$arg" in
        -h|--help)
            usage
            exit 0
            ;;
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
TOOLCHAIN_DIR="${TOOLCHAIN_DIR:-${HOME}/toolchains/clang-r614150}"
[[ -d "$TOOLCHAIN_DIR" ]] || die "Clang directory not found: $TOOLCHAIN_DIR"
TOOLCHAIN_DIR="$(cd -- "$TOOLCHAIN_DIR" && pwd -P)"
for tool in clang ld.lld llvm-ar llvm-nm llvm-objcopy llvm-objdump llvm-strip llvm-readelf llvm-size; do
    [[ -x "$TOOLCHAIN_DIR/bin/$tool" ]] || die "Missing tool: $TOOLCHAIN_DIR/bin/$tool"
done
export PATH="$TOOLCHAIN_DIR/bin:$PATH"
export LD_LIBRARY_PATH="$TOOLCHAIN_DIR/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export BUILD_CC="$TOOLCHAIN_DIR/bin/clang"

# Fail before cleaning or fetching sources; install missing packages explicitly.
for tool in git make gcc g++ bc bison flex perl python3 cpio openssl lz4 dtc tee; do
    command -v "$tool" >/dev/null 2>&1 || die "Missing dependency: $tool (install it with your package manager)."
done
COMPILER_VERSION="$("$BUILD_CC" --version)"

OUT_DIR="$KERNEL_ROOT/out"
BUILD_DIR="$KERNEL_ROOT/build"
if [[ "$CLEAN_BUILD" -eq 1 ]]; then
    printf '[INFO] Removing %s for a clean build.\n' "$OUT_DIR"
    rm -rf -- "$OUT_DIR"
fi
mkdir -p -- "$OUT_DIR" "$BUILD_DIR"
exec > >(tee "$OUT_DIR/build.log") 2>&1
printf '[INFO] Building munch; KernelSU: %s; parallel jobs: %s\n' "$KSU_FLAVOR" "$JOBS"
printf '%s\n' "$COMPILER_VERSION"

git submodule update --init --recursive

# Arrays preserve each make argument, including paths containing spaces.
BUILD_OPTIONS=(
    -C "$KERNEL_ROOT"
    "O=$OUT_DIR"
    "-j$JOBS"
    ARCH=arm64
    CROSS_COMPILE=aarch64-linux-gnu-
    HOSTCC=gcc
    HOSTCXX=g++
    CC=clang
    LD=ld.lld
    AR=llvm-ar
    NM=llvm-nm
    OBJCOPY=llvm-objcopy
    OBJDUMP=llvm-objdump
    STRIP=llvm-strip
    LLVM=1
    LLVM_IAS=1
    CLANG_TRIPLE=aarch64-linux-gnu-
    KCFLAGS=-w
)

cleanup_kernelsu() {
    local setup="$KERNEL_ROOT/KernelSU/kernel/setup.sh"
    if [[ -d "$KERNEL_ROOT/KernelSU/.git" ]]; then
        [[ -z "$(git -C "$KERNEL_ROOT/KernelSU" status --porcelain)" ]] ||
            die 'KernelSU has local changes; save them before rebuilding.'
    fi
    if [[ -f "$setup" ]]; then
        bash "$setup" --cleanup
    elif [[ -e "$KERNEL_ROOT/KernelSU" || -L "$KERNEL_ROOT/drivers/kernelsu" ]]; then
        die 'Incomplete KernelSU integration; clean up KernelSU and drivers/kernelsu first.'
    fi
}

prepare_kernelsu() {
    local repo ref
    case "$KSU_FLAVOR" in
        sukisu)
            repo=https://github.com/liyafe1997/SukiSU-Ultra.git
            ref="${SUKISU_REF:-nongki}"
            ;;
        xxksu)
            repo=https://github.com/backslashxx/KernelSU.git
            ref="${XXKSU_REF:-master}"
            ;;
        none)
            cleanup_kernelsu
            printf '[INFO] KernelSU is disabled.\n'
            return
            ;;
    esac

    cleanup_kernelsu
    printf '[INFO] Preparing %s from %s (%s).\n' "$KSU_FLAVOR" "$repo" "$ref"
    git clone --depth=1 --single-branch --branch "$ref" "$repo" "$KERNEL_ROOT/KernelSU"
    bash "$KERNEL_ROOT/KernelSU/kernel/setup.sh" "$ref"
}

prepare_kernelsu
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
            --enable KSU_FEATURE_SULOG \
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
if [[ "$KSU_FLAVOR" != none ]]; then
    make "${BUILD_OPTIONS[@]}" olddefconfig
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
