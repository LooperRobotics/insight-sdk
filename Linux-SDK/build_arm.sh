#!/usr/bin/env bash
# Build the Linux SDK for ARM64 (aarch64) on an x86_64 host.
#
# Two modes:
#
#   cross   (default) Host cross compiler (aarch64-linux-gnu-g++). Fast, but
#           builds libinsight9.so only: the examples need an arm64 OpenCV.
#           The target's glibc/libstdc++ must be at least as new as the
#           toolchain's (Ubuntu 22.04 toolchain: glibc 2.34+, GCC 11 libstdc++).
#
#   docker  Native build inside an arm64 Ubuntu container, run through qemu.
#           Builds the library and both examples (example, pointcloud_example).
#           Pick the Ubuntu release that matches the target, e.g. --ubuntu 20.04
#           for JetPack 5 / glibc 2.31. Slower; the first run also builds a
#           builder image (insight9-arm64-builder:<release>) that later runs reuse.
#
# Output: build-arm64-cross/ or build-arm64-docker-<release>/, plus a tarball
#   dist/insight9-linux-sdk-aarch64-cross.tar.gz
#   dist/insight9-linux-sdk-aarch64-ubuntu<release>.tar.gz
# containing lib/libinsight9.so, include/*.h and (docker mode) bin/*.
#
# Usage:
#   ./build_arm.sh                          # cross, library only
#   ./build_arm.sh --mode docker            # arm64 Ubuntu 22.04, with examples
#   ./build_arm.sh --mode docker --ubuntu 20.04 --cn-mirror
#   ./build_arm.sh --debug --clean
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
MODE=cross
UBUNTU=22.04
BUILD_TYPE=Release
CN_MIRROR=0
CLEAN=0
JOBS="$(nproc)"

usage() {
    sed -n '2,26p' "$0" | sed 's/^# \{0,1\}//'
    cat <<EOF

Options:
  --mode cross|docker   build mode (default: cross)
  --ubuntu VERSION      docker mode: Ubuntu release of the build container (default: 22.04)
  --cn-mirror           docker mode: use the TUNA ubuntu-ports mirror for apt (mainland China)
  --debug               Debug build (default: Release)
  --clean               remove the build directory first
  -j N                  parallel jobs (default: $(nproc))
  -h, --help            show this help
EOF
}

while [[ $# -gt 0 ]]; do
    case "$1" in
        --mode)      MODE="${2:?--mode needs a value}"; shift 2 ;;
        --ubuntu)    UBUNTU="${2:?--ubuntu needs a value}"; shift 2 ;;
        --cn-mirror) CN_MIRROR=1; shift ;;
        --debug)     BUILD_TYPE=Debug; shift ;;
        --clean)     CLEAN=1; shift ;;
        -j)          JOBS="${2:?-j needs a value}"; shift 2 ;;
        -h|--help)   usage; exit 0 ;;
        *) echo "Unknown option: $1" >&2; usage >&2; exit 1 ;;
    esac
done

log()  { printf '\033[1;32m==>\033[0m %s\n' "$*"; }
die()  { printf '\033[1;31mERROR:\033[0m %s\n' "$*" >&2; exit 1; }

# ---------------------------------------------------------------------------
# Package build/install into dist/<name>.tar.gz
# ---------------------------------------------------------------------------
package() {
    local install_dir="$1" name="$2"
    local dist="$SCRIPT_DIR/dist"
    mkdir -p "$dist"
    rm -rf "${dist:?}/$name"
    cp -a "$install_dir" "$dist/$name"
    tar -C "$dist" -czf "$dist/$name.tar.gz" "$name"
    log "Package: $dist/$name.tar.gz"
}

check_output() {
    local lib="$1"
    [[ -f "$lib" ]] || die "build finished but $lib is missing"
    local arch
    arch="$(file -b "$lib")"
    echo "    $arch"
    [[ "$arch" == *"ARM aarch64"* ]] || die "$lib is not an aarch64 binary"
    # Highest glibc symbol version the library needs = minimum target glibc.
    local glibc
    glibc="$(objdump -T "$lib" 2>/dev/null | grep -o 'GLIBC_[0-9.]*' | sort -uV | tail -1 || true)"
    [[ -n "$glibc" ]] && log "Requires target ${glibc/_/ } or newer"
    # Same for libstdc++ (GLIBCXX_3.4.29 = GCC 11, Ubuntu 22.04).
    local glibcxx
    glibcxx="$(objdump -T "$lib" 2>/dev/null | grep -o 'GLIBCXX_[0-9.]*' | sort -uV | tail -1 || true)"
    [[ -n "$glibcxx" ]] && log "Requires target libstdc++ with $glibcxx or newer"
    return 0
}

# ---------------------------------------------------------------------------
# cross: host aarch64 toolchain, library only
# ---------------------------------------------------------------------------
build_cross() {
    local cc=aarch64-linux-gnu-gcc cxx=aarch64-linux-gnu-g++
    command -v "$cxx" >/dev/null 2>&1 ||
        die "$cxx not found. Install it with: sudo apt install g++-aarch64-linux-gnu"
    command -v cmake >/dev/null 2>&1 || die "cmake not found (sudo apt install cmake)"

    local build="$SCRIPT_DIR/build-arm64-cross"
    local install="$build/install"
    [[ $CLEAN -eq 1 ]] && rm -rf "$build"

    log "Cross compiling with $($cxx --version | head -1)"
    cmake -S "$SCRIPT_DIR" -B "$build" \
        -DCMAKE_SYSTEM_NAME=Linux \
        -DCMAKE_SYSTEM_PROCESSOR=aarch64 \
        -DCMAKE_C_COMPILER="$cc" \
        -DCMAKE_CXX_COMPILER="$cxx" \
        -DCMAKE_FIND_ROOT_PATH=/usr/aarch64-linux-gnu \
        -DCMAKE_FIND_ROOT_PATH_MODE_PROGRAM=NEVER \
        -DCMAKE_FIND_ROOT_PATH_MODE_LIBRARY=ONLY \
        -DCMAKE_FIND_ROOT_PATH_MODE_INCLUDE=ONLY \
        -DCMAKE_FIND_ROOT_PATH_MODE_PACKAGE=ONLY \
        -DCMAKE_BUILD_TYPE="$BUILD_TYPE" \
        -DCMAKE_INSTALL_PREFIX="$install" \
        -DINSIGHT9_BUILD_EXAMPLES=OFF
    cmake --build "$build" -j "$JOBS"
    rm -rf "$install"
    cmake --install "$build"

    check_output "$install/lib/libinsight9.so"
    package "$install" "insight9-linux-sdk-aarch64-cross"
}

# ---------------------------------------------------------------------------
# docker: native arm64 build in an Ubuntu container (via qemu)
# ---------------------------------------------------------------------------
ensure_qemu() {
    if docker run --rm --platform linux/arm64 "arm64v8/ubuntu:$UBUNTU" uname -m 2>/dev/null |
            grep -q aarch64; then
        return
    fi
    die "Docker cannot run arm64 containers. Register qemu once with:
    docker run --privileged --rm tonistiigi/binfmt --install arm64
or: sudo apt install qemu-user-static binfmt-support"
}

build_docker() {
    command -v docker >/dev/null 2>&1 || die "docker not found"
    local image="insight9-arm64-builder:$UBUNTU"

    if ! docker image inspect "$image" >/dev/null 2>&1; then
        log "Building builder image $image (first run only, takes a while under qemu)"
        ensure_qemu
        local mirror_cmd=":"
        if [[ $CN_MIRROR -eq 1 ]]; then
            mirror_cmd="sed -i -E 's#https?://ports.ubuntu.com#http://mirrors.tuna.tsinghua.edu.cn#g' /etc/apt/sources.list /etc/apt/sources.list.d/*.sources 2>/dev/null || true"
        fi
        docker build --platform linux/arm64 -t "$image" - <<EOF
FROM arm64v8/ubuntu:$UBUNTU
ENV DEBIAN_FRONTEND=noninteractive
RUN $mirror_cmd && apt-get update && \\
    apt-get install -y --no-install-recommends build-essential cmake file libopencv-dev && \\
    rm -rf /var/lib/apt/lists/*
EOF
    fi

    local rel="build-arm64-docker-$UBUNTU"
    local build="$SCRIPT_DIR/$rel"
    [[ $CLEAN -eq 1 ]] && rm -rf "$build"
    mkdir -p "$build"

    log "Building in $image"
    # Build as the host user so build files stay owned by you.
    docker run --rm --platform linux/arm64 \
        -u "$(id -u):$(id -g)" \
        -v "$SCRIPT_DIR:/src" -w /src \
        "$image" bash -ec "
            cmake -S /src -B /src/$rel \
                -DCMAKE_BUILD_TYPE=$BUILD_TYPE \
                -DCMAKE_INSTALL_PREFIX=/src/$rel/install
            cmake --build /src/$rel -j $JOBS
            rm -rf /src/$rel/install
            cmake --install /src/$rel
        "

    local install="$build/install"
    check_output "$install/lib/libinsight9.so"
    [[ -x "$install/bin/example" ]] || die "examples were not built (OpenCV missing in the image?)"
    log "Examples: $install/bin/example, $install/bin/pointcloud_example"
    log "The target needs OpenCV runtime libraries for the examples (apt install libopencv-dev)."
    package "$install" "insight9-linux-sdk-aarch64-ubuntu$UBUNTU"
}

case "$MODE" in
    cross)  build_cross ;;
    docker) build_docker ;;
    *) die "unknown mode '$MODE' (use cross or docker)" ;;
esac
log "Done."
