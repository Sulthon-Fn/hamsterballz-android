#!/usr/bin/env bash
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$REPO_ROOT"

if [[ -d /ucrt64/bin ]] && [[ ":$PATH:" != *":/ucrt64/bin:"* ]]; then
    export PATH="/ucrt64/bin:$PATH"
fi

MSYS2_PACKAGES=(
    mingw-w64-ucrt-x86_64-gcc
    mingw-w64-ucrt-x86_64-cmake
    mingw-w64-ucrt-x86_64-ninja
    mingw-w64-ucrt-x86_64-pkgconf
    mingw-w64-ucrt-x86_64-sdl3
    mingw-w64-ucrt-x86_64-libpng
    git
)

usage() {
    cat <<'EOF'
Usage: ./dev.sh <command> [args...]

Commands:
  setup                 Install MSYS2 UCRT64 dependencies and configure CMake presets
  build                 Build headless and desktop presets in parallel
  test                  Run CTest on headless and desktop presets
  run [extra_args...]   Build desktop preset and launch viewer menu (--menu --touch-ui)
  race <N> [args...]    Build desktop preset and launch race N (--skip-countdown --touch-ui)
  help                  Show this help message
EOF
}

ensure_configured() {
    local preset="$1"
    local build_dir="$2"
    if [[ ! -f "$build_dir/build.ninja" ]]; then
        echo "[dev.sh] Configuring preset: $preset"
        cmake --preset "$preset"
    fi
}

cmd_setup() {
    if ! command -v pacman >/dev/null 2>&1; then
        echo "[dev.sh] Error: 'pacman' not found. Please run this command inside MSYS2 UCRT64 shell." >&2
        exit 1
    fi
    echo "[dev.sh] Installing MSYS2 UCRT64 dependencies..."
    pacman -S --needed --noconfirm "${MSYS2_PACKAGES[@]}"
    echo "[dev.sh] Configuring CMake presets..."
    cmake --preset msys2-headless
    cmake --preset msys2-desktop
    echo "[dev.sh] Setup complete. Run './dev.sh run' to launch the game."
}

cmd_build() {
    ensure_configured "msys2-headless" "build/headless"
    ensure_configured "msys2-desktop" "build/desktop"
    echo "[dev.sh] Building msys2-headless..."
    cmake --build --preset msys2-headless --parallel
    echo "[dev.sh] Building msys2-desktop..."
    cmake --build --preset msys2-desktop --parallel
}

cmd_test() {
    if [[ ! -f "build/headless/build.ninja" ]] || [[ ! -f "build/desktop/build.ninja" ]]; then
        cmd_build
    fi
    echo "[dev.sh] Testing msys2-headless..."
    ctest --preset msys2-headless
    echo "[dev.sh] Testing msys2-desktop..."
    ctest --preset msys2-desktop
}

cmd_run() {
    ensure_configured "msys2-desktop" "build/desktop"
    echo "[dev.sh] Building msys2-desktop..."
    cmake --build --preset msys2-desktop --parallel
    local exe="./build/desktop/hamsterball_viewer.exe"
    if [[ ! -x "$exe" ]]; then
        exe="./build/desktop/hamsterball_viewer"
    fi
    exec "$exe" --menu --touch-ui "$@"
}

cmd_race() {
    if [[ $# -lt 1 ]] || [[ -z "$1" ]]; then
        echo "[dev.sh] Error: missing race number/tag. Usage: ./dev.sh race <N> [extra_args...]" >&2
        exit 1
    fi
    local race_id="$1"
    shift
    ensure_configured "msys2-desktop" "build/desktop"
    echo "[dev.sh] Building msys2-desktop..."
    cmake --build --preset msys2-desktop --parallel
    local exe="./build/desktop/hamsterball_viewer.exe"
    if [[ ! -x "$exe" ]]; then
        exe="./build/desktop/hamsterball_viewer"
    fi
    exec "$exe" --race "$race_id" --skip-countdown --touch-ui "$@"
}

main() {
    local subcmd="${1:-help}"
    shift || true
    case "$subcmd" in
        setup) cmd_setup "$@" ;;
        build) cmd_build "$@" ;;
        test)  cmd_test "$@" ;;
        run)   cmd_run "$@" ;;
        race)  cmd_race "$@" ;;
        -h|--help|help) usage ;;
        *)
            echo "[dev.sh] Unknown command: $subcmd" >&2
            usage >&2
            exit 1
            ;;
    esac
}

main "$@"
