#!/bin/sh
# Install Box2D 2.4, needed by the lunar lander (it uses the C++ API of Box2D 2.4, not the C API of Box2D 3).
#
#   ./install_box2d.sh               with apt (libbox2d-dev, Box2D 2.4.1 on Ubuntu 22.04 and later) if available,
#                                    otherwise built from source and installed in /usr/local (with sudo).
#   ./install_box2d.sh --prefix DIR  built from source and installed in DIR (no sudo), then configure gegelati-apps
#                                    with -DCMAKE_PREFIX_PATH=DIR.
set -e

VERSION=v2.4.2
PREFIX=""
if [ "$1" = "--prefix" ] && [ -n "$2" ]; then
    PREFIX="$2"
elif [ -n "$1" ]; then
    echo "Usage: $0 [--prefix DIR]" >&2
    exit 1
fi

if [ -z "$PREFIX" ] && command -v apt-get >/dev/null 2>&1; then
    echo "Installing libbox2d-dev with apt."
    sudo apt-get install -y libbox2d-dev
    exit 0
fi

SUDO=""
if [ -z "$PREFIX" ]; then
    PREFIX=/usr/local
    SUDO=sudo
fi

echo "Building Box2D $VERSION from source, installed in $PREFIX."
WORK=$(mktemp -d)
trap 'rm -rf "$WORK"' EXIT
git clone --depth 1 --branch "$VERSION" https://github.com/erincatto/box2d.git "$WORK/box2d"
cmake -S "$WORK/box2d" -B "$WORK/build" -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$PREFIX" \
    -DCMAKE_POSITION_INDEPENDENT_CODE=ON -DBOX2D_BUILD_UNIT_TESTS=OFF -DBOX2D_BUILD_TESTBED=OFF
cmake --build "$WORK/build" -j
$SUDO cmake --install "$WORK/build"
echo "Box2D $VERSION installed in $PREFIX."
