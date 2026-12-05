#!/usr/bin/env sh
set -eu

ROOT=$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)
BUILD_DIR=$(mktemp -d)
trap 'rm -rf "$BUILD_DIR"' EXIT HUP INT TERM

CC=${CC:-cc}
CFLAGS=${CFLAGS:--std=c11 -Wall -Wextra -Werror}

$CC $CFLAGS -I"$ROOT/include" \
	"$ROOT/tests/test_protocol.c" "$ROOT/src/protocol.c" \
	-o "$BUILD_DIR/test_protocol"
$CC $CFLAGS -I"$ROOT/include" \
	"$ROOT/tests/test_control.c" "$ROOT/src/control.c" "$ROOT/src/protocol.c" \
	-o "$BUILD_DIR/test_control"

"$BUILD_DIR/test_protocol"
"$BUILD_DIR/test_control"
