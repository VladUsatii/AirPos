#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
APP_NAME="AirToyMotion"
APP_DIR="$ROOT/build/${APP_NAME}.app"
CONTENTS_DIR="$APP_DIR/Contents"
MACOS_DIR="$CONTENTS_DIR/MacOS"
RESOURCES_DIR="$CONTENTS_DIR/Resources"

mkdir -p "$MACOS_DIR" "$RESOURCES_DIR"

xcrun swiftc \
  -O \
  -target arm64-apple-macos14.0 \
  -framework AppKit \
  -framework CoreMotion \
  "$ROOT/motion_app/AirToyMotionApp.swift" \
  -o "$MACOS_DIR/$APP_NAME"

cp "$ROOT/motion_app/Info.plist" "$CONTENTS_DIR/Info.plist"
chmod +x "$MACOS_DIR/$APP_NAME"

codesign --force --deep -s - "$APP_DIR"
codesign --verify --deep --strict --verbose=2 "$APP_DIR"

echo "built: $APP_DIR"