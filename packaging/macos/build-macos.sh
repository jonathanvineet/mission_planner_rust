#!/usr/bin/env bash
# Build "Mission Planner RS.app" and a .dmg.
#
#   packaging/macos/build-macos.sh [--universal] [--no-build]
#
#   --universal  build aarch64-apple-darwin and x86_64-apple-darwin and merge them with lipo
#                (requires: rustup target add aarch64-apple-darwin x86_64-apple-darwin)
#   --no-build   reuse binaries already in target/
#
# Environment: VERSION (default: workspace version), DIST (default: dist/), BIN_OVERRIDE.
#
# Optional signing: set MACOS_SIGN_IDENTITY="Developer ID Application: ..." to sign with the
# hardened runtime (otherwise the bundle is ad-hoc signed so Gatekeeper shows "unidentified
# developer" rather than "damaged").
source "$(dirname "$0")/../common.sh"

UNIVERSAL=0
BUILD=1
for a in "$@"; do
    case "$a" in
        --universal) UNIVERSAL=1 ;;
        --no-build) BUILD=0 ;;
        *) echo "unknown option $a" >&2; exit 2 ;;
    esac
done

cd "$ROOT"
if [[ $UNIVERSAL == 1 ]]; then
    TARGETS=(aarch64-apple-darwin x86_64-apple-darwin)
    if [[ $BUILD == 1 ]]; then
        for t in "${TARGETS[@]}"; do
            log "cargo build --release --target $t"
            MACOSX_DEPLOYMENT_TARGET=11.0 cargo build --release --locked -p "$CRATE" --target "$t"
        done
    fi
    BIN="$ROOT/target/universal-apple-darwin/release/$BIN_NAME"
    mkdir -p "$(dirname "$BIN")"
    log "lipo -> universal binary"
    INPUTS=()
    for t in "${TARGETS[@]}"; do INPUTS+=("$ROOT/target/$t/release/$BIN_NAME"); done
    lipo -create -output "$BIN" "${INPUTS[@]}"
    lipo -info "$BIN"
    ARCH="universal"
else
    if [[ $BUILD == 1 ]]; then
        log "cargo build --release"
        MACOSX_DEPLOYMENT_TARGET=11.0 cargo build --release --locked -p "$CRATE"
    fi
    BIN="$ROOT/target/release/$BIN_NAME"
    ARCH="$(uname -m)"
fi

# BIN_OVERRIDE: package an already-built binary (used for local smoke tests).
BIN="${BIN_OVERRIDE:-$BIN}"
APP="$DIST/$APP_NAME.app"
log "assembling $APP"
rm -rf "$APP"
mkdir -p "$APP/Contents/MacOS" "$APP/Contents/Resources"
cp "$BIN" "$APP/Contents/MacOS/$BIN_NAME"
chmod +x "$APP/Contents/MacOS/$BIN_NAME"
cp "$PKG_DIR/icon/out/icon.icns" "$APP/Contents/Resources/AppIcon.icns"
sed -e "s/@VERSION@/$VERSION/g" -e "s/@VERSION_NUM@/$VERSION_NUM/g" -e "s/@BUNDLE_ID@/$BUNDLE_ID/g" \
    "$PKG_DIR/macos/Info.plist.in" > "$APP/Contents/Info.plist"
printf 'APPL????' > "$APP/Contents/PkgInfo"
cp "$ROOT/LICENSE" "$APP/Contents/Resources/LICENSE.txt" 2>/dev/null || true
plutil -lint "$APP/Contents/Info.plist"

if [[ -n "${MACOS_SIGN_IDENTITY:-}" ]]; then
    log "codesign (hardened runtime) as $MACOS_SIGN_IDENTITY"
    codesign --force --options runtime --timestamp --entitlements "$PKG_DIR/macos/entitlements.plist" \
        --sign "$MACOS_SIGN_IDENTITY" "$APP"
else
    log "ad-hoc codesign"
    codesign --force --sign - "$APP"
fi
codesign --verify --verbose=1 "$APP"

DMG="$DIST/MissionPlannerRS-$VERSION-macos-$ARCH.dmg"
log "creating $DMG"
STAGE="$(mktemp -d)"
cp -R "$APP" "$STAGE/"
ln -s /Applications "$STAGE/Applications"
rm -f "$DMG"
hdiutil create -volname "$APP_NAME $VERSION" -srcfolder "$STAGE" -ov -format UDZO -fs HFS+ "$DMG"
rm -rf "$STAGE"
if [[ -n "${MACOS_SIGN_IDENTITY:-}" ]]; then
    codesign --force --sign "$MACOS_SIGN_IDENTITY" "$DMG"
fi
log "done: $DMG"
