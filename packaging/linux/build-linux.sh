#!/usr/bin/env bash
# Build Linux packages: a .deb (dpkg-deb), an AppImage (appimagetool) and a tarball.
#
#   packaging/linux/build-linux.sh [--no-build] [--deb] [--appimage] [--tar]
#
# With no format flags all three are built. Environment: VERSION, DIST, BIN_OVERRIDE,
# ARCH (default: uname -m), APPIMAGETOOL (path to appimagetool; downloaded if missing).
# Needs dpkg-deb for the .deb. The AppImage is built from the same staging tree.
source "$(dirname "$0")/../common.sh"

BUILD=1
FORMATS=()
for a in "$@"; do
    case "$a" in
        --no-build) BUILD=0 ;;
        --deb) FORMATS+=(deb) ;;
        --appimage) FORMATS+=(appimage) ;;
        --tar) FORMATS+=(tar) ;;
        *) echo "unknown option $a" >&2; exit 2 ;;
    esac
done
[[ ${#FORMATS[@]} -eq 0 ]] && FORMATS=(deb appimage tar)

ARCH="${ARCH:-$(uname -m)}"
case "$ARCH" in
    x86_64) DEB_ARCH=amd64 ;;
    aarch64|arm64) DEB_ARCH=arm64; ARCH=aarch64 ;;
    *) DEB_ARCH="$ARCH" ;;
esac

cd "$ROOT"
if [[ $BUILD == 1 && -z "${BIN_OVERRIDE:-}" ]]; then
    log "cargo build --release"
    cargo build --release -p "$CRATE"
fi
BIN="${BIN_OVERRIDE:-$TARGET_DIR/release/$BIN_NAME}"
L="$PKG_DIR/linux"
ICONS="$PKG_DIR/icon/out"

# install_tree <prefix-root> <prefix>: lay out bin/share under $1$2 (e.g. stage + /usr)
install_tree() {
    local root="$1" prefix="$2"
    local p="$root$prefix"
    install -Dm755 "$BIN" "$p/bin/$BIN_NAME"
    install -Dm644 "$L/io.github.jonathanvineet.MissionPlannerRS.desktop" "$p/share/applications/io.github.jonathanvineet.MissionPlannerRS.desktop"
    sed -e "s/@VERSION@/$VERSION/" -e "s/@DATE@/$(date -u +%Y-%m-%d)/" "$L/$APP_ID.metainfo.xml" \
        | install -Dm644 /dev/stdin "$p/share/metainfo/$APP_ID.metainfo.xml"
    install -Dm644 "$L/x-ardupilot-waypoints.xml" "$p/share/mime/packages/missionplanner-rs.xml"
    for s in 16 24 32 48 64 128 256 512; do
        install -Dm644 "$ICONS/icon-$s.png" "$p/share/icons/hicolor/${s}x${s}/apps/$APP_ID.png"
    done
    install -Dm644 "$ICONS/icon.svg" "$p/share/icons/hicolor/scalable/apps/$APP_ID.svg"
    install -Dm644 "$L/99-ardupilot.rules" "$p/share/doc/$BIN_NAME/99-ardupilot.rules"
    [[ -f "$ROOT/LICENSE" ]] && install -Dm644 "$ROOT/LICENSE" "$p/share/doc/$BIN_NAME/copyright"
    return 0
}

build_deb() {
    local stage pkg
    stage="$(mktemp -d)"
    pkg="$DIST/missionplanner-rs_${VERSION}_${DEB_ARCH}.deb"
    log "staging .deb in $stage"
    install_tree "$stage" /usr
    install -Dm644 "$L/99-ardupilot.rules" "$stage/lib/udev/rules.d/99-ardupilot.rules"
    mkdir -p "$stage/DEBIAN"
    local size
    size="$(du -sk "$stage/usr" "$stage/lib" | awk '{s+=$1} END {print s}')"
    sed -e "s/@VERSION@/$VERSION/" -e "s/@ARCH@/$DEB_ARCH/" -e "s/@SIZE@/$size/" "$L/deb/control.in" > "$stage/DEBIAN/control"
    install -m755 "$L/deb/postinst" "$stage/DEBIAN/postinst"
    install -m755 "$L/deb/postrm" "$stage/DEBIAN/postrm"
    log "dpkg-deb -> $pkg"
    dpkg-deb --root-owner-group --build "$stage" "$pkg"
    rm -rf "$stage"
}

build_appimage() {
    local appdir tool out
    appdir="$(mktemp -d)/MissionPlannerRS.AppDir"
    out="$DIST/MissionPlannerRS-$VERSION-$ARCH.AppImage"
    log "staging AppDir in $appdir"
    install_tree "$appdir" /usr
    install -m755 "$L/AppRun" "$appdir/AppRun"
    cp "$L/io.github.jonathanvineet.MissionPlannerRS.desktop" "$appdir/io.github.jonathanvineet.MissionPlannerRS.desktop"
    cp "$ICONS/icon-256.png" "$appdir/$APP_ID.png"
    ln -sf "$APP_ID.png" "$appdir/.DirIcon"
    tool="${APPIMAGETOOL:-$(command -v appimagetool || true)}"
    if [[ -z "$tool" ]]; then
        tool="$(mktemp -d)/appimagetool"
        log "downloading appimagetool"
        curl -fsSL -o "$tool" "https://github.com/AppImage/appimagetool/releases/download/continuous/appimagetool-$ARCH.AppImage"
        chmod +x "$tool"
    fi
    log "appimagetool -> $out"
    # --appimage-extract-and-run: works without FUSE (CI containers)
    ARCH="$ARCH" "$tool" --appimage-extract-and-run --no-appstream "$appdir" "$out"
}

build_tar() {
    local stage name out
    name="missionplanner-rs-$VERSION-linux-$ARCH"
    stage="$(mktemp -d)/$name"
    out="$DIST/$name.tar.gz"
    install_tree "$stage" ""
    install -m755 "$L/install-udev-rules.sh" "$stage/install-udev-rules.sh"
    cp "$L/99-ardupilot.rules" "$stage/99-ardupilot.rules"
    log "tar -> $out"
    tar -C "$(dirname "$stage")" -czf "$out" "$name"
}

for f in "${FORMATS[@]}"; do
    "build_$f"
done
log "done: $(ls "$DIST")"
