#!/usr/bin/env bash
# PCViewer Linux 打包脚本：生成 .deb 与便携 tar.gz。
#
# 用法：
#   scripts/package.sh [BUILD_DIR]
#
# 产物（dist/）：
#   pcviewer_<version>_amd64.deb
#   pcviewer-<version>-linux-x86_64.tar.gz
#
# 说明：
# - 运行时依赖 Qt6/VTK/LASzip/PCL 动态库会被收集到包内 lib/，Qt 插件收集到 plugins/，
#   启动器 bin/PCViewer 通过相对路径定位包内资源。
# - 仅保留 glibc/libstdc++/OpenGL 驱动等基础系统库不打包（.deb 中声明依赖）。

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"

VERSION="$(sed -n 's/^project(PCViewer VERSION \([^ )]*\).*/\1/p' "${ROOT_DIR}/CMakeLists.txt" | head -1)"
if [[ -z "${VERSION}" ]]; then
  VERSION="0.1.0"
fi

BUILD_DIR="${1:-${ROOT_DIR}/build}"
if [[ "$BUILD_DIR" != /* ]]; then
  BUILD_DIR="$(pwd)/${BUILD_DIR}"
fi

BIN_SRC="${BUILD_DIR}/bin/PCViewer"
if [[ ! -x "${BIN_SRC}" ]]; then
  echo "错误: 未找到可执行文件 ${BIN_SRC}" >&2
  echo "请先运行: scripts/build.sh ${BUILD_DIR}" >&2
  exit 1
fi

QT_PREFIX="${QT_PREFIX:-}"
if [[ -z "${QT_PREFIX}" ]]; then
  for cand in "${ROOT_DIR}/third_party/install/qt" "${HOME}/Qt/6.8.3/gcc_64" \
              "/home/you/Qt/6.8.3/gcc_64" "/opt/Qt/6.8.3/gcc_64"; do
    if [[ -d "${cand}/plugins/platforms" ]]; then
      QT_PREFIX="${cand}"
      break
    fi
  done
fi
if [[ -z "${QT_PREFIX}" ]]; then
  echo "错误: 找不到 Qt6 安装目录（需要 plugins/platforms），可设置 QT_PREFIX 环境变量" >&2
  exit 1
fi

echo "[package] 版本: ${VERSION}"
echo "[package] 构建目录: ${BUILD_DIR}"
echo "[package] Qt: ${QT_PREFIX}"

DIST_DIR="${ROOT_DIR}/dist"
APPDIR="${DIST_DIR}/appdir"
DEBROOT="${DIST_DIR}/debroot"
TARROOT="${DIST_DIR}/pcviewer-${VERSION}-linux-x86_64"

rm -rf "${DIST_DIR}"
mkdir -p "${APPDIR}/bin" "${APPDIR}/lib" "${APPDIR}/plugins" "${APPDIR}/share/doc/pcviewer"
mkdir -p "${APPDIR}/share/icons/hicolor/scalable/apps"

cp "${BIN_SRC}" "${APPDIR}/bin/PCViewer.bin"
chmod 755 "${APPDIR}/bin/PCViewer.bin"

cat > "${APPDIR}/bin/PCViewer" <<'EOF'
#!/bin/sh
# PCViewer launcher: resolves bundled libraries and Qt plugins relative to this package.
SELF="$0"
if command -v readlink >/dev/null 2>&1; then
  RESOLVED="$(readlink -f "$SELF" 2>/dev/null || true)"
  [ -n "$RESOLVED" ] && SELF="$RESOLVED"
fi
BINDIR="$(CDPATH= cd -- "$(dirname -- "$SELF")" && pwd)"
APPDIR="$(CDPATH= cd -- "$BINDIR/.." && pwd)"
export LD_LIBRARY_PATH="$APPDIR/lib"
export QT_PLUGIN_PATH="$APPDIR/plugins"
export QT_QPA_PLATFORM_PLUGIN_PATH="$APPDIR/plugins/platforms"
exec "$APPDIR/bin/PCViewer.bin" "$@"
EOF
chmod 755 "${APPDIR}/bin/PCViewer"

# Real libxcb-cursor0 (vendored from Ubuntu jammy universe) so the bundled Qt 6.8
# xcb platform plugin starts on minimal Jammy systems without extra packages.
VENDOR_CURSOR="${ROOT_DIR}/packaging/vendor/libxcb-cursor/libxcb-cursor.so.0"
if [[ -f "${VENDOR_CURSOR}" ]]; then
  cp -L "${VENDOR_CURSOR}" "${APPDIR}/lib/libxcb-cursor.so.0"
fi

# --- Qt plugins ---
copy_plugin() {
  local rel="$1"
  local src="${QT_PREFIX}/plugins/${rel}"
  if [[ -f "${src}" ]]; then
    mkdir -p "${APPDIR}/plugins/$(dirname "${rel}")"
    cp -L "${src}" "${APPDIR}/plugins/${rel}"
  fi
}

for p in platforms/libqxcb.so platforms/libqoffscreen.so platforms/libqminimal.so \
         platforms/libqwayland-egl.so platforms/libqwayland-generic.so; do
  copy_plugin "$p"
done
for p in "${QT_PREFIX}"/plugins/xcbglintegrations/*.so; do
  [[ -f "$p" ]] && copy_plugin "xcbglintegrations/$(basename "$p")"
done
for p in "${QT_PREFIX}"/plugins/iconengines/*.so; do
  [[ -f "$p" ]] && copy_plugin "iconengines/$(basename "$p")"
done
for p in "${QT_PREFIX}"/plugins/imageformats/*.so; do
  [[ -f "$p" ]] && copy_plugin "imageformats/$(basename "$p")"
done
for dir in wayland-decoration-client wayland-graphics-integration-client wayland-shell-integration; do
  if [[ -d "${QT_PREFIX}/plugins/${dir}" ]]; then
    for p in "${QT_PREFIX}/plugins/${dir}"/*.so; do
      [[ -f "$p" ]] && copy_plugin "${dir}/$(basename "$p")"
    done
  fi
done
for dir in platforminputcontexts; do
  if [[ -d "${QT_PREFIX}/plugins/${dir}" ]]; then
    for p in "${QT_PREFIX}/plugins/${dir}"/*.so; do
      [[ -f "$p" ]] && copy_plugin "${dir}/$(basename "$p")"
    done
  fi
done

# --- Collect shared library closure ---
is_excluded_soname() {
  case "$1" in
    ld-linux*|libc.so*|libm.so*|libpthread.so*|libdl.so*|librt.so*|libresolv.so*|libutil.so*) return 0 ;;
    libstdc++.so*|libgcc_s.so*) return 0 ;;
    libGL.so*|libGLX.so*|libGLdispatch.so*|libEGL.so*|libOpenGL.so*|libdrm.so*|libglapi.so*) return 0 ;;
    *) return 1 ;;
  esac
}

ADDED=1
round=0
while [[ "${ADDED}" -eq 1 ]]; do
  ADDED=0
  round=$((round + 1))
  if [[ "${round}" -gt 12 ]]; then
    echo "错误: 依赖收集未收敛" >&2
    exit 1
  fi
  while IFS= read -r -d '' target; do
    while IFS='|' read -r local_soname local_path; do
      if [[ -z "${local_soname}" || -z "${local_path}" || ! -e "${local_path}" ]]; then
        continue
      fi
      if is_excluded_soname "${local_soname}"; then
        continue
      fi
      dest="${APPDIR}/lib/${local_soname}"
      if [[ ! -e "${dest}" ]]; then
        cp -L "${local_path}" "${dest}"
        chmod u+w "${dest}"
        echo "[package] + lib/${local_soname}"
        ADDED=1
      fi
    done < <(LD_LIBRARY_PATH="${APPDIR}/lib:${LD_LIBRARY_PATH:-}" ldd "${target}" 2>/dev/null | \
      awk '$2 == "=>" && $3 ~ /^\// { print $1 "|" $3; next }
           $1 ~ /^\// { n=$1; sub(/.*\//, "", n); print n "|" $1 }' || true)
  done < <(find "${APPDIR}/bin" "${APPDIR}/plugins" "${APPDIR}/lib" -type f -print0)
done

# Remove any accidentally copied excluded libs (defensive).
while IFS= read -r -d '' f; do
  base="$(basename "$f")"
  if is_excluded_soname "${base}"; then
    rm -f "$f"
  fi
done < <(find "${APPDIR}/lib" -maxdepth 1 -type f -print0)

# --- Docs & icons ---
cp "${ROOT_DIR}/packaging/pcviewer.svg" "${APPDIR}/share/icons/hicolor/scalable/apps/pcviewer.svg"
for doc in README.md docs/USER_GUIDE.md docs/BUILD.md docs/ALGORITHMS.md; do
  if [[ -f "${ROOT_DIR}/${doc}" ]]; then
    cp "${ROOT_DIR}/${doc}" "${APPDIR}/share/doc/pcviewer/$(basename "${doc}")"
  fi
done
if [[ -f "${ROOT_DIR}/packaging/vendor/libxcb-cursor/copyright" ]]; then
  cp "${ROOT_DIR}/packaging/vendor/libxcb-cursor/copyright" \
     "${APPDIR}/share/doc/pcviewer/libxcb-cursor.copyright"
fi

# --- Verify library resolution inside the bundle ---
echo "[package] 校验依赖解析..."
UNRESOLVED="$(LD_LIBRARY_PATH="${APPDIR}/lib" ldd "${APPDIR}/bin/PCViewer.bin" 2>&1 | grep -E "not found" || true)"
if [[ -n "${UNRESOLVED}" ]]; then
  echo "错误: 打包后仍存在未解析依赖:" >&2
  echo "${UNRESOLVED}" >&2
  exit 1
fi
BAD_LIBS="$(LD_LIBRARY_PATH="${APPDIR}/lib" ldd "${APPDIR}/bin/PCViewer.bin" 2>&1 | grep -E "libQt5|vtk.*9\.1" || true)"
if [[ -n "${BAD_LIBS}" ]]; then
  echo "错误: 检测到 Qt5 或系统 VTK 9.1 依赖:" >&2
  echo "${BAD_LIBS}" >&2
  exit 1
fi

# --- .deb ---
mkdir -p "${DEBROOT}/DEBIAN" "${DEBROOT}/opt/pcviewer" \
         "${DEBROOT}/usr/share/applications" \
         "${DEBROOT}/usr/share/icons/hicolor/scalable/apps"
cp -a "${APPDIR}/." "${DEBROOT}/opt/pcviewer/"
cp "${ROOT_DIR}/packaging/pcviewer.desktop" "${DEBROOT}/usr/share/applications/pcviewer.desktop"
cp "${ROOT_DIR}/packaging/pcviewer.svg" "${DEBROOT}/usr/share/icons/hicolor/scalable/apps/pcviewer.svg"

INSTALLED_SIZE="$(du -sk "${DEBROOT}/opt/pcviewer" | awk '{print $1}')"
cat > "${DEBROOT}/DEBIAN/control" <<EOF
Package: pcviewer
Version: ${VERSION}
Section: graphics
Priority: optional
Architecture: amd64
Installed-Size: ${INSTALLED_SIZE}
Depends: libc6 (>= 2.34), libstdc++6, libgcc-s1, libgl1, libegl1, libopengl0
Recommends: libgl1-mesa-dri
Maintainer: PCViewer Team <pcviewer@localhost>
Description: Lightweight point cloud viewer and processing desktop application
 PCViewer is a Qt6/VTK9/PCL point cloud visualization and processing tool.
 It supports PCD/PLY/XYZ/CSV/LAS/LAZ import and export, interactive selection
 and cropping, multiple coloring modes, normals/filtering/segmentation and
 registration algorithms.
EOF
chmod 644 "${DEBROOT}/DEBIAN/control"

DEB_PATH="${DIST_DIR}/pcviewer_${VERSION}_amd64.deb"
dpkg-deb -Zxz -z1 --build --root-owner-group "${DEBROOT}" "${DEB_PATH}" >/dev/null

# --- Portable tar.gz ---
mkdir -p "${TARROOT}"
cp -a "${APPDIR}/." "${TARROOT}/"
cat > "${TARROOT}/README.txt" <<EOF
PCViewer ${VERSION} 便携版使用说明
====================================
1. 直接运行 ./bin/PCViewer（启动脚本会自动设置包内动态库与 Qt 插件路径）。
2. 支持命令行打开文件：./bin/PCViewer cloud.pcd
3. 系统要求：x86_64 Linux，具备可用的 OpenGL 与 X11/Wayland 图形环境。
   包内已包含 Qt6、VTK9.3、LASzip、PCL 与 libxcb-cursor 运行库。
   仅依赖系统基础库（glibc、libstdc++、OpenGL/EGL 驱动等）。
4. 详细说明见 share/doc/pcviewer/USER_GUIDE.md。
EOF
TAR_PATH="${DIST_DIR}/pcviewer-${VERSION}-linux-x86_64.tar.gz"
tar -C "${DIST_DIR}" -I 'gzip -6' -cf "${TAR_PATH}" "$(basename "${TARROOT}")"

echo "[package] 完成:"
echo "  .deb : ${DEB_PATH} ($(du -h "${DEB_PATH}" | awk '{print $1}'))"
echo "  tar  : ${TAR_PATH} ($(du -h "${TAR_PATH}" | awk '{print $1}'))"
echo "  解包目录: ${APPDIR}"
