#!/usr/bin/env bash
# PCViewer 第三方依赖引导脚本（可重复运行、幂等、无需 sudo）。
#
# 功能：
#   1. 检测 Qt 6（CMAKE_PREFIX_PATH / 常见安装路径 / 系统 apt qt6）。
#   2. 检测并按需下载、构建、安装 VTK 9.3.1（Qt6 模块化构建）到 third_party/install/vtk。
#   3. 检测并按需下载、修补（C++17）、构建、安装 LASzip 3.5.0 到 third_party/install/laszip。
#
# 用法：
#   scripts/bootstrap_deps.sh [--force] [--skip-vtk] [--skip-laszip] [--help]
#
# 环境变量：
#   QT_PREFIX          Qt 6 安装前缀（例如 /home/you/Qt/6.8.3/gcc_64）
#   PCV_DEPS_CACHE     源码/下载缓存目录（默认 ~/.local/pcv-deps）
#   JOBS               并行编译任务数（默认 nproc）
#   VTK_SRC            VTK 源码目录（可选，覆盖默认缓存路径）
#   LASZIP_SRC         LASzip 源码目录（可选，覆盖默认缓存路径）

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"

FORCE=0
SKIP_VTK=0
SKIP_LASZIP=0

usage() {
  cat <<EOF
用法: $(basename "$0") [选项]

选项:
  --force        即使已安装也重新构建依赖（会复用/重配构建目录）
  --skip-vtk     跳过 VTK 检查与构建
  --skip-laszip  跳过 LASzip 检查与构建
  -h, --help     显示本帮助

环境变量:
  QT_PREFIX        Qt 6 安装前缀（默认自动探测）
  PCV_DEPS_CACHE   源码与下载缓存目录（默认 ~/.local/pcv-deps）
  JOBS             并行任务数（默认 \$(nproc)）
  VTK_SRC          VTK 源码目录覆盖
  LASZIP_SRC       LASzip 源码目录覆盖
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --force) FORCE=1 ;;
    --skip-vtk) SKIP_VTK=1 ;;
    --skip-laszip) SKIP_LASZIP=1 ;;
    -h|--help) usage; exit 0 ;;
    *) echo "错误: 未知参数: $1" >&2; usage >&2; exit 2 ;;
  esac
  shift
done

log()  { printf '[bootstrap] %s\n' "$*"; }
warn() { printf '[bootstrap][警告] %s\n' "$*" >&2; }
die()  { printf '[bootstrap][错误] %s\n' "$*" >&2; exit 1; }

JOBS="${JOBS:-$( (nproc 2>/dev/null || echo 4) )}"
DEPS_CACHE="${PCV_DEPS_CACHE:-${HOME}/.local/pcv-deps}"
SRC_CACHE="${DEPS_CACHE}/src"
VTK_VERSION="9.3.1"
LASZIP_VERSION="3.5.0"
VTK_INSTALL_DIR="${ROOT_DIR}/third_party/install/vtk"
LASZIP_INSTALL_DIR="${ROOT_DIR}/third_party/install/laszip"
VTK_BUILD_DIR="${ROOT_DIR}/third_party/build/vtk"
LASZIP_BUILD_DIR="${ROOT_DIR}/third_party/build/laszip"

for tool in cmake tar; do
  command -v "$tool" >/dev/null 2>&1 || die "缺少必需工具: $tool"
done

mkdir -p "${SRC_CACHE}"

download_file() {
  local url="$1"
  local dest="$2"
  local tmp="${dest}.part.$$"
  log "下载 ${url}"
  if command -v curl >/dev/null 2>&1; then
    curl -fL --retry 3 --connect-timeout 20 -o "$tmp" "$url" || { rm -f "$tmp"; return 1; }
  elif command -v wget >/dev/null 2>&1; then
    wget -O "$tmp" "$url" || { rm -f "$tmp"; return 1; }
  else
    rm -f "$tmp"
    die "需要 curl 或 wget 下载依赖源码"
  fi
  mv "$tmp" "$dest"
}

download_first() {
  # 依次尝试多个 URL，成功返回 0。
  local dest="$1"
  shift
  if [[ -f "$dest" && -s "$dest" ]]; then
    log "复用已下载源码包: ${dest}"
    return 0
  fi
  local url
  for url in "$@"; do
    if download_file "$url" "$dest"; then
      return 0
    fi
    warn "下载失败，尝试下一个地址: ${url}"
  done
  return 1
}

# ---------------------------------------------------------------------------
# 1. Qt 6 检测
# ---------------------------------------------------------------------------
QT_FOUND_PREFIX=""
detect_qt() {
  local candidates=()
  if [[ -n "${QT_PREFIX:-}" ]]; then
    candidates+=("${QT_PREFIX}")
  fi
  if [[ -n "${CMAKE_PREFIX_PATH:-}" ]]; then
    local IFS=':'
    for p in ${CMAKE_PREFIX_PATH}; do
      [[ -n "$p" ]] && candidates+=("$p")
    done
  fi
  candidates+=(
    "${HOME}/Qt/6.8.3/gcc_64"
    "/home/you/Qt/6.8.3/gcc_64"
    "/opt/Qt/6.8.3/gcc_64"
    "/usr"
  )

  local prefix subdir
  for prefix in "${candidates[@]}"; do
    [[ -z "$prefix" ]] && continue
    for subdir in lib/cmake lib/x86_64-linux-gnu/cmake lib64/cmake; do
      if [[ -f "${prefix}/${subdir}/Qt6/Qt6Config.cmake" ]]; then
        QT_FOUND_PREFIX="$prefix"
        return 0
      fi
    done
  done
  return 1
}

if detect_qt; then
  log "检测到 Qt 6: ${QT_FOUND_PREFIX}"
else
  cat >&2 <<'EOF'
[bootstrap][错误] 未检测到 Qt 6 开发包。
请任选其一：
  1) 使用 Qt 官方安装器/aqt 安装 Qt 6.8.3 到 ~/Qt/6.8.3/gcc_64，并设置：
       export QT_PREFIX=$HOME/Qt/6.8.3/gcc_64
       export CMAKE_PREFIX_PATH="$QT_PREFIX:$CMAKE_PREFIX_PATH"
  2) 通过系统包管理器安装 Qt 6（需管理员权限，本脚本不会调用 sudo）：
       sudo apt-get install qt6-base-dev qt6-svg-dev qt6-tools-dev libqt6opengl6-dev
EOF
  exit 1
fi

# ---------------------------------------------------------------------------
# 2. VTK 9.3.1（模块化 Qt6 构建）
# ---------------------------------------------------------------------------
find_vtk_config() {
  local cfg
  cfg="$(find "${VTK_INSTALL_DIR}" -maxdepth 4 -type f \
          \( -name 'vtk-config.cmake' -o -name 'VTKConfig.cmake' \) 2>/dev/null | head -n 1 || true)"
  [[ -n "$cfg" ]]
}

if [[ "$SKIP_VTK" -eq 1 ]]; then
  log "已跳过 VTK（--skip-vtk）"
elif [[ "$FORCE" -eq 0 ]] && find_vtk_config; then
  log "VTK 已安装: ${VTK_INSTALL_DIR}（跳过）"
else
  log "开始准备 VTK ${VTK_VERSION}（Qt6 模块化构建）"
  if [[ -n "${VTK_SRC:-}" ]]; then
    VTK_SRC_DIR="$VTK_SRC"
  else
    VTK_SRC_DIR="${SRC_CACHE}/VTK-${VTK_VERSION}"
  fi

  if [[ ! -f "${VTK_SRC_DIR}/CMakeLists.txt" ]]; then
    tarball="${SRC_CACHE}/VTK-${VTK_VERSION}.tar.gz"
    download_first "$tarball" \
      "https://www.vtk.org/files/release/9.3/VTK-${VTK_VERSION}.tar.gz" \
      "https://github.com/Kitware/VTK/archive/refs/tags/v${VTK_VERSION}.tar.gz" \
      || die "无法下载 VTK ${VTK_VERSION} 源码"
    log "解压 VTK 源码到 ${SRC_CACHE}"
    tar -xzf "$tarball" -C "$SRC_CACHE"
    if [[ ! -d "$VTK_SRC_DIR" ]]; then
      # GitHub 归档可能解压为 vtk-9.3.1 等名称，尝试定位。
      extracted="$(find "$SRC_CACHE" -maxdepth 1 -type d -iname "vtk-${VTK_VERSION}*" | head -n 1 || true)"
      [[ -n "$extracted" ]] && mv "$extracted" "$VTK_SRC_DIR"
    fi
  else
    log "复用本地 VTK 源码: ${VTK_SRC_DIR}"
  fi
  [[ -f "${VTK_SRC_DIR}/CMakeLists.txt" ]] || die "VTK 源码不完整: ${VTK_SRC_DIR}"

  if [[ "$FORCE" -eq 1 ]]; then
    rm -rf "$VTK_BUILD_DIR"
  fi

  if [[ ! -f "${VTK_BUILD_DIR}/CMakeCache.txt" ]]; then
    log "配置 VTK（Release，共享库，仅启用所需模块）"
    cmake -S "$VTK_SRC_DIR" -B "$VTK_BUILD_DIR" \
      -DCMAKE_BUILD_TYPE=Release \
      -DCMAKE_INSTALL_PREFIX="$VTK_INSTALL_DIR" \
      -DCMAKE_PREFIX_PATH="$QT_FOUND_PREFIX" \
      -DBUILD_SHARED_LIBS=ON \
      -DVTK_GROUP_ENABLE_Qt=WANT \
      -DVTK_GROUP_ENABLE_Rendering=DONT_WANT \
      -DVTK_GROUP_ENABLE_StandAlone=DONT_WANT \
      -DVTK_GROUP_ENABLE_Imaging=DONT_WANT \
      -DVTK_GROUP_ENABLE_MPI=NO \
      -DVTK_GROUP_ENABLE_Views=DONT_WANT \
      -DVTK_GROUP_ENABLE_Web=DONT_WANT \
      -DVTK_MODULE_ENABLE_VTK_RenderingCore=YES \
      -DVTK_MODULE_ENABLE_VTK_RenderingOpenGL2=YES \
      -DVTK_MODULE_ENABLE_VTK_RenderingFreeType=YES \
      -DVTK_MODULE_ENABLE_VTK_InteractionStyle=YES \
      -DVTK_MODULE_ENABLE_VTK_InteractionWidgets=YES \
      -DVTK_MODULE_ENABLE_VTK_GUISupportQt=YES \
      -DVTK_MODULE_ENABLE_VTK_GUISupportQtQuick=NO \
      -DVTK_MODULE_ENABLE_VTK_GUISupportQtSQL=NO \
      -DVTK_MODULE_ENABLE_VTK_FiltersCore=YES \
      -DVTK_MODULE_ENABLE_VTK_FiltersGeneral=YES \
      -DVTK_MODULE_ENABLE_VTK_FiltersSources=YES \
      -DVTK_BUILD_TESTING=OFF \
      -DVTK_BUILD_EXAMPLES=OFF \
      -DVTK_WRAP_PYTHON=OFF \
      -DVTK_WRAP_JAVA=OFF \
      -DVTK_WRAP_TCL=OFF \
      -DVTK_ENABLE_KITS=OFF \
      -DVTK_SMP_IMPLEMENTATION_TYPE=Sequential
  else
    log "复用已有 VTK 构建目录: ${VTK_BUILD_DIR}"
  fi

  log "编译 VTK（${JOBS} 个并行任务，首次编译耗时较长，请耐心等待）"
  cmake --build "$VTK_BUILD_DIR" -j"$JOBS"
  log "安装 VTK 到 ${VTK_INSTALL_DIR}"
  cmake --install "$VTK_BUILD_DIR"

  find_vtk_config || die "VTK 安装后未找到 vtk-config.cmake，请检查 ${VTK_INSTALL_DIR}"
  log "VTK 安装完成: ${VTK_INSTALL_DIR}"
fi

# ---------------------------------------------------------------------------
# 3. LASzip 3.5.0（C++17 修补后构建）
# ---------------------------------------------------------------------------
laszip_installed() {
  [[ -f "${LASZIP_INSTALL_DIR}/include/laszip/laszip_api.h" ]] && \
  { [[ -e "${LASZIP_INSTALL_DIR}/lib/liblaszip_api.so" ]] || \
    [[ -e "${LASZIP_INSTALL_DIR}/lib/liblaszip_api.a" ]]; }
}

patch_laszip_source() {
  local src="$1"
  local unix_opts="${src}/cmake/unix_compiler_options.cmake"
  local macros="${src}/cmake/macros.cmake"
  [[ -f "$unix_opts" ]] || die "缺少文件: $unix_opts"
  [[ -f "$macros" ]] || die "缺少文件: $macros"

  log "修补 LASzip CMake 源码为 C++17（unix_compiler_options.cmake / macros.cmake）"
  # 将 -std=c++11 / -std=gnu++11 / -std=c++0x 统一提升为 -std=c++17。
  sed -i -E \
    -e 's/-std=(c\+\+|gnu\+\+)11/-std=c++17/g' \
    -e 's/-std=c\+\+0x/-std=c++17/g' \
    "$unix_opts"
  # 目标级 CXX_STANDARD 11 -> 17。
  sed -i -E 's/(CXX_STANDARD[[:space:]]+)11/\117/g' "$macros"

  if grep -Eq -- '-std=(c\+\+|gnu\+\+)(11|0x)' "$unix_opts"; then
    warn "unix_compiler_options.cmake 中仍存在旧 C++ 标准标记，请手动检查"
  fi
  if grep -Eq 'CXX_STANDARD[[:space:]]+11' "$macros"; then
    warn "macros.cmake 中仍存在 CXX_STANDARD 11，请手动检查"
  fi
}

if [[ "$SKIP_LASZIP" -eq 1 ]]; then
  log "已跳过 LASzip（--skip-laszip）"
elif [[ "$FORCE" -eq 0 ]] && laszip_installed; then
  log "LASzip 已安装: ${LASZIP_INSTALL_DIR}（跳过）"
else
  log "开始准备 LASzip ${LASZIP_VERSION}"
  if [[ -n "${LASZIP_SRC:-}" ]]; then
    LASZIP_SRC_DIR="$LASZIP_SRC"
  else
    LASZIP_SRC_DIR="${SRC_CACHE}/LASzip-${LASZIP_VERSION}"
  fi

  if [[ ! -f "${LASZIP_SRC_DIR}/CMakeLists.txt" ]]; then
    tarball="${SRC_CACHE}/LASzip-${LASZIP_VERSION}.tar.gz"
    download_first "$tarball" \
      "https://github.com/LASzip/LASzip/archive/refs/tags/${LASZIP_VERSION}.tar.gz" \
      || die "无法下载 LASzip ${LASZIP_VERSION} 源码"
    log "解压 LASzip 源码到 ${SRC_CACHE}"
    tar -xzf "$tarball" -C "$SRC_CACHE"
    if [[ ! -d "$LASZIP_SRC_DIR" ]]; then
      extracted="$(find "$SRC_CACHE" -maxdepth 1 -type d -iname "laszip-${LASZIP_VERSION}*" | head -n 1 || true)"
      [[ -n "$extracted" ]] && mv "$extracted" "$LASZIP_SRC_DIR"
    fi
  else
    log "复用本地 LASzip 源码: ${LASZIP_SRC_DIR}"
  fi
  [[ -f "${LASZIP_SRC_DIR}/CMakeLists.txt" ]] || die "LASzip 源码不完整: ${LASZIP_SRC_DIR}"

  patch_laszip_source "$LASZIP_SRC_DIR"

  if [[ "$FORCE" -eq 1 ]]; then
    rm -rf "$LASZIP_BUILD_DIR"
  fi

  if [[ ! -f "${LASZIP_BUILD_DIR}/CMakeCache.txt" ]]; then
    log "配置 LASzip"
    cmake -S "$LASZIP_SRC_DIR" -B "$LASZIP_BUILD_DIR" \
      -DCMAKE_BUILD_TYPE=Release \
      -DCMAKE_INSTALL_PREFIX="$LASZIP_INSTALL_DIR" \
      -DBUILD_SHARED_LIBS=ON \
      -DLASZIP_BUILD_STATIC=OFF
  else
    log "复用已有 LASzip 构建目录: ${LASZIP_BUILD_DIR}"
  fi

  log "编译并安装 LASzip（${JOBS} 个并行任务）"
  cmake --build "$LASZIP_BUILD_DIR" -j"$JOBS"
  cmake --install "$LASZIP_BUILD_DIR"

  laszip_installed || die "LASzip 安装后未找到头文件或库，请检查 ${LASZIP_INSTALL_DIR}"
  log "LASzip 安装完成: ${LASZIP_INSTALL_DIR}"
fi

# ---------------------------------------------------------------------------
# 4. 汇总与下一步提示
# ---------------------------------------------------------------------------
cat <<EOF

============================================================
依赖检查完成：
  Qt 6       : ${QT_FOUND_PREFIX}
  VTK        : ${VTK_INSTALL_DIR}
  LASzip     : ${LASZIP_INSTALL_DIR}
  PCL        : 使用系统安装（/usr，仅链接非 VTK 组件）

下一步：
  scripts/build.sh                       # 默认构建到 build/
  scripts/build.sh --test                # 构建并运行全部测试（offscreen）
  scripts/build.sh build-agent-a0        # 指定独立构建目录
============================================================
EOF
