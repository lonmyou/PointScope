#!/usr/bin/env bash
# PCViewer 构建脚本：配置 + 编译（可选运行测试）。
#
# 用法：
#   scripts/build.sh [BUILD_DIR] [选项]
#
# 示例：
#   scripts/build.sh                         # 默认 Release 构建到 ./build
#   scripts/build.sh build-agent-a0          # 使用独立构建目录
#   scripts/build.sh -B build --debug -j 8   # Debug 构建、8 并行
#   scripts/build.sh --test                  # 构建后运行 ctest（offscreen）

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"

BUILD_DIR="${ROOT_DIR}/build"
BUILD_TYPE="Release"
JOBS="$( (nproc 2>/dev/null || echo 4) )"
RUN_TESTS=0
CLEAN=0

usage() {
  cat <<EOF
用法: $(basename "$0") [BUILD_DIR] [选项]

选项:
  -B, --build-dir DIR     构建目录（默认: ${ROOT_DIR}/build；也可直接作为首个位置参数）
  -t, --build-type TYPE   构建类型（默认: Release）
      --debug             等价于 --build-type Debug
  -j, --jobs N            并行任务数（默认: CPU 核数）
      --test              构建完成后以 QT_QPA_PLATFORM=offscreen 运行 ctest
      --clean             构建前删除构建目录
  -h, --help              显示本帮助
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    -B|--build-dir)
      [[ $# -ge 2 ]] || { echo "错误: $1 需要参数" >&2; exit 2; }
      BUILD_DIR="$2"; shift 2 ;;
    -t|--build-type)
      [[ $# -ge 2 ]] || { echo "错误: $1 需要参数" >&2; exit 2; }
      BUILD_TYPE="$2"; shift 2 ;;
    --debug) BUILD_TYPE="Debug"; shift ;;
    -j|--jobs)
      [[ $# -ge 2 ]] || { echo "错误: $1 需要参数" >&2; exit 2; }
      JOBS="$2"; shift 2 ;;
    --test) RUN_TESTS=1; shift ;;
    --clean) CLEAN=1; shift ;;
    -h|--help) usage; exit 0 ;;
    -*) echo "错误: 未知选项: $1" >&2; usage >&2; exit 2 ;;
    *)
      BUILD_DIR="$1"; shift ;;
  esac
done

# 相对构建目录按当前工作目录解释（与 cmake 习惯一致）。
if [[ "$BUILD_DIR" != /* ]]; then
  BUILD_DIR="$(pwd)/${BUILD_DIR}"
fi

echo "[build] 项目目录: ${ROOT_DIR}"
echo "[build] 构建目录: ${BUILD_DIR}"
echo "[build] 构建类型: ${BUILD_TYPE}，并行任务: ${JOBS}"

if [[ ! -d "${ROOT_DIR}/third_party/install/vtk" || ! -d "${ROOT_DIR}/third_party/install/laszip" ]]; then
  echo "[build][提示] 未检测到 third_party/install/vtk 或 third_party/install/laszip；如依赖尚未准备，请先运行 scripts/bootstrap_deps.sh" >&2
fi

if [[ "$CLEAN" -eq 1 && -d "$BUILD_DIR" ]]; then
  echo "[build] 清理构建目录: ${BUILD_DIR}"
  rm -rf "$BUILD_DIR"
fi

echo "[build] 配置 CMake..."
cmake -S "$ROOT_DIR" -B "$BUILD_DIR" -DCMAKE_BUILD_TYPE="$BUILD_TYPE"

echo "[build] 编译..."
cmake --build "$BUILD_DIR" -j"$JOBS"

if [[ "$RUN_TESTS" -eq 1 ]]; then
  echo "[build] 运行测试（QT_QPA_PLATFORM=offscreen）..."
  QT_QPA_PLATFORM=offscreen ctest --test-dir "$BUILD_DIR" --output-on-failure
fi

echo "[build] 完成。"
