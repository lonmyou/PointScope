# PCViewer

轻量级、现代化的桌面点云可视化与处理程序（C++17 / Qt 6 Widgets / VTK 9.3.1 / PCL 1.12.1 / LASzip 3.5.0 / Eigen 3.4）。

默认深色现代扁平界面（支持浅色主题切换），面向 Ubuntu 22.04 x86_64 Linux 桌面；支持多格式点云读写、多图层管理、键鼠 3D 导航、点选/矩形/套索选择（遮挡或穿透）、轴对齐裁剪盒、四种赋色模式（单色、原始 RGB、标量/高程渐变、按实例），以及法线估计、滤波、分割与粗/精配准等内置算法。

## 功能一览

- **多格式 IO**：PCD（读取 ASCII/Binary/Binary Compressed，写出 Binary）、PLY（读取 ASCII/Binary LE/BE，写出 Binary LE）、XYZ/TXT、CSV（自动识别/列映射）、LAS/LAZ（点格式 0–3 读，按扩展名写出 LAS 或 LAZ）。
- **可视化与交互**：多图层渲染与显隐、点大小/不透明度、右键旋转/中键平移/滚轮缩放、七种视角预设、透视/正交切换、适应全部/选中、光标坐标提示、选中上下文栏。
- **选择与编辑**：点选（6px 最近点）、矩形、套索；遮挡选择（仅可见点）与「穿透」选择开关；Shift 加选 / Ctrl 减选；提取、反选、隐藏、移除选中点；轴对齐裁剪盒（保留盒内/盒外）；撤销/重做。
- **赋色**：单色、原始 RGB、标量/高程渐变（Viridis/Turbo/Plasma/Thermal/灰度，自动/手动范围与图例）、按实例（`cluster` 等标签字段，实例显隐）。
- **算法**：法线估计；体素降采样、直通滤波、统计离群滤波、半径离群滤波；RANSAC 模型分割（平面/球体/圆柱）、欧式聚类、区域生长；FPFH+SAC-IA 粗配准、带法线点到面 ICP、GICP 精配准；配准支持指标、预览、应用/取消。
- **工程能力**：后台任务与进度/取消、属性与参数元数据驱动表单、日志面板、主题/窗口/布局持久化、Linux `.deb` 与便携 `.tar.gz` 打包、5M 点性能基线、26 项单元与验收测试。

## 快速开始

```bash
# 1. 准备依赖（Qt 6 / VTK 9.3.1 / LASzip 3.5.0，已就绪会跳过）
scripts/bootstrap_deps.sh

# 2. Release 构建
scripts/build.sh

# 3. 运行（构建产物已写入本地 RPATH，可直接运行）
./build/bin/PCViewer
./build/bin/PCViewer tests/fixtures/files/pcd_ascii.pcd
```

测试：

```bash
QT_QPA_PLATFORM=offscreen ctest --test-dir build --output-on-failure
```

打包：

```bash
scripts/package.sh
# 生成 dist/pcviewer_0.1.0_amd64.deb 与 dist/pcviewer-0.1.0-linux-x86_64.tar.gz
```

## 目录结构

```text
include/pcv/          公开契约头文件（零 VTK/PCL/Eigen 泄露）
src/platform/         Logger、ThemeManager、AppSettings
src/core/             图层/点云数据模型、Document、撤销命令
src/io/               PCD/PLY/XYZ/CSV/LAS/LAZ 读写与分发
src/render/           VTK 视口、图层渲染、选择/裁剪交互、渐变调色
src/algorithms/       法线、滤波、分割、配准与参数元数据
src/workers/          后台任务执行器
src/app/ src/panels/ src/widgets/ src/dialogs/   主窗口、面板、对话框与 UI 辅助
resources/theme/      深浅主题 QSS 与资源
tests/                单元测试、验收测试与测试数据
docs/                 文档
scripts/              依赖引导、构建、打包脚本
packaging/            desktop 文件、图标与随包依赖
```

## 技术栈与依赖约束

- Qt 6.8.3（系统或 `/home/you/Qt/6.8.3/gcc_64`）
- 本地构建的 VTK 9.3.1（Qt6 支持，`third_party/install/vtk`），不使用系统 VTK 9.1
- 本地构建的 LASzip 3.5.0（`third_party/install/laszip`）
- 系统 PCL 1.12.1 仅选择性链接非 VTK 组件（common/filters/features/registration/segmentation/search/kdtree/octree/sample_consensus），避免 Qt5/系统 VTK 冲突
- UI 面板与控件不依赖 VTK/PCL；算法在后台线程对不可变点云快照运行，不直接触碰 UI/Document
- 发布包捆绑 Qt6/VTK9/PCL/LASzip 动态库、Qt 平台插件与 `libxcb-cursor.so.0`，可在标准 Ubuntu 22.04 桌面独立运行
