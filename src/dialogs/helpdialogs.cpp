#include "helpdialogs.h"

#include "src/widgets/uihelpers.h"

#include <QDialogButtonBox>
#include <QGridLayout>
#include <QGroupBox>
#include <QLabel>
#include <QPushButton>
#include <QScrollArea>
#include <QVBoxLayout>

namespace pcv::ui {

namespace {

void configureCloseButton(QDialogButtonBox* box, QDialog* dialog)
{
    if (QPushButton* close = box->button(QDialogButtonBox::Close)) {
        close->setText(QObject::tr("关闭"));
    }
    QObject::connect(box, &QDialogButtonBox::rejected, dialog, &QDialog::reject);
    QObject::connect(box, &QDialogButtonBox::accepted, dialog, &QDialog::accept);
}

} // namespace

ShortcutsDialog::ShortcutsDialog(QWidget* parent)
    : QDialog(parent)
{
    setWindowTitle(tr("快捷键与操作说明"));
    setMinimumSize(520, 560);

    auto* root = new QVBoxLayout(this);
    root->setContentsMargins(16, 16, 16, 16);
    root->setSpacing(12);

    auto* scroll = new QScrollArea(this);
    scroll->setWidgetResizable(true);
    scroll->setFrameShape(QFrame::NoFrame);
    scroll->setStyleSheet(QStringLiteral("QScrollArea { background: transparent; border: none; }"));
    auto* content = new QWidget(scroll);
    content->setStyleSheet(QStringLiteral("QWidget { background: transparent; }"));
    auto* contentLayout = new QVBoxLayout(content);
    contentLayout->setContentsMargins(0, 0, 4, 0);
    contentLayout->setSpacing(12);

    auto addShortcutGroup = [&](const QString& title, const QList<QPair<QString, QString>>& rows) {
        auto* group = new QGroupBox(title, content);
        auto* grid = new QGridLayout(group);
        grid->setContentsMargins(12, 16, 12, 12);
        grid->setHorizontalSpacing(16);
        grid->setVerticalSpacing(6);
        for (int i = 0; i < rows.size(); ++i) {
            auto* key = new QLabel(rows.at(i).first, group);
            key->setProperty("role", QStringLiteral("section"));
            auto* desc = new QLabel(rows.at(i).second, group);
            desc->setWordWrap(true);
            grid->addWidget(key, i, 0, Qt::AlignLeft | Qt::AlignTop);
            grid->addWidget(desc, i, 1, Qt::AlignLeft | Qt::AlignTop);
        }
        grid->setColumnStretch(1, 1);
        contentLayout->addWidget(group);
    };

    addShortcutGroup(tr("键盘快捷键"), {
        {tr("Ctrl+O"), tr("打开点云文件")},
        {tr("Ctrl+Shift+E"), tr("导出当前激活图层")},
        {tr("Ctrl+Z"), tr("撤销")},
        {tr("Ctrl+Y / Ctrl+Shift+Z"), tr("重做")},
        {tr("Delete"), tr("移除当前图层中选中的点（视口有焦点时生效）")},
        {tr("Esc"), tr("取消裁剪 / 清除选择（视口有焦点时生效）")},
        {tr("F"), tr("适应全部图层（视口有焦点时生效）")},
        {tr("Shift+F"), tr("适应选中点（视口有焦点时生效）")},
        {tr("Ctrl+Q"), tr("退出程序")},
    });

    addShortcutGroup(tr("鼠标与视口操作"), {
        {tr("右键拖动"), tr("旋转视角（任意工具下）")},
        {tr("中键拖动"), tr("平移视图")},
        {tr("滚轮"), tr("以光标为中心缩放")},
        {tr("左键拖动（浏览）"), tr("旋转视角")},
        {tr("Shift / Ctrl + 选择"), tr("加选 / 减选")},
        {tr("穿透"), tr("选择工具上方按钮：开启后选择视线上的全部点，默认仅选择未被遮挡的可见点")},
        {tr("裁剪盒"), tr("拖动轴对齐裁剪盒手柄或输入数值，再应用保留内部/外部")},
    });

    addShortcutGroup(tr("界面说明"), {
        {tr("场景面板"), tr("图层卡片：眼睛切换显隐，单击激活，双击重命名，右键更多操作")},
        {tr("属性页"), tr("编辑名称、点大小、不透明度、颜色模式（单色/RGB/标量/实例）")},
        {tr("处理页"), tr("选择算法、设置参数并运行；配准结果支持预览、应用或取消")},
        {tr("日志 / 任务"), tr("查看带时间戳的日志级别信息与当前后台任务进度")},
    });

    contentLayout->addStretch(1);
    scroll->setWidget(content);
    root->addWidget(scroll, 1);

    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Close, this);
    configureCloseButton(buttons, this);
    root->addWidget(buttons);
}

AboutDialog::AboutDialog(QWidget* parent)
    : QDialog(parent)
{
    setWindowTitle(tr("关于 PCViewer"));
    setFixedWidth(440);

    auto* root = new QVBoxLayout(this);
    root->setContentsMargins(24, 24, 24, 20);
    root->setSpacing(10);

    auto* brand = new QLabel(QStringLiteral("PCViewer"), this);
    brand->setProperty("role", QStringLiteral("title"));
    brand->setAlignment(Qt::AlignCenter);
    root->addWidget(brand);

    auto* subtitle = new QLabel(tr("轻量级点云可视化与处理桌面程序"), this);
    subtitle->setProperty("role", QStringLiteral("subtitle"));
    subtitle->setAlignment(Qt::AlignCenter);
    root->addWidget(subtitle);

    auto* version = new QLabel(tr("版本 0.1.0"), this);
    version->setAlignment(Qt::AlignCenter);
    root->addWidget(version);

    auto* divider = new QLabel(this);
    divider->setProperty("role", QStringLiteral("divider"));
    root->addWidget(divider);

    auto* description = new QLabel(
        tr("支持 PCD / PLY / XYZ / TXT / CSV / LAS / LAZ 格式的点云导入导出，"
           "提供多图层管理、交互式选择与裁剪、多种赋色模式，以及法线估计、滤波、分割与配准等处理算法。"),
        this);
    description->setWordWrap(true);
    description->setAlignment(Qt::AlignLeft);
    root->addWidget(description);

    auto* tech = new QLabel(tr("技术栈：Qt 6 Widgets · VTK 9.3 · PCL 1.12 · LASzip 3.5 · Eigen 3.4"), this);
    tech->setProperty("role", QStringLiteral("subtitle"));
    tech->setWordWrap(true);
    root->addWidget(tech);

    auto* copyright = new QLabel(tr("© 2026 PCViewer Project"), this);
    copyright->setProperty("role", QStringLiteral("subtitle"));
    copyright->setAlignment(Qt::AlignCenter);
    root->addWidget(copyright);

    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Close, this);
    configureCloseButton(buttons, this);
    root->addWidget(buttons);
}

} // namespace pcv::ui
