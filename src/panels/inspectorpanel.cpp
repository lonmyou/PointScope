#include "inspectorpanel.h"

#include "pcv/algorithms/algorithm.h"
#include "pcv/algorithms/registry.h"
#include "pcv/algorithms/runner.h"
#include "pcv/core/document.h"
#include "pcv/platform/logging.h"
#include "pcv/platform/theme.h"
#include "src/widgets/colorpalette.h"
#include "src/widgets/icons.h"
#include "src/widgets/uihelpers.h"

#include <QCheckBox>
#include <QColorDialog>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QFontDatabase>
#include <QFormLayout>
#include <QFrame>
#include <QGridLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QHash>
#include <QLabel>
#include <QLineEdit>
#include <QPointer>
#include <QProgressBar>
#include <QPushButton>
#include <QScrollArea>
#include <QSet>
#include <QSignalBlocker>
#include <QSlider>
#include <QSpinBox>
#include <QStackedWidget>
#include <QStandardItemModel>
#include <QTabWidget>
#include <QToolButton>
#include <QTreeWidget>
#include <QTreeWidgetItem>
#include <QVBoxLayout>
#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>

namespace pcv::ui {

namespace {

QString oneLine(const QString& text)
{
    QString out = text;
    out.replace(QLatin1Char('\n'), QStringLiteral(" | "));
    return out;
}

int decimalsFromMagnitude(double value)
{
    if (!(value > 0.0) || !std::isfinite(value) || value >= 1.0) {
        return 0;
    }
    const int d = static_cast<int>(std::ceil(-std::log10(value) - 1e-9));
    return std::max(0, d);
}

int decimalsForParam(const pcv::algo::ParamSpec& spec)
{
    int decimals = 3;
    const double defValue = spec.defaultValue.toDouble();
    decimals = std::max(decimals, decimalsFromMagnitude(std::abs(defValue)));
    if (spec.step > 0.0) {
        decimals = std::max(decimals, decimalsFromMagnitude(spec.step));
    }
    return qBound(3, decimals, 9);
}

double defaultStepFor(const pcv::algo::ParamSpec& spec)
{
    if (spec.step > 0.0) {
        return spec.step;
    }
    const double defValue = spec.defaultValue.toDouble();
    return std::abs(defValue) >= 1.0 ? 0.1 : 0.01;
}

void disableComboItem(QComboBox* combo, int index)
{
    if (!combo || index < 0) {
        return;
    }
    if (auto* model = qobject_cast<QStandardItemModel*>(combo->model())) {
        if (QStandardItem* item = model->item(index)) {
            item->setEnabled(false);
        }
    } else {
        combo->setItemData(index, QVariant(0), Qt::UserRole - 1);
    }
}

void setLabelRole(QLabel* label, const char* role)
{
    if (!label) {
        return;
    }
    label->setProperty("role", QString::fromLatin1(role));
    repolish(label);
}

QString metricLabel(const QString& key)
{
    if (key == QLatin1String("fitness")) {
        return QStringLiteral("重合度 (fitness)");
    }
    if (key == QLatin1String("rmse")) {
        return QStringLiteral("均方根误差 (RMSE)");
    }
    if (key == QLatin1String("iterations")) {
        return QStringLiteral("迭代次数");
    }
    if (key == QLatin1String("converged")) {
        return QStringLiteral("是否收敛");
    }
    if (key == QLatin1String("inlierCount")) {
        return QStringLiteral("内点数量");
    }
    if (key == QLatin1String("clusterCount")) {
        return QStringLiteral("簇数量");
    }
    if (key == QLatin1String("pointCount")) {
        return QStringLiteral("点数量");
    }
    return key;
}

QString metricValue(const QString& key, const QString& value)
{
    if (key == QLatin1String("converged")) {
        if (value.compare(QLatin1String("true"), Qt::CaseInsensitive) == 0) {
            return QStringLiteral("是");
        }
        if (value.compare(QLatin1String("false"), Qt::CaseInsensitive) == 0) {
            return QStringLiteral("否");
        }
    }
    return value;
}

QString effectiveLabelField(const pcv::Layer& layer)
{
    if (!layer.data) {
        return QString();
    }
    const QStringList fields = layer.data->labelFields();
    if (fields.isEmpty()) {
        return QString();
    }
    if (!layer.color.labelField.isEmpty() && fields.contains(layer.color.labelField)) {
        return layer.color.labelField;
    }
    return fields.first();
}

quint64 countVisiblePoints(const pcv::Layer& layer)
{
    if (!layer.visible || !layer.data) {
        return 0;
    }
    const size_t n = layer.data->size();
    if (layer.hidden.empty() && layer.hiddenLabels.isEmpty()) {
        return static_cast<quint64>(n);
    }
    const QString field = effectiveLabelField(layer);
    const std::vector<qint32>* labels = nullptr;
    if (!field.isEmpty() && layer.data->hasLabels(field)) {
        labels = &layer.data->labels(field);
    }
    quint64 visible = 0;
    for (size_t i = 0; i < n; ++i) {
        if (layer.isPointHidden(i)) {
            continue;
        }
        if (labels && i < labels->size() && layer.hiddenLabels.contains((*labels)[i])) {
            continue;
        }
        ++visible;
    }
    return visible;
}

} // namespace

struct InspectorPanel::Private {
    struct ParamControl {
        pcv::algo::ParamSpec spec;
        QWidget* widget = nullptr;
    };
    struct PendingResult {
        bool valid = false;
        QString algorithmId;
        QString algorithmName;
        pcv::algo::AlgorithmSpec spec;
        pcv::algo::AlgorithmRequest request;
        pcv::algo::AlgorithmOutput output;
        bool previewActive = false;
        bool applied = false;
    };
    struct LastRegistration {
        bool valid = false;
        pcv::LayerId sourceLayerId = pcv::kInvalidLayerId;
        pcv::LayerId targetLayerId = pcv::kInvalidLayerId;
        pcv::Mat4d transform;
    };
    struct LabelStat {
        qint32 id = 0;
        QString name;
        quint64 count = 0;
    };

    InspectorPanel* q = nullptr;
    QPointer<pcv::Document> document;
    QPointer<pcv::algo::AlgorithmRunner> runner;
    QList<QMetaObject::Connection> docConnections;
    QList<QMetaObject::Connection> runnerConnections;
    QTabWidget* tabs = nullptr;
    bool updating = false;

    // ---- Property page ----
    QStackedWidget* propStack = nullptr;
    QLabel* propEmptyLabel = nullptr;
    QScrollArea* propScroll = nullptr;
    QWidget* propContent = nullptr;
    QVBoxLayout* propContentLayout = nullptr;
    bool propFormBuilt = false;
    pcv::LayerId propLayerId = pcv::kInvalidLayerId;

    QLineEdit* nameEdit = nullptr;
    QLabel* statsTypeLabel = nullptr;
    QLabel* statsCountLabel = nullptr;
    QLabel* statsVisibleLabel = nullptr;
    QLabel* statsSelectedLabel = nullptr;
    QLabel* statsMinLabel = nullptr;
    QLabel* statsMaxLabel = nullptr;
    QCheckBox* visibleCheck = nullptr;
    QSlider* pointSizeSlider = nullptr;
    QDoubleSpinBox* pointSizeSpin = nullptr;
    QSlider* opacitySlider = nullptr;
    QLabel* opacityValueLabel = nullptr;
    QComboBox* colorModeCombo = nullptr;
    QWidget* singleWidget = nullptr;
    QPushButton* singleColorButton = nullptr;
    QWidget* rgbWidget = nullptr;
    QLabel* rgbWarningLabel = nullptr;
    QWidget* scalarWidget = nullptr;
    QComboBox* scalarFieldCombo = nullptr;
    QComboBox* colormapCombo = nullptr;
    QCheckBox* autoRangeCheck = nullptr;
    QDoubleSpinBox* rangeMinSpin = nullptr;
    QDoubleSpinBox* rangeMaxSpin = nullptr;
    QLabel* rangeHintLabel = nullptr;
    QWidget* labelWidget = nullptr;
    QComboBox* labelFieldCombo = nullptr;
    QLabel* labelWarningLabel = nullptr;
    QTreeWidget* labelTree = nullptr;
    QLabel* labelTotalLabel = nullptr;

    pcv::PointCloudData::Ptr statsData;
    bool cachedBoundsValid = false;
    pcv::Bounds cachedBounds;
    quint64 cachedVisibleCount = 0;

    pcv::PointCloudData::Ptr scalarCacheData;
    QString scalarCacheField;
    bool scalarCacheValid = false;
    double scalarCacheMin = 0.0;
    double scalarCacheMax = 0.0;

    pcv::PointCloudData::Ptr labelStatsData;
    QString labelStatsField;
    QVector<LabelStat> labelStats;
    pcv::PointCloudData::Ptr labelTreeData;
    QString labelTreeField;
    QMap<qint32, QToolButton*> labelEyeButtons;

    // ---- Process page ----
    QScrollArea* processScroll = nullptr;
    QWidget* processContent = nullptr;
    QVBoxLayout* processLayout = nullptr;
    QVBoxLayout* algoListLayout = nullptr;
    QMap<QString, QPushButton*> algoButtons;
    QString algoSignature;
    QString selectedAlgoId;
    pcv::algo::AlgorithmSpec selectedSpec;
    bool hasSelectedSpec = false;
    QString paramFormAlgoId;

    QGroupBox* paramGroup = nullptr;
    QLabel* algoDescriptionLabel = nullptr;
    QLabel* inputLayerLabel = nullptr;
    QWidget* targetRowWidget = nullptr;
    QComboBox* targetCombo = nullptr;
    QLabel* targetHintLabel = nullptr;
    QWidget* initialTransformRow = nullptr;
    QCheckBox* initialTransformCheck = nullptr;
    QVBoxLayout* paramHostLayout = nullptr;
    QList<ParamControl> paramControls;
    QLabel* runMessageLabel = nullptr;
    QPushButton* runButton = nullptr;
    QWidget* taskStatusRow = nullptr;
    QPushButton* taskCancelButton = nullptr;
    QProgressBar* taskProgress = nullptr;
    QLabel* taskStageLabel = nullptr;
    QGroupBox* resultGroup = nullptr;
    QVBoxLayout* resultLayout = nullptr;
    QLabel* resultStatusLabel = nullptr;
    QCheckBox* previewCheck = nullptr;
    QPushButton* applyButton = nullptr;
    QPushButton* discardResultButton = nullptr;

    bool running = false;
    quint64 currentTaskId = 0;
    QString currentAlgorithmId;
    PendingResult pending;
    LastRegistration lastReg;

    // ---------------------------------------------------------------- helpers
    const pcv::Layer* activeLayer() const
    {
        if (!document) {
            return nullptr;
        }
        return document->layer(document->activeLayerId());
    }

    QString algorithmName(const QString& id) const
    {
        const pcv::algo::AlgorithmSpec* spec = pcv::algo::AlgorithmRegistry::instance().specification(id);
        if (spec && !spec->name.isEmpty()) {
            return spec->name;
        }
        return id;
    }

    void applyThemeStyle()
    {
        const auto& tm = pcv::platform::ThemeManager::instance();
        const QColor panel = tm.color(QStringLiteral("panel"));
        QString css = QStringLiteral("QWidget#inspectorPanel { background-color: %1; }").arg(panel.name());
        q->setStyleSheet(css);
    }

    void resetPropPointers()
    {
        nameEdit = nullptr;
        statsTypeLabel = statsCountLabel = statsVisibleLabel = statsSelectedLabel = nullptr;
        statsMinLabel = statsMaxLabel = nullptr;
        visibleCheck = nullptr;
        pointSizeSlider = nullptr;
        pointSizeSpin = nullptr;
        opacitySlider = nullptr;
        opacityValueLabel = nullptr;
        colorModeCombo = nullptr;
        singleWidget = nullptr;
        singleColorButton = nullptr;
        rgbWidget = nullptr;
        rgbWarningLabel = nullptr;
        scalarWidget = nullptr;
        scalarFieldCombo = nullptr;
        colormapCombo = nullptr;
        autoRangeCheck = nullptr;
        rangeMinSpin = nullptr;
        rangeMaxSpin = nullptr;
        rangeHintLabel = nullptr;
        labelWidget = nullptr;
        labelFieldCombo = nullptr;
        labelWarningLabel = nullptr;
        labelTree = nullptr;
        labelTotalLabel = nullptr;
        labelEyeButtons.clear();
    }

    void resetResultPointers()
    {
        resultStatusLabel = nullptr;
        previewCheck = nullptr;
        applyButton = nullptr;
        discardResultButton = nullptr;
    }

    void ensureScalarRange(const pcv::PointCloudData::Ptr& data, const QString& field)
    {
        if (scalarCacheData == data && scalarCacheField == field) {
            return;
        }
        scalarCacheData = data;
        scalarCacheField = field;
        scalarCacheValid = false;
        if (!data || field.isEmpty()) {
            return;
        }
        const size_t n = data->size();
        double lo = std::numeric_limits<double>::infinity();
        double hi = -std::numeric_limits<double>::infinity();
        bool any = false;
        for (size_t i = 0; i < n; ++i) {
            const double v = static_cast<double>(data->scalarValue(field, i));
            if (!std::isfinite(v)) {
                continue;
            }
            if (!any) {
                lo = hi = v;
                any = true;
            } else {
                if (v < lo) {
                    lo = v;
                }
                if (v > hi) {
                    hi = v;
                }
            }
        }
        if (any) {
            scalarCacheValid = true;
            scalarCacheMin = lo;
            scalarCacheMax = hi;
        }
    }

    void ensureLabelStats(const pcv::PointCloudData::Ptr& data, const QString& field)
    {
        if (labelStatsData == data && labelStatsField == field) {
            return;
        }
        labelStatsData = data;
        labelStatsField = field;
        labelStats.clear();
        if (!data || field.isEmpty() || !data->hasLabels(field)) {
            return;
        }
        const QList<qint32> unique = data->uniqueLabels(field);
        const auto& labels = data->labels(field);
        QHash<qint32, int> index;
        index.reserve(unique.size() * 2);
        for (int i = 0; i < unique.size(); ++i) {
            index.insert(unique.at(i), i);
        }
        QVector<quint64> counts(unique.size(), 0);
        for (qint32 v : labels) {
            const auto it = index.constFind(v);
            if (it != index.constEnd()) {
                counts[it.value()] += 1;
            }
        }
        const QMap<qint32, QString> names = data->labelNames(field);
        labelStats.reserve(unique.size());
        for (int i = 0; i < unique.size(); ++i) {
            LabelStat stat;
            stat.id = unique.at(i);
            const QString custom = names.value(stat.id);
            stat.name = custom.isEmpty() ? QObject::tr("标签 %1").arg(stat.id) : custom;
            stat.count = counts.at(i);
            labelStats.append(stat);
        }
    }

    void rebuildLabelTree(const pcv::Layer& layer, const QString& field)
    {
        if (!labelTree) {
            return;
        }
        labelTree->clear();
        labelEyeButtons.clear();
        ensureLabelStats(layer.data, field);
        for (int i = 0; i < labelStats.size(); ++i) {
            const LabelStat& stat = labelStats.at(i);
            auto* item = new QTreeWidgetItem(labelTree);
            item->setText(0, stat.name);
            item->setData(0, Qt::UserRole, static_cast<int>(stat.id));
            item->setText(1, formatCount(stat.count));
            item->setTextAlignment(1, Qt::AlignRight | Qt::AlignVCenter);
            item->setIcon(0, colorSwatchIcon(labelPaletteColor(i), 12));
            item->setToolTip(0, QObject::tr("%1（标签值 %2）").arg(stat.name).arg(stat.id));
            auto* eye = new QToolButton(labelTree);
            eye->setObjectName(QStringLiteral("labelEyeButton"));
            eye->setProperty("labelId", static_cast<int>(stat.id));
            eye->setFixedSize(34, 24);
            eye->setIconSize(QSize(16, 16));
            eye->setCursor(Qt::PointingHandCursor);
            connect(eye, &QToolButton::clicked, q, [this, id = stat.id]() { toggleLabelHidden(id); });
            labelTree->setItemWidget(item, 2, eye);
            labelEyeButtons.insert(stat.id, eye);
        }
        labelTreeData = layer.data;
        labelTreeField = field;
        updateLabelTreeStates(layer);
    }

    void updateLabelTreeStates(const pcv::Layer& layer)
    {
        int hiddenCount = 0;
        for (const LabelStat& stat : labelStats) {
            const bool hidden = layer.hiddenLabels.contains(stat.id);
            if (hidden) {
                ++hiddenCount;
            }
            if (QToolButton* eye = labelEyeButtons.value(stat.id, nullptr)) {
                eye->setIcon(hidden ? uiIcon(QStringLiteral("hidden")) : uiIcon(QStringLiteral("visible")));
                eye->setToolTip(hidden ? QObject::tr("显示该实例") : QObject::tr("隐藏该实例"));
            }
        }
        if (labelTotalLabel) {
            if (labelStats.isEmpty()) {
                labelTotalLabel->setText(QObject::tr("共 0 个实例"));
            } else if (hiddenCount > 0) {
                labelTotalLabel->setText(QObject::tr("共 %1 个实例，已隐藏 %2 个")
                                             .arg(formatCount(static_cast<quint64>(labelStats.size())))
                                             .arg(formatCount(static_cast<quint64>(hiddenCount))));
            } else {
                labelTotalLabel->setText(QObject::tr("共 %1 个实例").arg(
                    formatCount(static_cast<quint64>(labelStats.size()))));
            }
        }
    }

    void toggleLabelHidden(qint32 labelId)
    {
        if (updating || !document) {
            return;
        }
        const pcv::LayerId id = document->activeLayerId();
        const pcv::Layer* layer = document->layer(id);
        if (!layer) {
            return;
        }
        QSet<qint32> hidden = layer->hiddenLabels;
        if (hidden.contains(labelId)) {
            hidden.remove(labelId);
        } else {
            hidden.insert(labelId);
        }
        document->setLayerHiddenLabels(id, hidden);
    }

    void selectLabelInstance(const pcv::Layer* layer, qint32 labelId)
    {
        if (!document || !layer || !layer->data) {
            return;
        }
        const QString field = effectiveLabelField(*layer);
        if (field.isEmpty() || !layer->data->hasLabels(field)) {
            return;
        }
        const auto& labels = layer->data->labels(field);
        QList<int> indices;
        for (size_t i = 0; i < labels.size(); ++i) {
            if (labels[i] == labelId) {
                indices.append(static_cast<int>(i));
            }
        }
        document->setSelectionIndices(layer->id, indices);
    }

    void refreshProperties(pcv::LayerChangeFlags flags = pcv::LayerChangeFlags())
    {
        if (!document) {
            showEmptyProperties();
            return;
        }
        const pcv::LayerId activeId = document->activeLayerId();
        const pcv::Layer* layer = document->layer(activeId);
        if (!layer || !layer->data) {
            showEmptyProperties();
            return;
        }
        const bool needsRebuild = !propFormBuilt || activeId != propLayerId || !nameEdit;
        if (needsRebuild) {
            rebuildPropertyForm(activeId);
            layer = document->layer(activeId);
            if (!layer || !layer->data) {
                showEmptyProperties();
                return;
            }
        }
        const bool recomputeStats = needsRebuild || (flags & (pcv::LayerChange::Visibility | pcv::LayerChange::Geometry));
        updatePropertyForm(layer, recomputeStats);
        if (recomputeStats || (flags & pcv::LayerChange::Selection)) {
            if (statsSelectedLabel) {
                statsSelectedLabel->setText(formatCount(static_cast<quint64>(document->selectedCount(activeId))));
            }
        }
    }

    void showEmptyProperties()
    {
        clearLayout(propContentLayout);
        resetPropPointers();
        propFormBuilt = false;
        propLayerId = pcv::kInvalidLayerId;
        statsData.reset();
        labelStatsData.reset();
        scalarCacheData.reset();
        labelTreeData.reset();
        if (propStack) {
            propStack->setCurrentIndex(0);
        }
    }

    void populateColorModeCombo(const pcv::Layer& layer)
    {
        QSignalBlocker blocker(colorModeCombo);
        colorModeCombo->clear();
        const pcv::ColorMode modes[] = {pcv::ColorMode::Single, pcv::ColorMode::Rgb, pcv::ColorMode::Scalar,
                                        pcv::ColorMode::Label};
        for (pcv::ColorMode mode : modes) {
            colorModeCombo->addItem(pcv::colorModeDisplayName(mode), static_cast<int>(mode));
        }
        const bool hasLabels = layer.data && !layer.data->labelFields().isEmpty();
        if (!hasLabels) {
            const int labelIndex = colorModeCombo->findData(static_cast<int>(pcv::ColorMode::Label));
            disableComboItem(colorModeCombo, labelIndex);
        }
    }

    void populateStaticCombos()
    {
        if (colormapCombo) {
            QSignalBlocker blocker(colormapCombo);
            colormapCombo->clear();
            const pcv::Colormap cmaps[] = {pcv::Colormap::Viridis, pcv::Colormap::Turbo, pcv::Colormap::Plasma,
                                           pcv::Colormap::Thermal, pcv::Colormap::Grayscale};
            for (pcv::Colormap cmap : cmaps) {
                colormapCombo->addItem(pcv::colormapDisplayName(cmap), static_cast<int>(cmap));
            }
        }
    }

    void rebuildPropertyForm(pcv::LayerId id)
    {
        propFormBuilt = false;
        propLayerId = id;
        clearLayout(propContentLayout);
        resetPropPointers();
        statsData.reset();
        cachedBoundsValid = false;
        scalarCacheData.reset();
        scalarCacheField.clear();
        scalarCacheValid = false;
        labelStatsData.reset();
        labelStatsField.clear();
        labelStats.clear();
        labelTreeData.reset();
        labelTreeField.clear();
        labelEyeButtons.clear();

        const pcv::Layer* layer = document ? document->layer(id) : nullptr;
        if (!layer || !layer->data) {
            return;
        }

        // Name row.
        auto* nameForm = new QFormLayout();
        nameForm->setContentsMargins(0, 0, 0, 0);
        nameForm->setHorizontalSpacing(10);
        nameForm->setVerticalSpacing(8);
        nameEdit = new QLineEdit(propContent);
        nameEdit->setObjectName(QStringLiteral("nameEdit"));
        nameEdit->setPlaceholderText(tr("图层名称"));
        nameForm->addRow(tr("名称"), nameEdit);
        propContentLayout->addLayout(nameForm);

        // Statistics card.
        auto* statsGroup = new QGroupBox(tr("统计信息"), propContent);
        statsGroup->setObjectName(QStringLiteral("statsGroup"));
        auto* statsForm = new QFormLayout(statsGroup);
        statsForm->setContentsMargins(12, 14, 12, 12);
        statsForm->setHorizontalSpacing(10);
        statsForm->setVerticalSpacing(6);
        statsTypeLabel = new QLabel(statsGroup);
        statsTypeLabel->setObjectName(QStringLiteral("statsTypeLabel"));
        statsCountLabel = new QLabel(statsGroup);
        statsCountLabel->setObjectName(QStringLiteral("statsCountLabel"));
        statsVisibleLabel = new QLabel(statsGroup);
        statsVisibleLabel->setObjectName(QStringLiteral("statsVisibleLabel"));
        statsSelectedLabel = new QLabel(statsGroup);
        statsSelectedLabel->setObjectName(QStringLiteral("statsSelectedLabel"));
        statsMinLabel = new QLabel(statsGroup);
        statsMinLabel->setObjectName(QStringLiteral("statsMinLabel"));
        statsMinLabel->setTextInteractionFlags(Qt::TextSelectableByMouse);
        statsMaxLabel = new QLabel(statsGroup);
        statsMaxLabel->setObjectName(QStringLiteral("statsMaxLabel"));
        statsMaxLabel->setTextInteractionFlags(Qt::TextSelectableByMouse);
        statsForm->addRow(tr("类型"), statsTypeLabel);
        statsForm->addRow(tr("点数"), statsCountLabel);
        statsForm->addRow(tr("可见点数"), statsVisibleLabel);
        statsForm->addRow(tr("选中点数"), statsSelectedLabel);
        statsForm->addRow(tr("包围盒最小"), statsMinLabel);
        statsForm->addRow(tr("包围盒最大"), statsMaxLabel);
        propContentLayout->addWidget(statsGroup);

        // Display options.
        auto* displayGroup = new QGroupBox(tr("显示"), propContent);
        displayGroup->setObjectName(QStringLiteral("displayGroup"));
        auto* displayForm = new QFormLayout(displayGroup);
        displayForm->setContentsMargins(12, 14, 12, 12);
        displayForm->setHorizontalSpacing(10);
        displayForm->setVerticalSpacing(8);
        visibleCheck = new QCheckBox(tr("显示该图层"), displayGroup);
        visibleCheck->setObjectName(QStringLiteral("visibleCheck"));
        displayForm->addRow(visibleCheck);

        auto* sizeRow = new QWidget(displayGroup);
        auto* sizeLayout = new QHBoxLayout(sizeRow);
        sizeLayout->setContentsMargins(0, 0, 0, 0);
        sizeLayout->setSpacing(8);
        pointSizeSlider = new QSlider(Qt::Horizontal, sizeRow);
        pointSizeSlider->setObjectName(QStringLiteral("pointSizeSlider"));
        pointSizeSlider->setRange(1, 20);
        pointSizeSlider->setTracking(false);
        pointSizeSpin = new QDoubleSpinBox(sizeRow);
        pointSizeSpin->setObjectName(QStringLiteral("pointSizeSpin"));
        pointSizeSpin->setRange(1.0, 20.0);
        pointSizeSpin->setDecimals(1);
        pointSizeSpin->setSingleStep(0.5);
        pointSizeSpin->setFixedWidth(78);
        sizeLayout->addWidget(pointSizeSlider, 1);
        sizeLayout->addWidget(pointSizeSpin);
        displayForm->addRow(tr("点大小"), sizeRow);

        auto* opacityRow = new QWidget(displayGroup);
        auto* opacityLayout = new QHBoxLayout(opacityRow);
        opacityLayout->setContentsMargins(0, 0, 0, 0);
        opacityLayout->setSpacing(8);
        opacitySlider = new QSlider(Qt::Horizontal, opacityRow);
        opacitySlider->setObjectName(QStringLiteral("opacitySlider"));
        opacitySlider->setRange(0, 100);
        opacitySlider->setTracking(false);
        opacityValueLabel = new QLabel(QStringLiteral("100%"), opacityRow);
        opacityValueLabel->setObjectName(QStringLiteral("opacityValueLabel"));
        opacityValueLabel->setMinimumWidth(42);
        opacityValueLabel->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
        opacityLayout->addWidget(opacitySlider, 1);
        opacityLayout->addWidget(opacityValueLabel);
        displayForm->addRow(tr("不透明度"), opacityRow);
        propContentLayout->addWidget(displayGroup);

        // Colour configuration.
        auto* colorGroup = new QGroupBox(tr("颜色"), propContent);
        colorGroup->setObjectName(QStringLiteral("colorGroup"));
        auto* colorLayout = new QVBoxLayout(colorGroup);
        colorLayout->setContentsMargins(12, 14, 12, 12);
        colorLayout->setSpacing(10);

        auto* modeForm = new QFormLayout();
        modeForm->setContentsMargins(0, 0, 0, 0);
        modeForm->setHorizontalSpacing(10);
        colorModeCombo = new QComboBox(colorGroup);
        colorModeCombo->setObjectName(QStringLiteral("colorModeCombo"));
        populateColorModeCombo(*layer);
        modeForm->addRow(tr("颜色模式"), colorModeCombo);
        colorLayout->addLayout(modeForm);

        // Single colour controls.
        singleWidget = new QWidget(colorGroup);
        singleWidget->setObjectName(QStringLiteral("singleColorWidget"));
        auto* singleForm = new QFormLayout(singleWidget);
        singleForm->setContentsMargins(0, 0, 0, 0);
        singleForm->setHorizontalSpacing(10);
        singleColorButton = new QPushButton(singleWidget);
        singleColorButton->setObjectName(QStringLiteral("singleColorButton"));
        singleColorButton->setIconSize(QSize(16, 16));
        singleColorButton->setCursor(Qt::PointingHandCursor);
        singleColorButton->setToolTip(tr("点击选择单色颜色"));
        singleForm->addRow(tr("颜色"), singleColorButton);
        colorLayout->addWidget(singleWidget);

        // RGB info/warning.
        rgbWidget = new QWidget(colorGroup);
        rgbWidget->setObjectName(QStringLiteral("rgbWidget"));
        auto* rgbLayout = new QVBoxLayout(rgbWidget);
        rgbLayout->setContentsMargins(0, 0, 0, 0);
        rgbWarningLabel = new QLabel(rgbWidget);
        rgbWarningLabel->setObjectName(QStringLiteral("rgbWarningLabel"));
        rgbWarningLabel->setWordWrap(true);
        rgbLayout->addWidget(rgbWarningLabel);
        colorLayout->addWidget(rgbWidget);

        // Scalar controls.
        scalarWidget = new QWidget(colorGroup);
        scalarWidget->setObjectName(QStringLiteral("scalarWidget"));
        auto* scalarLayout = new QVBoxLayout(scalarWidget);
        scalarLayout->setContentsMargins(0, 0, 0, 0);
        scalarLayout->setSpacing(8);
        auto* scalarForm = new QFormLayout();
        scalarForm->setContentsMargins(0, 0, 0, 0);
        scalarForm->setHorizontalSpacing(10);
        scalarForm->setVerticalSpacing(8);
        scalarFieldCombo = new QComboBox(scalarWidget);
        scalarFieldCombo->setObjectName(QStringLiteral("scalarFieldCombo"));
        colormapCombo = new QComboBox(scalarWidget);
        colormapCombo->setObjectName(QStringLiteral("colormapCombo"));
        populateStaticCombos();
        autoRangeCheck = new QCheckBox(tr("自动范围"), scalarWidget);
        autoRangeCheck->setObjectName(QStringLiteral("autoRangeCheck"));
        rangeMinSpin = new QDoubleSpinBox(scalarWidget);
        rangeMinSpin->setObjectName(QStringLiteral("rangeMinSpin"));
        rangeMinSpin->setRange(-1.0e12, 1.0e12);
        rangeMinSpin->setDecimals(4);
        rangeMinSpin->setSingleStep(0.1);
        rangeMinSpin->setKeyboardTracking(false);
        rangeMaxSpin = new QDoubleSpinBox(scalarWidget);
        rangeMaxSpin->setObjectName(QStringLiteral("rangeMaxSpin"));
        rangeMaxSpin->setRange(-1.0e12, 1.0e12);
        rangeMaxSpin->setDecimals(4);
        rangeMaxSpin->setSingleStep(0.1);
        rangeMaxSpin->setKeyboardTracking(false);
        rangeHintLabel = new QLabel(scalarWidget);
        rangeHintLabel->setObjectName(QStringLiteral("scalarRangeLabel"));
        rangeHintLabel->setProperty("role", QStringLiteral("subtitle"));
        rangeHintLabel->setWordWrap(true);
        scalarForm->addRow(tr("标量字段"), scalarFieldCombo);
        scalarForm->addRow(tr("色带"), colormapCombo);
        scalarForm->addRow(autoRangeCheck);
        scalarForm->addRow(tr("最小值"), rangeMinSpin);
        scalarForm->addRow(tr("最大值"), rangeMaxSpin);
        scalarLayout->addLayout(scalarForm);
        scalarLayout->addWidget(rangeHintLabel);
        colorLayout->addWidget(scalarWidget);

        // Label / instance controls.
        labelWidget = new QWidget(colorGroup);
        labelWidget->setObjectName(QStringLiteral("labelWidget"));
        auto* labelLayout = new QVBoxLayout(labelWidget);
        labelLayout->setContentsMargins(0, 0, 0, 0);
        labelLayout->setSpacing(8);
        auto* labelForm = new QFormLayout();
        labelForm->setContentsMargins(0, 0, 0, 0);
        labelForm->setHorizontalSpacing(10);
        labelFieldCombo = new QComboBox(labelWidget);
        labelFieldCombo->setObjectName(QStringLiteral("labelFieldCombo"));
        labelForm->addRow(tr("标签字段"), labelFieldCombo);
        labelLayout->addLayout(labelForm);
        labelWarningLabel = new QLabel(labelWidget);
        labelWarningLabel->setObjectName(QStringLiteral("labelWarningLabel"));
        labelWarningLabel->setProperty("role", QStringLiteral("warning"));
        labelWarningLabel->setWordWrap(true);
        labelWarningLabel->setText(tr("当前点云没有标签字段，无法按实例着色。"));
        labelWarningLabel->setVisible(false);
        labelLayout->addWidget(labelWarningLabel);
        labelTree = new QTreeWidget(labelWidget);
        labelTree->setObjectName(QStringLiteral("labelTree"));
        labelTree->setColumnCount(3);
        labelTree->setHeaderLabels({tr("实例"), tr("点数"), tr("显隐")});
        labelTree->setRootIsDecorated(false);
        labelTree->setUniformRowHeights(true);
        labelTree->setAlternatingRowColors(false);
        labelTree->setSelectionMode(QAbstractItemView::SingleSelection);
        labelTree->setMinimumHeight(150);
        labelTree->setMaximumHeight(260);
        labelTree->header()->setStretchLastSection(false);
        labelTree->header()->setSectionResizeMode(0, QHeaderView::Stretch);
        labelTree->header()->setSectionResizeMode(1, QHeaderView::ResizeToContents);
        labelTree->header()->setSectionResizeMode(2, QHeaderView::Fixed);
        labelTree->setColumnWidth(2, 46);
        labelLayout->addWidget(labelTree);
        labelTotalLabel = new QLabel(tr("共 0 个实例"), labelWidget);
        labelTotalLabel->setObjectName(QStringLiteral("labelTotalLabel"));
        labelTotalLabel->setProperty("role", QStringLiteral("subtitle"));
        labelLayout->addWidget(labelTotalLabel);
        colorLayout->addWidget(labelWidget);
        propContentLayout->addWidget(colorGroup);
        propContentLayout->addStretch(1);

        // Connections.
        connect(nameEdit, &QLineEdit::editingFinished, q, [this]() { onNameEditingFinished(); });
        connect(visibleCheck, &QCheckBox::toggled, q, [this](bool checked) { onVisibleToggled(checked); });
        connect(pointSizeSlider, &QSlider::valueChanged, q, [this](int v) { onPointSizeSliderChanged(v); });
        connect(pointSizeSpin, QOverload<double>::of(&QDoubleSpinBox::valueChanged), q,
                [this](double v) { onPointSizeSpinChanged(v); });
        connect(opacitySlider, &QSlider::valueChanged, q, [this](int v) { onOpacitySliderChanged(v); });
        connect(colorModeCombo, QOverload<int>::of(&QComboBox::currentIndexChanged), q,
                [this](int) { onColorModeChanged(); });
        connect(singleColorButton, &QPushButton::clicked, q, [this]() { onChooseSingleColor(); });
        connect(scalarFieldCombo, QOverload<int>::of(&QComboBox::currentIndexChanged), q,
                [this](int) { onScalarFieldChanged(); });
        connect(colormapCombo, QOverload<int>::of(&QComboBox::currentIndexChanged), q,
                [this](int) { onColormapChanged(); });
        connect(autoRangeCheck, &QCheckBox::toggled, q, [this](bool) { onAutoRangeToggled(); });
        connect(rangeMinSpin, QOverload<double>::of(&QDoubleSpinBox::valueChanged), q,
                [this](double v) { onRangeMinChanged(v); });
        connect(rangeMaxSpin, QOverload<double>::of(&QDoubleSpinBox::valueChanged), q,
                [this](double v) { onRangeMaxChanged(v); });
        connect(labelFieldCombo, QOverload<int>::of(&QComboBox::currentIndexChanged), q,
                [this](int) { onLabelFieldChanged(); });
        connect(labelTree, &QTreeWidget::itemClicked, q,
                [this](QTreeWidgetItem* item, int column) { onLabelItemClicked(item, column); });

        propFormBuilt = true;
        propStack->setCurrentIndex(1);
    }

    void syncComboItems(QComboBox* combo, const QStringList& fields, bool scalarDisplay)
    {
        if (!combo) {
            return;
        }
        bool same = combo->count() == fields.size();
        if (same) {
            for (int i = 0; i < fields.size(); ++i) {
                if (combo->itemData(i).toString() != fields.at(i)) {
                    same = false;
                    break;
                }
            }
        }
        if (!same) {
            QSignalBlocker blocker(combo);
            combo->clear();
            for (const QString& field : fields) {
                QString display = field;
                if (scalarDisplay && field == QLatin1String(pcv::kElevationField)) {
                    display = tr("高程 (Z)");
                }
                combo->addItem(display, field);
            }
        }
    }

    void updatePropertyForm(const pcv::Layer* layer, bool recomputeStats)
    {
        if (!layer || !layer->data || !propFormBuilt) {
            return;
        }
        const bool previousUpdating = updating;
        updating = true;
        const pcv::PointCloudData::Ptr data = layer->data;

        if (nameEdit) {
            if (!nameEdit->hasFocus() || nameEdit->text() == layer->name) {
                QSignalBlocker blocker(nameEdit);
                nameEdit->setText(layer->name);
            }
            nameEdit->setToolTip(layer->name);
        }

        if (statsTypeLabel) {
            statsTypeLabel->setText(pcv::layerKindDisplayName(layer->kind));
            statsCountLabel->setText(formatCount(static_cast<quint64>(layer->pointCount())));
        }
        if (recomputeStats || statsData != data) {
            statsData = data;
            cachedVisibleCount = countVisiblePoints(*layer);
            cachedBounds = data ? data->bounds() : pcv::Bounds();
            cachedBoundsValid = cachedBounds.isValid();
            if (statsVisibleLabel) {
                statsVisibleLabel->setText(formatCount(cachedVisibleCount));
            }
            if (statsMinLabel && statsMaxLabel) {
                if (cachedBoundsValid) {
                    statsMinLabel->setText(tr("(%1, %2, %3)")
                                               .arg(formatCoord(cachedBounds.min.x),
                                                    formatCoord(cachedBounds.min.y),
                                                    formatCoord(cachedBounds.min.z)));
                    statsMaxLabel->setText(tr("(%1, %2, %3)")
                                               .arg(formatCoord(cachedBounds.max.x),
                                                    formatCoord(cachedBounds.max.y),
                                                    formatCoord(cachedBounds.max.z)));
                } else {
                    statsMinLabel->setText(QStringLiteral("—"));
                    statsMaxLabel->setText(QStringLiteral("—"));
                }
            }
        }
        if (visibleCheck) {
            QSignalBlocker blocker(visibleCheck);
            visibleCheck->setChecked(layer->visible);
        }
        if (pointSizeSlider && pointSizeSpin) {
            QSignalBlocker b1(pointSizeSlider);
            QSignalBlocker b2(pointSizeSpin);
            pointSizeSlider->setValue(qBound(1, static_cast<int>(std::lround(layer->pointSize)), 20));
            pointSizeSpin->setValue(qBound(1.0, static_cast<double>(layer->pointSize), 20.0));
        }
        if (opacitySlider) {
            QSignalBlocker blocker(opacitySlider);
            const int percent = qBound(0, static_cast<int>(std::lround(layer->opacity * 100.0f)), 100);
            opacitySlider->setValue(percent);
            if (opacityValueLabel) {
                opacityValueLabel->setText(QStringLiteral("%1%").arg(percent));
            }
        }

        const pcv::ColorConfig& cfg = layer->color;
        if (colorModeCombo) {
            const int idx = colorModeCombo->findData(static_cast<int>(cfg.mode));
            if (idx >= 0) {
                QSignalBlocker blocker(colorModeCombo);
                colorModeCombo->setCurrentIndex(idx);
            }
        }

        if (singleWidget) {
            singleWidget->setVisible(cfg.mode == pcv::ColorMode::Single);
        }
        if (singleColorButton) {
            const QColor col = toQColor(cfg.singleColor);
            singleColorButton->setIcon(colorSwatchIcon(col, 16));
            singleColorButton->setIconSize(QSize(16, 16));
            singleColorButton->setText(col.name().toUpper());
        }

        if (rgbWidget) {
            rgbWidget->setVisible(cfg.mode == pcv::ColorMode::Rgb);
        }
        if (rgbWarningLabel) {
            const bool hasColors = data && data->hasColors();
            rgbWarningLabel->setText(hasColors ? tr("使用点云原始 RGB 颜色。")
                                               : tr("当前点云没有原始 RGB 颜色，视口将回退为单色显示。"));
            const char* role = hasColors ? "subtitle" : "warning";
            if (rgbWarningLabel->property("role").toString() != QLatin1String(role)) {
                rgbWarningLabel->setProperty("role", QString::fromLatin1(role));
                repolish(rgbWarningLabel);
            }
        }

        if (scalarWidget) {
            scalarWidget->setVisible(cfg.mode == pcv::ColorMode::Scalar);
        }
        if (scalarFieldCombo && colormapCombo && autoRangeCheck && rangeMinSpin && rangeMaxSpin) {
            const QStringList fields = data ? data->colorScalarFields() : QStringList{};
            syncComboItems(scalarFieldCombo, fields, true);
            QString desiredField = cfg.scalarField;
            if (desiredField.isEmpty() || !fields.contains(desiredField)) {
                desiredField = fields.isEmpty() ? QString::fromLatin1(pcv::kElevationField) : fields.first();
            }
            {
                QSignalBlocker blocker(scalarFieldCombo);
                int idx = scalarFieldCombo->findData(desiredField);
                if (idx < 0 && scalarFieldCombo->count() > 0) {
                    idx = 0;
                }
                if (idx >= 0) {
                    scalarFieldCombo->setCurrentIndex(idx);
                }
            }
            {
                QSignalBlocker blocker(colormapCombo);
                int idx = colormapCombo->findData(static_cast<int>(cfg.colormap));
                if (idx >= 0) {
                    colormapCombo->setCurrentIndex(idx);
                }
            }
            {
                QSignalBlocker blocker(autoRangeCheck);
                autoRangeCheck->setChecked(cfg.autoRange);
            }

            ensureScalarRange(data, desiredField);
            if (cfg.autoRange) {
                QSignalBlocker b1(rangeMinSpin);
                QSignalBlocker b2(rangeMaxSpin);
                if (scalarCacheValid) {
                    rangeMinSpin->setValue(scalarCacheMin);
                    rangeMaxSpin->setValue(scalarCacheMax);
                } else {
                    rangeMinSpin->setValue(0.0);
                    rangeMaxSpin->setValue(1.0);
                }
                rangeMinSpin->setEnabled(false);
                rangeMaxSpin->setEnabled(false);
                if (rangeHintLabel) {
                    rangeHintLabel->setText(scalarCacheValid
                                                ? tr("数据范围：%1 ~ %2（自动）")
                                                      .arg(formatCoord(scalarCacheMin, 4),
                                                           formatCoord(scalarCacheMax, 4))
                                                : tr("当前字段没有可用的标量值，自动范围将使用 0 ~ 1。"));
                }
            } else {
                QSignalBlocker b1(rangeMinSpin);
                QSignalBlocker b2(rangeMaxSpin);
                rangeMinSpin->setValue(static_cast<double>(cfg.rangeMin));
                rangeMaxSpin->setValue(static_cast<double>(cfg.rangeMax));
                rangeMinSpin->setEnabled(true);
                rangeMaxSpin->setEnabled(true);
                if (rangeHintLabel) {
                    rangeHintLabel->setText(scalarCacheValid
                                                ? tr("数据范围：%1 ~ %2（手动范围生效中）")
                                                      .arg(formatCoord(scalarCacheMin, 4),
                                                           formatCoord(scalarCacheMax, 4))
                                                : tr("手动范围生效中。"));
                }
            }
        }

        if (labelWidget) {
            labelWidget->setVisible(cfg.mode == pcv::ColorMode::Label);
        }
        if (labelFieldCombo && labelTree && labelWarningLabel && labelTotalLabel) {
            const QStringList fields = data ? data->labelFields() : QStringList{};
            const bool hasLabels = !fields.isEmpty();
            syncComboItems(labelFieldCombo, fields, false);
            const bool previousUpdatingLabel = updating;
            updating = true;
            {
                QSignalBlocker blocker(labelFieldCombo);
                labelFieldCombo->setEnabled(hasLabels);
                if (hasLabels) {
                    const QString desired = effectiveLabelField(*layer);
                    int idx = labelFieldCombo->findData(desired);
                    if (idx < 0) {
                        idx = 0;
                    }
                    if (idx >= 0) {
                        labelFieldCombo->setCurrentIndex(idx);
                    }
                }
            }
            labelWarningLabel->setVisible(!hasLabels);
            labelTree->setVisible(hasLabels);
            labelTotalLabel->setVisible(hasLabels);
            if (!hasLabels) {
                labelTree->clear();
                labelEyeButtons.clear();
                labelTreeData.reset();
                labelTreeField.clear();
                labelStatsData.reset();
                labelStatsField.clear();
                labelStats.clear();
                labelTotalLabel->setText(tr("共 0 个实例"));
            } else {
                const QString field = effectiveLabelField(*layer);
                if (labelTreeData != data || labelTreeField != field) {
                    rebuildLabelTree(*layer, field);
                } else {
                    updateLabelTreeStates(*layer);
                }
            }
            updating = previousUpdatingLabel;
        }

        updating = previousUpdating;
    }

    pcv::Layer* mutableActiveLayer()
    {
        if (!document) {
            return nullptr;
        }
        const pcv::LayerId id = document->activeLayerId();
        return const_cast<pcv::Layer*>(document->layer(id));
    }

    void commitColor(const std::function<void(pcv::ColorConfig&)>& mutator)
    {
        if (updating || !document) {
            return;
        }
        const pcv::LayerId id = document->activeLayerId();
        const pcv::Layer* layer = document->layer(id);
        if (!layer) {
            return;
        }
        pcv::ColorConfig cfg = layer->color;
        mutator(cfg);
        if (cfg.mode == pcv::ColorMode::Scalar) {
            const QStringList fields = layer->data ? layer->data->colorScalarFields() : QStringList{};
            if (cfg.scalarField.isEmpty() || (!fields.isEmpty() && !fields.contains(cfg.scalarField))) {
                cfg.scalarField = fields.isEmpty() ? QString::fromLatin1(pcv::kElevationField) : fields.first();
            }
        }
        document->setLayerColorConfig(id, cfg);
    }

    void onNameEditingFinished()
    {
        if (updating || !document || !nameEdit) {
            return;
        }
        const pcv::LayerId id = document->activeLayerId();
        const pcv::Layer* layer = document->layer(id);
        if (!layer) {
            return;
        }
        const QString text = nameEdit->text().trimmed();
        if (text.isEmpty()) {
            QSignalBlocker blocker(nameEdit);
            nameEdit->setText(layer->name);
            return;
        }
        if (text != layer->name) {
            document->renameLayer(id, text);
        } else {
            QSignalBlocker blocker(nameEdit);
            nameEdit->setText(layer->name);
        }
    }

    void onVisibleToggled(bool checked)
    {
        if (updating || !document) {
            return;
        }
        const pcv::LayerId id = document->activeLayerId();
        if (document->layer(id)) {
            document->setLayerVisible(id, checked);
        }
    }

    void onPointSizeSliderChanged(int value)
    {
        if (updating || !document) {
            return;
        }
        const pcv::LayerId id = document->activeLayerId();
        if (!document->layer(id)) {
            return;
        }
        if (pointSizeSpin) {
            QSignalBlocker blocker(pointSizeSpin);
            pointSizeSpin->setValue(static_cast<double>(value));
        }
        document->setLayerPointSize(id, static_cast<float>(value));
    }

    void onPointSizeSpinChanged(double value)
    {
        if (updating || !document) {
            return;
        }
        const pcv::LayerId id = document->activeLayerId();
        if (!document->layer(id)) {
            return;
        }
        if (pointSizeSlider) {
            QSignalBlocker blocker(pointSizeSlider);
            pointSizeSlider->setValue(qBound(1, static_cast<int>(std::lround(value)), 20));
        }
        document->setLayerPointSize(id, static_cast<float>(value));
    }

    void onOpacitySliderChanged(int value)
    {
        if (updating || !document) {
            return;
        }
        const pcv::LayerId id = document->activeLayerId();
        if (!document->layer(id)) {
            return;
        }
        if (opacityValueLabel) {
            opacityValueLabel->setText(QStringLiteral("%1%").arg(value));
        }
        document->setLayerOpacity(id, static_cast<float>(value) / 100.0f);
    }

    void onColorModeChanged()
    {
        if (updating || !document || !colorModeCombo) {
            return;
        }
        const pcv::LayerId id = document->activeLayerId();
        const pcv::Layer* layer = document->layer(id);
        if (!layer || !layer->data) {
            return;
        }
        const auto newMode = static_cast<pcv::ColorMode>(colorModeCombo->currentData().toInt());
        const auto oldMode = layer->color.mode;
        if (newMode == oldMode) {
            return;
        }
        if (newMode == pcv::ColorMode::Label && layer->data->labelFields().isEmpty()) {
            return;
        }
        const bool hadHidden = !layer->hiddenLabels.isEmpty();
        pcv::ColorConfig cfg = layer->color;
        cfg.mode = newMode;
        if (newMode == pcv::ColorMode::Scalar) {
            const QStringList fields = layer->data->colorScalarFields();
            if (cfg.scalarField.isEmpty() || (!fields.isEmpty() && !fields.contains(cfg.scalarField))) {
                cfg.scalarField = fields.isEmpty() ? QString::fromLatin1(pcv::kElevationField) : fields.first();
            }
        } else if (newMode == pcv::ColorMode::Label) {
            const QStringList fields = layer->data->labelFields();
            if (cfg.labelField.isEmpty() || !fields.contains(cfg.labelField)) {
                cfg.labelField = fields.first();
            }
        }
        document->setLayerColorConfig(id, cfg);
        if (hadHidden && oldMode == pcv::ColorMode::Label && newMode != pcv::ColorMode::Label) {
            document->setLayerHiddenLabels(id, QSet<qint32>());
        }
    }

    void onChooseSingleColor()
    {
        if (updating || !document) {
            return;
        }
        const pcv::Layer* layer = activeLayer();
        if (!layer) {
            return;
        }
        const QColor chosen = QColorDialog::getColor(toQColor(layer->color.singleColor), q, tr("选择单色"));
        if (!chosen.isValid()) {
            return;
        }
        commitColor([&chosen](pcv::ColorConfig& cfg) { cfg.singleColor = toColor3u8(chosen); });
    }

    void onScalarFieldChanged()
    {
        if (updating || !document || !scalarFieldCombo) {
            return;
        }
        const QString field = scalarFieldCombo->currentData().toString();
        const pcv::Layer* layer = activeLayer();
        if (!layer || field.isEmpty() || field == layer->color.scalarField) {
            return;
        }
        commitColor([&field](pcv::ColorConfig& cfg) { cfg.scalarField = field; });
    }

    void onColormapChanged()
    {
        if (updating || !document || !colormapCombo) {
            return;
        }
        const auto cmap = static_cast<pcv::Colormap>(colormapCombo->currentData().toInt());
        const pcv::Layer* layer = activeLayer();
        if (!layer || cmap == layer->color.colormap) {
            return;
        }
        commitColor([cmap](pcv::ColorConfig& cfg) { cfg.colormap = cmap; });
    }

    void onAutoRangeToggled()
    {
        if (updating || !document || !autoRangeCheck) {
            return;
        }
        const pcv::Layer* layer = activeLayer();
        if (!layer || !layer->data) {
            return;
        }
        const bool checked = autoRangeCheck->isChecked();
        if (checked == layer->color.autoRange) {
            return;
        }
        pcv::ColorConfig cfg = layer->color;
        cfg.autoRange = checked;
        if (!checked) {
            // Manual mode starts from the currently displayed automatic range.
            const QString field = cfg.scalarField.isEmpty() ? QString::fromLatin1(pcv::kElevationField)
                                                            : cfg.scalarField;
            ensureScalarRange(layer->data, field);
            if (scalarCacheValid) {
                cfg.rangeMin = static_cast<float>(scalarCacheMin);
                cfg.rangeMax = static_cast<float>(scalarCacheMax);
                if (cfg.rangeMax <= cfg.rangeMin) {
                    cfg.rangeMax = cfg.rangeMin + 1.0f;
                }
            }
        }
        document->setLayerColorConfig(layer->id, cfg);
    }

    void onRangeMinChanged(double value)
    {
        if (updating || !document) {
            return;
        }
        const pcv::Layer* layer = activeLayer();
        if (!layer || layer->color.autoRange) {
            return;
        }
        double lo = value;
        double hi = rangeMaxSpin ? rangeMaxSpin->value() : static_cast<double>(layer->color.rangeMax);
        if (lo > hi) {
            hi = lo;
            if (rangeMaxSpin) {
                QSignalBlocker blocker(rangeMaxSpin);
                rangeMaxSpin->setValue(hi);
            }
        }
        pcv::ColorConfig cfg = layer->color;
        cfg.rangeMin = static_cast<float>(lo);
        cfg.rangeMax = static_cast<float>(hi);
        document->setLayerColorConfig(layer->id, cfg);
    }

    void onRangeMaxChanged(double value)
    {
        if (updating || !document) {
            return;
        }
        const pcv::Layer* layer = activeLayer();
        if (!layer || layer->color.autoRange) {
            return;
        }
        double hi = value;
        double lo = rangeMinSpin ? rangeMinSpin->value() : static_cast<double>(layer->color.rangeMin);
        if (hi < lo) {
            lo = hi;
            if (rangeMinSpin) {
                QSignalBlocker blocker(rangeMinSpin);
                rangeMinSpin->setValue(lo);
            }
        }
        pcv::ColorConfig cfg = layer->color;
        cfg.rangeMin = static_cast<float>(lo);
        cfg.rangeMax = static_cast<float>(hi);
        document->setLayerColorConfig(layer->id, cfg);
    }

    void onLabelFieldChanged()
    {
        if (updating || !document || !labelFieldCombo) {
            return;
        }
        const pcv::Layer* layer = activeLayer();
        if (!layer || !layer->data) {
            return;
        }
        const QString field = labelFieldCombo->currentData().toString();
        const QString oldField = effectiveLabelField(*layer);
        if (field.isEmpty() || field == oldField) {
            return;
        }
        const bool hadHidden = !layer->hiddenLabels.isEmpty();
        const pcv::LayerId id = layer->id;
        pcv::ColorConfig cfg = layer->color;
        cfg.labelField = field;
        document->setLayerColorConfig(id, cfg);
        if (hadHidden) {
            document->setLayerHiddenLabels(id, QSet<qint32>());
        }
    }

    void onLabelItemClicked(QTreeWidgetItem* item, int column)
    {
        if (updating || !item || column == 2) {
            return;
        }
        const pcv::Layer* layer = activeLayer();
        if (!layer) {
            return;
        }
        const qint32 labelId = static_cast<qint32>(item->data(0, Qt::UserRole).toInt());
        selectLabelInstance(layer, labelId);
    }

    // ------------------------------------------------------------ process page
    QString buildAlgoSignature(const QList<pcv::algo::AlgorithmSpec>& specs) const
    {
        QStringList parts;
        parts.reserve(specs.size());
        for (const auto& spec : specs) {
            QStringList paramParts;
            for (const auto& p : spec.params) {
                paramParts << p.id + QLatin1Char(':') + QString::number(static_cast<int>(p.type));
            }
            parts << QStringLiteral("%1|%2|%3|%4|%5|%6")
                         .arg(spec.id, spec.name, spec.category,
                              spec.requiresTargetLayer ? QStringLiteral("1") : QStringLiteral("0"),
                              spec.supportsPreviewTransform ? QStringLiteral("1") : QStringLiteral("0"),
                              paramParts.join(QLatin1Char(',')));
        }
        return parts.join(QLatin1Char(';'));
    }

    void updateAlgoButtonStyles()
    {
        for (auto it = algoButtons.begin(); it != algoButtons.end(); ++it) {
            const bool selected = (it.key() == selectedAlgoId);
            if (it.value()->property("accent").toBool() != selected) {
                it.value()->setProperty("accent", selected);
                repolish(it.value());
            }
        }
    }

    void rebuildAlgorithmList(const QList<pcv::algo::AlgorithmSpec>& specs)
    {
        clearLayout(algoListLayout);
        algoButtons.clear();
        if (specs.isEmpty()) {
            auto* empty = new QLabel(tr("尚无已注册的算法。"), q);
            empty->setProperty("role", QStringLiteral("subtitle"));
            algoListLayout->addWidget(empty);
            return;
        }
        QMap<QString, QList<pcv::algo::AlgorithmSpec>> grouped;
        QStringList categoryOrder;
        for (const QString& known : {QStringLiteral("normals"), QStringLiteral("filter"),
                                     QStringLiteral("segmentation"), QStringLiteral("registration")}) {
            categoryOrder << known;
        }
        for (const auto& spec : specs) {
            const QString cat = spec.category.isEmpty() ? QStringLiteral("other") : spec.category;
            if (!categoryOrder.contains(cat)) {
                categoryOrder << cat;
            }
            grouped[cat].append(spec);
        }
        for (const QString& cat : categoryOrder) {
            if (!grouped.contains(cat)) {
                continue;
            }
            auto* group = new QGroupBox(categoryDisplayName(cat), q);
            group->setObjectName(QStringLiteral("algoGroup"));
            auto* groupLayout = new QVBoxLayout(group);
            groupLayout->setContentsMargins(10, 14, 10, 10);
            groupLayout->setSpacing(6);
            for (const auto& spec : grouped.value(cat)) {
                auto* button = new QPushButton(spec.name, group);
                button->setObjectName(QStringLiteral("algoButton"));
                button->setProperty("algoId", spec.id);
                button->setProperty("accent", false);
                button->setToolTip(spec.description);
                button->setCursor(Qt::PointingHandCursor);
                button->setMinimumHeight(30);
                connect(button, &QPushButton::clicked, q, [this, id = spec.id]() { q->selectAlgorithm(id); });
                groupLayout->addWidget(button);
                algoButtons.insert(spec.id, button);
            }
            algoListLayout->addWidget(group);
        }
        updateAlgoButtonStyles();
    }

    void syncAlgorithms(bool force)
    {
        const QList<pcv::algo::AlgorithmSpec> specs = pcv::algo::AlgorithmRegistry::instance().specifications();
        const QString signature = buildAlgoSignature(specs);
        if (!force && signature == algoSignature) {
            return;
        }
        algoSignature = signature;
        rebuildAlgorithmList(specs);
        if (!selectedAlgoId.isEmpty()) {
            const pcv::algo::AlgorithmSpec* sp =
                pcv::algo::AlgorithmRegistry::instance().specification(selectedAlgoId);
            if (sp) {
                selectedSpec = *sp;
                hasSelectedSpec = true;
                rebuildParamForm();
            } else {
                selectedAlgoId.clear();
                hasSelectedSpec = false;
                paramFormAlgoId.clear();
                rebuildParamForm();
            }
        } else {
            hasSelectedSpec = false;
            paramFormAlgoId.clear();
            rebuildParamForm();
        }
        updateAlgoButtonStyles();
        refreshProcessInputs();
        updateRunEnabled();
    }

    void rebuildParamForm()
    {
        if (!paramHostLayout) {
            return;
        }
        clearLayout(paramHostLayout);
        paramControls.clear();
        paramFormAlgoId.clear();

        if (!hasSelectedSpec) {
            if (algoDescriptionLabel) {
                algoDescriptionLabel->setText(tr("请选择一个算法以查看说明并配置参数。"));
            }
            auto* hint = new QLabel(tr("请从上方算法列表中选择算法。"), paramGroup);
            hint->setProperty("role", QStringLiteral("subtitle"));
            hint->setWordWrap(true);
            paramHostLayout->addWidget(hint);
            return;
        }
        paramFormAlgoId = selectedSpec.id;
        if (algoDescriptionLabel) {
            algoDescriptionLabel->setText(selectedSpec.description.isEmpty() ? tr("（无算法说明）")
                                                                              : selectedSpec.description);
        }
        if (selectedSpec.params.isEmpty()) {
            auto* hint = new QLabel(tr("该算法没有可调参数。"), paramGroup);
            hint->setProperty("role", QStringLiteral("subtitle"));
            paramHostLayout->addWidget(hint);
            return;
        }

        auto* formWidget = new QWidget(paramGroup);
        formWidget->setObjectName(QStringLiteral("paramForm"));
        auto* form = new QFormLayout(formWidget);
        form->setContentsMargins(0, 0, 0, 0);
        form->setHorizontalSpacing(10);
        form->setVerticalSpacing(8);
        form->setFieldGrowthPolicy(QFormLayout::AllNonFixedFieldsGrow);

        auto clearMessageOnEdit = [this]() {
            if (!updating && runMessageLabel && runMessageLabel->isVisible()) {
                showRunMessage(QString(), "danger");
            }
        };

        for (const pcv::algo::ParamSpec& param : selectedSpec.params) {
            const QString labelText = param.label.isEmpty() ? param.id : param.label;
            QWidget* control = nullptr;
            switch (param.type) {
            case pcv::algo::ParamType::Double: {
                auto* spin = new QDoubleSpinBox(formWidget);
                const int decimals = decimalsForParam(param);
                spin->setDecimals(decimals);
                double lo = param.minimum.isValid() ? param.minimum.toDouble() : -1.0e12;
                double hi = param.maximum.isValid() ? param.maximum.toDouble() : 1.0e12;
                if (hi < lo) {
                    std::swap(lo, hi);
                }
                spin->setRange(lo, hi);
                spin->setSingleStep(defaultStepFor(param));
                const double def = param.defaultValue.isValid() ? param.defaultValue.toDouble() : 0.0;
                spin->setValue(qBound(lo, def, hi));
                if (!param.unit.isEmpty()) {
                    spin->setSuffix(QStringLiteral(" ") + param.unit);
                }
                spin->setKeyboardTracking(false);
                spin->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
                spin->setToolTip(param.tooltip);
                spin->setObjectName(QStringLiteral("paramDouble_") + param.id);
                connect(spin, QOverload<double>::of(&QDoubleSpinBox::valueChanged), q,
                        [clearMessageOnEdit](double) { clearMessageOnEdit(); });
                auto* label = new QLabel(labelText, formWidget);
                label->setToolTip(param.tooltip);
                form->addRow(label, spin);
                control = spin;
                break;
            }
            case pcv::algo::ParamType::Int: {
                auto* spin = new QSpinBox(formWidget);
                const int lo = param.minimum.isValid() ? param.minimum.toInt() : -2000000000;
                const int hi = param.maximum.isValid() ? param.maximum.toInt() : 2000000000;
                spin->setRange(std::min(lo, hi), std::max(lo, hi));
                spin->setSingleStep(param.step > 0.0 ? std::max(1, static_cast<int>(std::lround(param.step))) : 1);
                const int def = param.defaultValue.isValid() ? param.defaultValue.toInt() : 0;
                spin->setValue(qBound(spin->minimum(), def, spin->maximum()));
                if (!param.unit.isEmpty()) {
                    spin->setSuffix(QStringLiteral(" ") + param.unit);
                }
                spin->setKeyboardTracking(false);
                spin->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
                spin->setToolTip(param.tooltip);
                spin->setObjectName(QStringLiteral("paramInt_") + param.id);
                connect(spin, QOverload<int>::of(&QSpinBox::valueChanged), q,
                        [clearMessageOnEdit](int) { clearMessageOnEdit(); });
                auto* label = new QLabel(labelText, formWidget);
                label->setToolTip(param.tooltip);
                form->addRow(label, spin);
                control = spin;
                break;
            }
            case pcv::algo::ParamType::Bool: {
                auto* check = new QCheckBox(labelText, formWidget);
                check->setChecked(param.defaultValue.toBool());
                check->setToolTip(param.tooltip);
                check->setObjectName(QStringLiteral("paramBool_") + param.id);
                connect(check, &QCheckBox::toggled, q,
                        [clearMessageOnEdit](bool) { clearMessageOnEdit(); });
                form->addRow(check);
                control = check;
                break;
            }
            case pcv::algo::ParamType::Enum: {
                auto* combo = new QComboBox(formWidget);
                QStringList labels = param.enumLabels;
                if (labels.isEmpty()) {
                    labels << tr("默认");
                }
                combo->addItems(labels);
                const int def = param.defaultValue.isValid() ? param.defaultValue.toInt() : 0;
                combo->setCurrentIndex(qBound(0, def, labels.size() - 1));
                combo->setToolTip(param.tooltip);
                combo->setObjectName(QStringLiteral("paramEnum_") + param.id);
                connect(combo, QOverload<int>::of(&QComboBox::currentIndexChanged), q,
                        [clearMessageOnEdit](int) { clearMessageOnEdit(); });
                auto* label = new QLabel(labelText, formWidget);
                label->setToolTip(param.tooltip);
                form->addRow(label, combo);
                control = combo;
                break;
            }
            }
            if (control) {
                ParamControl entry;
                entry.spec = param;
                entry.widget = control;
                paramControls.append(entry);
            }
        }
        paramHostLayout->addWidget(formWidget);
    }

    QVariantMap readParams() const
    {
        QVariantMap params;
        for (const ParamControl& pc : paramControls) {
            QVariant value;
            switch (pc.spec.type) {
            case pcv::algo::ParamType::Double:
                if (auto* spin = qobject_cast<QDoubleSpinBox*>(pc.widget)) {
                    value = spin->value();
                }
                break;
            case pcv::algo::ParamType::Int:
                if (auto* spin = qobject_cast<QSpinBox*>(pc.widget)) {
                    value = spin->value();
                }
                break;
            case pcv::algo::ParamType::Bool:
                if (auto* check = qobject_cast<QCheckBox*>(pc.widget)) {
                    value = check->isChecked();
                }
                break;
            case pcv::algo::ParamType::Enum:
                if (auto* combo = qobject_cast<QComboBox*>(pc.widget)) {
                    value = combo->currentIndex();
                }
                break;
            }
            params.insert(pc.spec.id, value);
        }
        return params;
    }

    void showRunMessage(const QString& text, const char* role)
    {
        if (!runMessageLabel) {
            return;
        }
        if (text.isEmpty()) {
            runMessageLabel->clear();
            runMessageLabel->setVisible(false);
            return;
        }
        runMessageLabel->setText(text);
        setLabelRole(runMessageLabel, role);
        runMessageLabel->setVisible(true);
    }

    void updateRunEnabled()
    {
        if (!runButton) {
            return;
        }
        bool can = runner && document && hasSelectedSpec && !running && paramFormAlgoId == selectedSpec.id &&
                   !selectedSpec.id.isEmpty();
        QString reason;
        const pcv::Layer* input = activeLayer();
        if (!runner) {
            can = false;
            reason = tr("任务队列未初始化");
        } else if (!hasSelectedSpec) {
            can = false;
            reason = tr("请先选择算法");
        } else if (running) {
            can = false;
            reason = tr("算法任务运行中");
        } else if (!input || !input->data) {
            can = false;
            reason = tr("请先在场景面板中激活输入图层");
        } else if (selectedSpec.requiresTargetLayer) {
            const pcv::LayerId targetId = targetCombo ? targetCombo->currentData().toULongLong()
                                                      : pcv::kInvalidLayerId;
            const pcv::Layer* target = document ? document->layer(targetId) : nullptr;
            if (targetId == pcv::kInvalidLayerId || !target || !target->data || targetId == input->id) {
                can = false;
                reason = tr("请选择有效的目标图层");
            }
        }
        runButton->setEnabled(can);
        runButton->setToolTip(reason.isEmpty() ? tr("运行当前选中的算法") : reason);
    }

    void refreshProcessInputs()
    {
        if (!tabs) {
            return;
        }
        const pcv::Layer* active = activeLayer();
        if (inputLayerLabel) {
            if (active) {
                inputLayerLabel->setText(tr("输入图层：%1（%2，%3 点）")
                                             .arg(active->name, pcv::layerKindDisplayName(active->kind),
                                                  formatCount(static_cast<quint64>(active->pointCount()))));
            } else {
                inputLayerLabel->setText(tr("输入图层：未选择（请先在场景面板中激活图层）"));
            }
        }
        const pcv::LayerId activeId = document ? document->activeLayerId() : pcv::kInvalidLayerId;
        const bool needTarget = hasSelectedSpec && selectedSpec.requiresTargetLayer;
        if (targetRowWidget) {
            targetRowWidget->setVisible(needTarget);
        }
        if (needTarget && targetCombo) {
            QSignalBlocker blocker(targetCombo);
            const pcv::LayerId previous = targetCombo->currentData().toULongLong();
            targetCombo->clear();
            int candidateCount = 0;
            QList<pcv::LayerId> candidates;
            if (document) {
                for (pcv::LayerId id : document->layerIds()) {
                    if (id == activeId) {
                        continue;
                    }
                    const pcv::Layer* l = document->layer(id);
                    if (!l) {
                        continue;
                    }
                    targetCombo->addItem(tr("%1（%2 点）").arg(l->name, formatCount(static_cast<quint64>(l->pointCount()))),
                                         static_cast<qulonglong>(id));
                    candidates.append(id);
                    ++candidateCount;
                }
            }
            if (candidateCount == 0) {
                targetCombo->addItem(tr("（无可用目标图层）"), static_cast<qulonglong>(pcv::kInvalidLayerId));
                targetCombo->setEnabled(false);
            } else {
                targetCombo->setEnabled(true);
                const int idx = targetCombo->findData(static_cast<qulonglong>(previous));
                targetCombo->setCurrentIndex(idx >= 0 ? idx : 0);
            }
            if (targetHintLabel) {
                const bool none = candidateCount == 0;
                targetHintLabel->setVisible(none);
                if (none) {
                    targetHintLabel->setText(tr("需要选择目标图层：请先打开或复制另一个图层。"));
                }
            }
        } else if (targetHintLabel) {
            targetHintLabel->setVisible(false);
        }

        const bool isRegistration = hasSelectedSpec &&
            (selectedSpec.category == QLatin1String("registration") || selectedSpec.supportsPreviewTransform);
        if (initialTransformRow) {
            initialTransformRow->setVisible(isRegistration);
        }
        if (initialTransformCheck) {
            const bool usable = isRegistration && lastReg.valid && activeId != pcv::kInvalidLayerId &&
                                activeId == lastReg.sourceLayerId;
            initialTransformCheck->setEnabled(usable);
            if (!usable) {
                QSignalBlocker blocker(initialTransformCheck);
                initialTransformCheck->setChecked(false);
            }
            initialTransformCheck->setToolTip(
                usable ? tr("使用上次成功配准的变换矩阵作为本次初始位姿（当前输入图层与上次配准源图层一致）。")
                       : tr("暂无与当前输入图层匹配的上次配准结果。成功完成一次配准后可用。"));
        }
        updateRunEnabled();
    }

    QString suggestionName(const pcv::algo::AlgorithmOutput& output, const QString& fallback) const
    {
        if (!output.suggestedName.trimmed().isEmpty()) {
            return output.suggestedName.trimmed();
        }
        return fallback;
    }

    pcv::ColorConfig defaultResultColor(const pcv::PointCloudData::Ptr& data, pcv::LayerKind kind) const
    {
        pcv::ColorConfig cfg;
        cfg.mode = pcv::ColorMode::Scalar;
        cfg.scalarField = QString::fromLatin1(pcv::kElevationField);
        cfg.colormap = pcv::Colormap::Viridis;
        cfg.autoRange = true;
        if (data) {
            const QStringList fields = data->labelFields();
            if (!fields.isEmpty()) {
                cfg.labelField = fields.first();
                bool hasClusterField = false;
                for (const QString& f : fields) {
                    if (f.contains(QLatin1String("cluster"), Qt::CaseInsensitive)) {
                        hasClusterField = true;
                        break;
                    }
                }
                if (kind == pcv::LayerKind::Segmented || hasClusterField) {
                    cfg.mode = pcv::ColorMode::Label;
                    cfg.labelField = fields.first();
                }
            }
        }
        return cfg;
    }

    pcv::Layer buildResultLayer(const pcv::algo::AlgorithmOutput& output, const QString& baseName) const
    {
        pcv::Layer layer;
        layer.name = baseName;
        layer.kind = output.kind;
        layer.data = output.data;
        layer.visible = true;
        layer.pointSize = 2.0f;
        layer.color = defaultResultColor(output.data, output.kind);
        return layer;
    }

    void clearResultPanel()
    {
        discardPendingPreview();
        clearLayout(resultLayout);
        resetResultPointers();
        if (resultGroup) {
            resultGroup->hide();
        }
    }

    void discardPendingPreview()
    {
        if (pending.previewActive && document && pending.request.inputLayer != pcv::kInvalidLayerId) {
            if (const pcv::Layer* layer = document->layer(pending.request.inputLayer)) {
                if (layer->hasPreviewTransform) {
                    document->setPreviewTransform(pending.request.inputLayer, nullptr);
                }
            }
        }
        pending.previewActive = false;
    }

    void addResultCommon(const pcv::algo::AlgorithmOutput& output, const QString& statusText,
                         const char* statusRole)
    {
        if (!statusText.isEmpty()) {
            resultStatusLabel = new QLabel(statusText, resultGroup);
            resultStatusLabel->setObjectName(QStringLiteral("resultStatusLabel"));
            resultStatusLabel->setWordWrap(true);
            resultStatusLabel->setTextInteractionFlags(Qt::TextSelectableByMouse);
            setLabelRole(resultStatusLabel, statusRole);
            resultLayout->addWidget(resultStatusLabel);
        }
        if (!output.summary.trimmed().isEmpty()) {
            auto* heading = new QLabel(tr("摘要"), resultGroup);
            heading->setProperty("role", QStringLiteral("section"));
            resultLayout->addWidget(heading);
            auto* summary = new QLabel(output.summary, resultGroup);
            summary->setObjectName(QStringLiteral("resultSummaryLabel"));
            summary->setWordWrap(true);
            summary->setTextInteractionFlags(Qt::TextSelectableByMouse);
            resultLayout->addWidget(summary);
        }
        if (!output.metrics.isEmpty()) {
            auto* heading = new QLabel(tr("指标"), resultGroup);
            heading->setProperty("role", QStringLiteral("section"));
            resultLayout->addWidget(heading);
            auto* grid = new QFormLayout();
            grid->setContentsMargins(0, 0, 0, 0);
            grid->setHorizontalSpacing(12);
            grid->setVerticalSpacing(4);
            for (auto it = output.metrics.constBegin(); it != output.metrics.constEnd(); ++it) {
                auto* keyLabel = new QLabel(metricLabel(it.key()), resultGroup);
                keyLabel->setProperty("role", QStringLiteral("subtitle"));
                auto* valueLabel = new QLabel(metricValue(it.key(), it.value()), resultGroup);
                valueLabel->setObjectName(QStringLiteral("metric_") + it.key());
                valueLabel->setTextInteractionFlags(Qt::TextSelectableByMouse);
                grid->addRow(keyLabel, valueLabel);
            }
            resultLayout->addLayout(grid);
        }
        if (!output.warnings.isEmpty()) {
            auto* heading = new QLabel(tr("警告"), resultGroup);
            heading->setProperty("role", QStringLiteral("warning"));
            resultLayout->addWidget(heading);
            for (const QString& warning : output.warnings) {
                auto* label = new QLabel(QStringLiteral("• ") + warning, resultGroup);
                label->setProperty("role", QStringLiteral("warning"));
                label->setWordWrap(true);
                label->setTextInteractionFlags(Qt::TextSelectableByMouse);
                resultLayout->addWidget(label);
            }
        }
        if (!output.details.isEmpty()) {
            auto* heading = new QLabel(tr("详细信息"), resultGroup);
            heading->setProperty("role", QStringLiteral("section"));
            resultLayout->addWidget(heading);
            auto* details = new QLabel(output.details.join(QLatin1Char('\n')), resultGroup);
            details->setWordWrap(true);
            details->setTextInteractionFlags(Qt::TextSelectableByMouse);
            resultLayout->addWidget(details);
        }
    }

    void showRegistrationResult()
    {
        clearLayout(resultLayout);
        resetResultPointers();
        const pcv::algo::AlgorithmOutput& output = pending.output;
        const bool hasData = output.data && !output.data->empty();
        const QString status = hasData
            ? tr("配准结果待确认：可预览配准变换，然后选择应用或取消。")
            : tr("配准结果为空，无法应用到新图层（仍可预览变换）。");
        const char* role = hasData ? "subtitle" : "warning";
        addResultCommon(output, status, role);

        auto* matrixHeading = new QLabel(tr("变换矩阵"), resultGroup);
        matrixHeading->setProperty("role", QStringLiteral("section"));
        resultLayout->addWidget(matrixHeading);
        auto* matrixLabel = new QLabel(formatMatrix4(output.transform), resultGroup);
        matrixLabel->setObjectName(QStringLiteral("resultMatrix"));
        matrixLabel->setFont(QFontDatabase::systemFont(QFontDatabase::FixedFont));
        matrixLabel->setTextInteractionFlags(Qt::TextSelectableByMouse);
        matrixLabel->setStyleSheet(QStringLiteral("QLabel { padding: 6px; border-radius: 6px; }"));
        resultLayout->addWidget(matrixLabel);

        previewCheck = new QCheckBox(tr("预览配准结果（仅视口显示，不修改点云数据）"), resultGroup);
        previewCheck->setObjectName(QStringLiteral("previewTransformCheck"));
        previewCheck->setChecked(false);
        previewCheck->setToolTip(tr("在视口中以预览变换显示源图层；取消勾选可恢复原始显示。"));
        connect(previewCheck, &QCheckBox::toggled, q, [this](bool checked) { onPreviewToggled(checked); });
        resultLayout->addWidget(previewCheck);

        auto* buttonRow = new QHBoxLayout();
        buttonRow->setContentsMargins(0, 0, 0, 0);
        buttonRow->setSpacing(8);
        buttonRow->addStretch(1);
        applyButton = new QPushButton(tr("应用"), resultGroup);
        applyButton->setObjectName(QStringLiteral("applyRegistrationButton"));
        applyButton->setProperty("accent", true);
        applyButton->setCursor(Qt::PointingHandCursor);
        applyButton->setEnabled(hasData);
        if (!hasData) {
            applyButton->setToolTip(tr("配准结果为空，无法应用"));
        }
        connect(applyButton, &QPushButton::clicked, q, [this]() { applyPendingRegistration(); });
        discardResultButton = new QPushButton(tr("取消"), resultGroup);
        discardResultButton->setObjectName(QStringLiteral("cancelRegistrationButton"));
        discardResultButton->setCursor(Qt::PointingHandCursor);
        connect(discardResultButton, &QPushButton::clicked, q, [this]() { cancelPendingRegistration(); });
        buttonRow->addWidget(applyButton);
        buttonRow->addWidget(discardResultButton);
        resultLayout->addLayout(buttonRow);

        resultGroup->show();
    }

    void onPreviewToggled(bool checked)
    {
        if (!pending.valid || !document) {
            return;
        }
        const pcv::LayerId sourceId = pending.request.inputLayer;
        if (checked) {
            const pcv::Layer* src = document->layer(sourceId);
            if (!src) {
                showResultStatus(tr("源图层已不存在，无法预览配准结果。"), "warning");
                if (previewCheck) {
                    QSignalBlocker blocker(previewCheck);
                    previewCheck->setChecked(false);
                }
                return;
            }
            const QString sourceName = src->name;
            document->setPreviewTransform(sourceId, &pending.output.transform);
            pending.previewActive = true;
            pcv::platform::logInfo(QStringLiteral("算法"), tr("开始预览配准结果（源图层：%1）").arg(sourceName));
        } else {
            if (const pcv::Layer* src = document->layer(sourceId)) {
                if (pending.previewActive && src->hasPreviewTransform) {
                    document->setPreviewTransform(sourceId, nullptr);
                }
                pcv::platform::logInfo(QStringLiteral("算法"), tr("已关闭配准预览"));
            }
            pending.previewActive = false;
        }
    }

    void showResultStatus(const QString& text, const char* role)
    {
        if (!resultStatusLabel) {
            return;
        }
        resultStatusLabel->setText(text);
        setLabelRole(resultStatusLabel, role);
    }

    void applyPendingRegistration()
    {
        if (!pending.valid || !document) {
            return;
        }
        const pcv::LayerId sourceId = pending.request.inputLayer;
        const pcv::LayerId targetId = pending.request.targetLayer;
        const QString sourceNameBefore = document->layer(sourceId) ? document->layer(sourceId)->name : QString();
        const bool sourceExists = document->layer(sourceId) != nullptr;
        if (pending.previewActive && sourceExists) {
            const pcv::Layer* src = document->layer(sourceId);
            if (src && src->hasPreviewTransform) {
                document->setPreviewTransform(sourceId, nullptr);
            }
        }
        pending.previewActive = false;
        if (previewCheck) {
            QSignalBlocker blocker(previewCheck);
            previewCheck->setChecked(false);
            previewCheck->setEnabled(false);
        }
        const pcv::algo::AlgorithmOutput output = pending.output;
        const pcv::algo::AlgorithmSpec spec = pending.spec;
        const QString algorithmId = pending.algorithmId;
        if (!output.data || output.data->empty()) {
            showResultStatus(tr("配准结果为空，无法应用。"), "danger");
            pcv::platform::logWarning(QStringLiteral("算法"), tr("无法应用配准结果：结果点云为空"));
            if (applyButton) {
                applyButton->setEnabled(false);
            }
            return;
        }
        QString baseName;
        if (!sourceNameBefore.isEmpty()) {
            baseName = tr("%1 已配准").arg(sourceNameBefore);
        } else {
            baseName = suggestionName(output, spec.name.isEmpty() ? algorithmId : spec.name);
        }
        pcv::Layer layer = buildResultLayer(output, baseName);
        pcv::LayerId newId = pcv::kInvalidLayerId;
        if (sourceExists) {
            newId = document->addResultLayer(sourceId, layer, true, true);
        } else {
            newId = document->addLayer(layer, true);
            pcv::platform::logWarning(QStringLiteral("算法"), tr("源图层已不存在，配准结果已作为新图层添加"));
        }
        if (newId == pcv::kInvalidLayerId) {
            showResultStatus(tr("应用配准结果失败：无法添加新图层。"), "danger");
            pcv::platform::logError(QStringLiteral("算法"), tr("应用配准结果失败：无法添加新图层"));
            return;
        }
        const QString newName = document->layer(newId) ? document->layer(newId)->name : layer.name;
        lastReg.valid = true;
        lastReg.sourceLayerId = sourceId;
        lastReg.targetLayerId = targetId;
        lastReg.transform = output.transform;
        pending.valid = false;
        pending.applied = true;
        const QString statusText = tr("已应用配准结果，新图层：%1（%2 点）")
                                       .arg(newName, formatCount(static_cast<quint64>(output.data->size())));
        pcv::platform::logInfo(QStringLiteral("算法"), statusText);
        if (resultStatusLabel) {
            showResultStatus(statusText, "success");
        }
        if (applyButton) {
            applyButton->setEnabled(false);
        }
        if (discardResultButton) {
            discardResultButton->setEnabled(false);
        }
        refreshProcessInputs();
        updateRunEnabled();
    }

    void cancelPendingRegistration()
    {
        if (!pending.valid) {
            clearResultPanel();
            return;
        }
        discardPendingPreview();
        const QString name = pending.algorithmName;
        pending = PendingResult();
        clearLayout(resultLayout);
        resetResultPointers();
        if (resultGroup) {
            resultGroup->hide();
        }
        pcv::platform::logInfo(QStringLiteral("算法"), tr("已取消配准结果：%1").arg(name));
        refreshProcessInputs();
        updateRunEnabled();
    }

    // ------------------------------------------------------------ runner slots
    void updateTaskUi()
    {
        if (taskStatusRow) {
            taskStatusRow->setVisible(running);
        }
        if (taskCancelButton) {
            if (running) {
                taskCancelButton->setEnabled(true);
                taskCancelButton->setText(tr("取消任务"));
            }
        }
        if (taskProgress && !running) {
            taskProgress->setValue(0);
        }
        if (taskStageLabel && !running) {
            taskStageLabel->clear();
        }
        updateRunEnabled();
    }

    void onTaskStarted(quint64 taskId, const QString& algorithmId)
    {
        discardPendingPreview();
        pending = PendingResult();
        clearLayout(resultLayout);
        resetResultPointers();
        if (resultGroup) {
            resultGroup->hide();
        }
        clearRunMessageLabel();
        running = true;
        currentTaskId = taskId;
        currentAlgorithmId = algorithmId;
        if (taskProgress) {
            taskProgress->setValue(0);
        }
        if (taskStageLabel) {
            taskStageLabel->setText(tr("准备中…"));
        }
        updateTaskUi();
        pcv::platform::logInfo(QStringLiteral("算法"), tr("开始执行算法：%1").arg(algorithmName(algorithmId)));
    }

    void clearRunMessageLabel()
    {
        if (runMessageLabel) {
            runMessageLabel->clear();
            runMessageLabel->setVisible(false);
        }
    }

    void onProgress(quint64 taskId, float fraction, const QString& stage)
    {
        if (currentTaskId != 0 && taskId != currentTaskId) {
            return;
        }
        const int percent = qBound(0, static_cast<int>(fraction * 100.0f + 0.5f), 100);
        if (taskProgress) {
            taskProgress->setValue(percent);
        }
        if (taskStageLabel) {
            taskStageLabel->setText(stage.isEmpty() ? QStringLiteral("%1%").arg(percent)
                                                    : QStringLiteral("%1% · %2").arg(percent).arg(stage));
        }
    }

    void onTaskFailed(quint64, const QString& algorithmId, const pcv::algo::AlgorithmRequest&, const QString& error)
    {
        running = false;
        currentTaskId = 0;
        currentAlgorithmId.clear();
        updateTaskUi();
        const QString name = algorithmName(algorithmId);
        pcv::platform::logError(QStringLiteral("算法"), tr("%1 执行失败：%2").arg(name, error));
        showRunMessage(tr("任务失败：%1").arg(error), "danger");
        updateRunEnabled();
    }

    void onTaskCanceled(quint64, const QString& algorithmId)
    {
        running = false;
        currentTaskId = 0;
        currentAlgorithmId.clear();
        updateTaskUi();
        pcv::platform::logInfo(QStringLiteral("算法"), tr("%1 任务已取消").arg(algorithmName(algorithmId)));
        showRunMessage(tr("已取消"), "warning");
        updateRunEnabled();
    }

    void onTaskFinished(quint64, const QString& algorithmId, const pcv::algo::AlgorithmRequest& request,
                        const pcv::algo::AlgorithmOutput& output)
    {
        running = false;
        currentTaskId = 0;
        currentAlgorithmId.clear();
        updateTaskUi();

        const pcv::algo::AlgorithmSpec* specPtr =
            pcv::algo::AlgorithmRegistry::instance().specification(algorithmId);
        pcv::algo::AlgorithmSpec spec;
        if (specPtr) {
            spec = *specPtr;
        }
        if (spec.id.isEmpty()) {
            spec.id = algorithmId;
        }
        if (spec.name.isEmpty()) {
            spec.name = algorithmId;
        }
        const QString name = spec.name;

        pcv::platform::logInfo(QStringLiteral("算法"), tr("%1 执行完成").arg(name));
        if (!output.summary.trimmed().isEmpty()) {
            pcv::platform::logInfo(QStringLiteral("算法"), tr("摘要：%1").arg(oneLine(output.summary)));
        }
        for (const QString& warning : output.warnings) {
            pcv::platform::logWarning(QStringLiteral("算法"), tr("警告：%1").arg(warning));
        }

        const bool isRegistration = spec.supportsPreviewTransform || output.hasTransform;
        if (isRegistration) {
            pending = PendingResult();
            pending.valid = true;
            pending.algorithmId = algorithmId;
            pending.algorithmName = name;
            pending.spec = spec;
            pending.request = request;
            pending.output = output;
            pending.previewActive = false;
            pending.applied = false;
            if (output.hasTransform) {
                lastReg.valid = true;
                lastReg.sourceLayerId = request.inputLayer;
                lastReg.targetLayerId = request.targetLayer;
                lastReg.transform = output.transform;
            }
            refreshProcessInputs();
            showRegistrationResult();
            pcv::platform::logInfo(QStringLiteral("算法"),
                                   tr("配准结果等待确认：可预览变换、应用或取消。"));
        } else if (output.data && !output.data->empty()) {
            if (!document) {
                const QString statusText = tr("无法添加结果图层：文档未初始化。");
                pcv::platform::logError(QStringLiteral("算法"), statusText);
                clearLayout(resultLayout);
                resetResultPointers();
                addResultCommon(output, statusText, "danger");
                resultGroup->show();
            } else {
                const QString baseName = suggestionName(output, spec.name.isEmpty() ? algorithmId : spec.name);
                pcv::Layer layer = buildResultLayer(output, baseName);
                pcv::LayerId newId = pcv::kInvalidLayerId;
                bool inputMissing = false;
                if (document->layer(request.inputLayer)) {
                    newId = document->addResultLayer(request.inputLayer, layer, true, true);
                } else {
                    inputMissing = true;
                    newId = document->addLayer(layer, true);
                }
                QString statusText;
                const char* role = "success";
                if (newId != pcv::kInvalidLayerId) {
                    const QString finalName = document->layer(newId) ? document->layer(newId)->name : layer.name;
                    if (inputMissing) {
                        pcv::platform::logWarning(QStringLiteral("算法"),
                                                  tr("输入图层已不存在，结果已作为新图层添加"));
                    }
                    statusText = tr("已添加结果图层：%1（%2 点）")
                                     .arg(finalName, formatCount(static_cast<quint64>(output.data->size())));
                    pcv::platform::logInfo(QStringLiteral("算法"), statusText);
                } else {
                    statusText = tr("无法添加结果图层（点云为空或无效）。");
                    role = "danger";
                    pcv::platform::logError(QStringLiteral("算法"), statusText);
                }
                clearLayout(resultLayout);
                resetResultPointers();
                addResultCommon(output, statusText, role);
                resultGroup->show();
            }
        } else {
            const QString statusText = output.data ? tr("算法结果为空，未添加图层。")
                                                   : tr("算法未返回有效点云，未添加图层。");
            pcv::platform::logWarning(QStringLiteral("算法"), statusText);
            clearLayout(resultLayout);
            resetResultPointers();
            addResultCommon(output, statusText, "warning");
            resultGroup->show();
        }
        updateRunEnabled();
    }

    void runSelectedAlgorithm()
    {
        if (!document) {
            return;
        }
        if (!hasSelectedSpec) {
            showRunMessage(tr("请先选择算法。"), "danger");
            return;
        }
        if (!runner) {
            showRunMessage(tr("算法任务队列未初始化。"), "danger");
            return;
        }
        if (running || runner->isBusy()) {
            showRunMessage(tr("已有算法任务正在运行，请等待完成或取消。"), "warning");
            return;
        }
        const pcv::LayerId inputId = document->activeLayerId();
        const pcv::Layer* inputLayer = document->layer(inputId);
        if (!inputLayer || !inputLayer->data) {
            showRunMessage(tr("请先在场景面板中激活一个输入图层。"), "danger");
            return;
        }
        pcv::algo::AlgorithmRequest request;
        request.inputLayer = inputId;
        const pcv::Layer* targetLayer = nullptr;
        pcv::PointCloudData::Ptr targetData;
        if (selectedSpec.requiresTargetLayer) {
            const pcv::LayerId targetId = targetCombo ? targetCombo->currentData().toULongLong()
                                                      : pcv::kInvalidLayerId;
            targetLayer = document->layer(targetId);
            if (targetId == pcv::kInvalidLayerId || !targetLayer || !targetLayer->data || targetId == inputId) {
                showRunMessage(tr("请选择有效的目标图层（不能与输入图层相同）。"), "danger");
                return;
            }
            request.targetLayer = targetId;
            targetData = targetLayer->data;
        }
        request.params = readParams();
        QString error;
        if (!pcv::algo::AlgorithmRegistry::instance().validateRequest(
                selectedSpec.id, request.params, inputLayer->data,
                selectedSpec.requiresTargetLayer ? targetData : pcv::PointCloudData::Ptr(), &error)) {
            const QString msg = error.isEmpty() ? tr("参数校验失败，请检查输入。") : error;
            showRunMessage(msg, "danger");
            pcv::platform::logWarning(QStringLiteral("算法"), tr("参数校验失败：%1").arg(msg));
            return;
        }
        const bool isRegistration = selectedSpec.category == QLatin1String("registration") ||
                                    selectedSpec.supportsPreviewTransform;
        if (isRegistration && initialTransformCheck && initialTransformCheck->isEnabled() &&
            initialTransformCheck->isChecked() && lastReg.valid && lastReg.sourceLayerId == inputId) {
            request.hasInitialTransform = true;
            request.initialTransform = lastReg.transform;
        }
        clearRunMessageLabel();
        const quint64 taskId = runner->enqueue(document.data(), selectedSpec.id, request);
        if (taskId == 0) {
            const QString msg = runner->lastError().isEmpty() ? tr("无法启动算法任务。") : runner->lastError();
            showRunMessage(msg, "danger");
            pcv::platform::logWarning(QStringLiteral("算法"), tr("启动任务失败：%1").arg(msg));
            updateRunEnabled();
            return;
        }
        if (!running) {
            running = true;
            currentTaskId = taskId;
            currentAlgorithmId = selectedSpec.id;
            updateTaskUi();
        }
    }

    // ------------------------------------------------------------ document wiring
    void onDocumentActiveLayerChanged()
    {
        refreshProperties();
        refreshProcessInputs();
        updateRunEnabled();
    }

    void onDocumentStructureChanged()
    {
        refreshProperties();
        refreshProcessInputs();
        updateRunEnabled();
    }

    void onDocumentLayerChanged(pcv::LayerId id, pcv::LayerChangeFlags flags)
    {
        if (!document) {
            return;
        }
        const bool isActive = (id == document->activeLayerId());
        if (isActive) {
            refreshProperties(flags);
        }
        if ((flags & pcv::LayerChange::Metadata) || (isActive && (flags & pcv::LayerChange::Geometry))) {
            refreshProcessInputs();
        }
        updateRunEnabled();
    }

    void onDocumentSelectionChanged(pcv::LayerId id)
    {
        if (!document || id != document->activeLayerId()) {
            return;
        }
        refreshProperties(pcv::LayerChangeFlags(pcv::LayerChange::Selection));
    }
};

InspectorPanel::InspectorPanel(QWidget* parent)
    : QWidget(parent)
    , d(std::make_unique<Private>())
{
    d->q = this;
    ensureUiResources();
    setObjectName(QStringLiteral("inspectorPanel"));
    setMinimumWidth(280);

    auto* root = new QVBoxLayout(this);
    root->setContentsMargins(0, 0, 0, 0);
    root->setSpacing(0);

    d->tabs = new QTabWidget(this);
    d->tabs->setObjectName(QStringLiteral("inspectorTabs"));
    d->tabs->setDocumentMode(false);
    root->addWidget(d->tabs);

    // ---- Properties tab ----
    auto* propPage = new QWidget(d->tabs);
    propPage->setObjectName(QStringLiteral("propertiesPage"));
    auto* propPageLayout = new QVBoxLayout(propPage);
    propPageLayout->setContentsMargins(8, 8, 8, 8);
    propPageLayout->setSpacing(0);
    d->propStack = new QStackedWidget(propPage);
    d->propStack->setObjectName(QStringLiteral("propertyStack"));

    auto* emptyPage = new QWidget(d->propStack);
    auto* emptyLayout = new QVBoxLayout(emptyPage);
    emptyLayout->setContentsMargins(16, 16, 16, 16);
    emptyLayout->addStretch(1);
    d->propEmptyLabel = new QLabel(tr("未选择图层\n请在左侧场景面板中选择图层，或打开点云文件。"), emptyPage);
    d->propEmptyLabel->setObjectName(QStringLiteral("propEmptyLabel"));
    d->propEmptyLabel->setProperty("role", QStringLiteral("subtitle"));
    d->propEmptyLabel->setAlignment(Qt::AlignCenter);
    d->propEmptyLabel->setWordWrap(true);
    emptyLayout->addWidget(d->propEmptyLabel);
    emptyLayout->addStretch(1);
    d->propStack->addWidget(emptyPage);

    d->propScroll = new QScrollArea(d->propStack);
    d->propScroll->setObjectName(QStringLiteral("propertyScroll"));
    d->propScroll->setWidgetResizable(true);
    d->propScroll->setFrameShape(QFrame::NoFrame);
    d->propScroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    d->propScroll->setStyleSheet(QStringLiteral("QScrollArea { background: transparent; border: none; }"));
    d->propContent = new QWidget(d->propScroll);
    d->propContent->setObjectName(QStringLiteral("propertyContent"));
    d->propContent->setStyleSheet(QStringLiteral("QWidget#propertyContent { background: transparent; }"));
    d->propContentLayout = new QVBoxLayout(d->propContent);
    d->propContentLayout->setContentsMargins(4, 4, 6, 8);
    d->propContentLayout->setSpacing(12);
    d->propScroll->setWidget(d->propContent);
    d->propStack->addWidget(d->propScroll);
    d->propStack->setCurrentIndex(0);
    propPageLayout->addWidget(d->propStack);
    d->tabs->addTab(propPage, tr("属性"));

    // ---- Process tab ----
    auto* processPage = new QWidget(d->tabs);
    processPage->setObjectName(QStringLiteral("processPage"));
    auto* processPageLayout = new QVBoxLayout(processPage);
    processPageLayout->setContentsMargins(8, 8, 8, 8);
    processPageLayout->setSpacing(0);
    d->processScroll = new QScrollArea(processPage);
    d->processScroll->setObjectName(QStringLiteral("processScroll"));
    d->processScroll->setWidgetResizable(true);
    d->processScroll->setFrameShape(QFrame::NoFrame);
    d->processScroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    d->processScroll->setStyleSheet(QStringLiteral("QScrollArea { background: transparent; border: none; }"));
    d->processContent = new QWidget(d->processScroll);
    d->processContent->setObjectName(QStringLiteral("processContent"));
    d->processContent->setStyleSheet(QStringLiteral("QWidget#processContent { background: transparent; }"));
    d->processLayout = new QVBoxLayout(d->processContent);
    d->processLayout->setContentsMargins(4, 4, 6, 8);
    d->processLayout->setSpacing(10);

    auto* algoHeading = new QLabel(tr("算法"), d->processContent);
    algoHeading->setProperty("role", QStringLiteral("section"));
    d->processLayout->addWidget(algoHeading);

    d->algoListLayout = new QVBoxLayout();
    d->algoListLayout->setContentsMargins(0, 0, 0, 0);
    d->algoListLayout->setSpacing(8);
    d->processLayout->addLayout(d->algoListLayout);

    d->paramGroup = new QGroupBox(tr("参数配置"), d->processContent);
    d->paramGroup->setObjectName(QStringLiteral("paramGroup"));
    auto* paramGroupLayout = new QVBoxLayout(d->paramGroup);
    paramGroupLayout->setContentsMargins(12, 14, 12, 12);
    paramGroupLayout->setSpacing(8);

    d->algoDescriptionLabel = new QLabel(d->paramGroup);
    d->algoDescriptionLabel->setObjectName(QStringLiteral("algoDescriptionLabel"));
    d->algoDescriptionLabel->setProperty("role", QStringLiteral("subtitle"));
    d->algoDescriptionLabel->setWordWrap(true);
    d->algoDescriptionLabel->setText(tr("请选择一个算法以查看说明并配置参数。"));
    paramGroupLayout->addWidget(d->algoDescriptionLabel);

    d->inputLayerLabel = new QLabel(d->paramGroup);
    d->inputLayerLabel->setObjectName(QStringLiteral("inputLayerLabel"));
    d->inputLayerLabel->setWordWrap(true);
    d->inputLayerLabel->setText(tr("输入图层：未选择（请先在场景面板中激活图层）"));
    paramGroupLayout->addWidget(d->inputLayerLabel);

    d->targetRowWidget = new QWidget(d->paramGroup);
    d->targetRowWidget->setObjectName(QStringLiteral("targetLayerRow"));
    auto* targetRowLayout = new QVBoxLayout(d->targetRowWidget);
    targetRowLayout->setContentsMargins(0, 0, 0, 0);
    targetRowLayout->setSpacing(4);
    auto* targetForm = new QFormLayout();
    targetForm->setContentsMargins(0, 0, 0, 0);
    targetForm->setHorizontalSpacing(10);
    d->targetCombo = new QComboBox(d->targetRowWidget);
    d->targetCombo->setObjectName(QStringLiteral("targetLayerCombo"));
    targetForm->addRow(tr("目标图层"), d->targetCombo);
    targetRowLayout->addLayout(targetForm);
    d->targetHintLabel = new QLabel(d->targetRowWidget);
    d->targetHintLabel->setObjectName(QStringLiteral("targetLayerHint"));
    d->targetHintLabel->setProperty("role", QStringLiteral("warning"));
    d->targetHintLabel->setWordWrap(true);
    d->targetHintLabel->setVisible(false);
    targetRowLayout->addWidget(d->targetHintLabel);
    d->targetRowWidget->setVisible(false);
    paramGroupLayout->addWidget(d->targetRowWidget);

    d->initialTransformRow = new QWidget(d->paramGroup);
    d->initialTransformRow->setObjectName(QStringLiteral("initialTransformRow"));
    auto* initLayout = new QVBoxLayout(d->initialTransformRow);
    initLayout->setContentsMargins(0, 0, 0, 0);
    d->initialTransformCheck = new QCheckBox(tr("以上一次配准结果作为初值"), d->initialTransformRow);
    d->initialTransformCheck->setObjectName(QStringLiteral("initialTransformCheck"));
    d->initialTransformCheck->setEnabled(false);
    initLayout->addWidget(d->initialTransformCheck);
    d->initialTransformRow->setVisible(false);
    paramGroupLayout->addWidget(d->initialTransformRow);

    d->paramHostLayout = new QVBoxLayout();
    d->paramHostLayout->setContentsMargins(0, 0, 0, 0);
    d->paramHostLayout->setSpacing(6);
    paramGroupLayout->addLayout(d->paramHostLayout);

    d->runMessageLabel = new QLabel(d->paramGroup);
    d->runMessageLabel->setObjectName(QStringLiteral("runMessageLabel"));
    d->runMessageLabel->setWordWrap(true);
    d->runMessageLabel->setTextInteractionFlags(Qt::TextSelectableByMouse);
    d->runMessageLabel->setVisible(false);
    paramGroupLayout->addWidget(d->runMessageLabel);

    d->runButton = new QPushButton(tr("运行算法"), d->paramGroup);
    d->runButton->setObjectName(QStringLiteral("runButton"));
    d->runButton->setProperty("accent", true);
    d->runButton->setCursor(Qt::PointingHandCursor);
    d->runButton->setMinimumHeight(34);
    d->runButton->setEnabled(false);
    paramGroupLayout->addWidget(d->runButton);

    d->taskStatusRow = new QWidget(d->paramGroup);
    d->taskStatusRow->setObjectName(QStringLiteral("taskStatusRow"));
    auto* taskLayout = new QHBoxLayout(d->taskStatusRow);
    taskLayout->setContentsMargins(0, 0, 0, 0);
    taskLayout->setSpacing(8);
    d->taskProgress = new QProgressBar(d->taskStatusRow);
    d->taskProgress->setObjectName(QStringLiteral("algoTaskProgress"));
    d->taskProgress->setRange(0, 100);
    d->taskProgress->setValue(0);
    d->taskProgress->setTextVisible(true);
    d->taskProgress->setFixedHeight(16);
    d->taskStageLabel = new QLabel(d->taskStatusRow);
    d->taskStageLabel->setObjectName(QStringLiteral("algoTaskStageLabel"));
    d->taskStageLabel->setProperty("role", QStringLiteral("subtitle"));
    d->taskStageLabel->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Preferred);
    d->taskCancelButton = new QPushButton(tr("取消任务"), d->taskStatusRow);
    d->taskCancelButton->setObjectName(QStringLiteral("algoCancelButton"));
    d->taskCancelButton->setCursor(Qt::PointingHandCursor);
    taskLayout->addWidget(d->taskProgress, 1);
    taskLayout->addWidget(d->taskStageLabel, 1);
    taskLayout->addWidget(d->taskCancelButton);
    d->taskStatusRow->setVisible(false);
    paramGroupLayout->addWidget(d->taskStatusRow);

    d->processLayout->addWidget(d->paramGroup);

    d->resultGroup = new QGroupBox(tr("结果"), d->processContent);
    d->resultGroup->setObjectName(QStringLiteral("resultGroup"));
    d->resultLayout = new QVBoxLayout(d->resultGroup);
    d->resultLayout->setContentsMargins(12, 14, 12, 12);
    d->resultLayout->setSpacing(8);
    d->resultGroup->setVisible(false);
    d->processLayout->addWidget(d->resultGroup);

    d->processLayout->addStretch(1);
    d->processScroll->setWidget(d->processContent);
    processPageLayout->addWidget(d->processScroll);
    d->tabs->addTab(processPage, tr("处理"));

    // ---- Signals ----
    connect(d->tabs, &QTabWidget::currentChanged, this, [this](int index) {
        if (index == 1) {
            d->syncAlgorithms(false);
        }
    });
    connect(d->runButton, &QPushButton::clicked, this, [this]() { d->runSelectedAlgorithm(); });
    connect(d->taskCancelButton, &QPushButton::clicked, this, [this]() {
        if (d->taskCancelButton) {
            d->taskCancelButton->setEnabled(false);
            d->taskCancelButton->setText(tr("正在取消…"));
        }
        if (d->runner) {
            d->runner->cancelCurrent();
        }
        pcv::platform::logInfo(QStringLiteral("任务"), tr("正在取消当前任务…"));
    });

    connect(&pcv::platform::ThemeManager::instance(), &pcv::platform::ThemeManager::themeChanged, this,
            [this](pcv::platform::ThemeMode) {
                d->applyThemeStyle();
                refresh();
            });

    d->applyThemeStyle();
    d->syncAlgorithms(true);
}

InspectorPanel::~InspectorPanel() = default;

void InspectorPanel::setDocument(pcv::Document* document)
{
    for (const auto& c : d->docConnections) {
        QObject::disconnect(c);
    }
    d->docConnections.clear();
    d->document = document;
    if (document) {
        d->docConnections << connect(document, &pcv::Document::activeLayerChanged, this,
                                     [this](pcv::LayerId) { d->onDocumentActiveLayerChanged(); });
        d->docConnections << connect(document, &pcv::Document::layerAdded, this,
                                     [this](pcv::LayerId) { d->onDocumentStructureChanged(); });
        d->docConnections << connect(document, &pcv::Document::layerRemoved, this,
                                     [this](pcv::LayerId) { d->onDocumentStructureChanged(); });
        d->docConnections << connect(document, &pcv::Document::layerChanged, this,
                                     [this](pcv::LayerId id, pcv::LayerChangeFlags flags) {
                                         d->onDocumentLayerChanged(id, flags);
                                     });
        d->docConnections << connect(document, &pcv::Document::selectionChanged, this,
                                     [this](pcv::LayerId id) { d->onDocumentSelectionChanged(id); });
    }
    d->refreshProperties();
    d->refreshProcessInputs();
    d->updateRunEnabled();
}

pcv::Document* InspectorPanel::document() const
{
    return d->document.data();
}

void InspectorPanel::setRunner(pcv::algo::AlgorithmRunner* runner)
{
    for (const auto& c : d->runnerConnections) {
        QObject::disconnect(c);
    }
    d->runnerConnections.clear();
    d->runner = runner;
    if (runner) {
        d->runnerConnections << connect(runner, &pcv::algo::AlgorithmRunner::taskStarted, this,
                                        [this](quint64 id, const QString& algoId) { d->onTaskStarted(id, algoId); });
        d->runnerConnections << connect(runner, &pcv::algo::AlgorithmRunner::progress, this,
                                        [this](quint64 id, float fraction, const QString& stage) {
                                            d->onProgress(id, fraction, stage);
                                        });
        d->runnerConnections << connect(
            runner, &pcv::algo::AlgorithmRunner::taskFinished, this,
            [this](quint64 id, const QString& algoId, const pcv::algo::AlgorithmRequest& request,
                   const pcv::algo::AlgorithmOutput& output) {
                d->onTaskFinished(id, algoId, request, output);
            });
        d->runnerConnections << connect(
            runner, &pcv::algo::AlgorithmRunner::taskFailed, this,
            [this](quint64 id, const QString& algoId, const pcv::algo::AlgorithmRequest& request,
                   const QString& error) { d->onTaskFailed(id, algoId, request, error); });
        d->runnerConnections << connect(
            runner, &pcv::algo::AlgorithmRunner::taskCanceled, this,
            [this](quint64 id, const QString& algoId) { d->onTaskCanceled(id, algoId); });
        d->runnerConnections << connect(runner, &pcv::algo::AlgorithmRunner::busyChanged, this,
                                        [this](bool busy) {
                                            if (!busy && d->running) {
                                                d->running = false;
                                                d->currentTaskId = 0;
                                                d->currentAlgorithmId.clear();
                                                d->updateTaskUi();
                                            }
                                        });
    }
    d->updateRunEnabled();
}

pcv::algo::AlgorithmRunner* InspectorPanel::runner() const
{
    return d->runner.data();
}

void InspectorPanel::reloadAlgorithms()
{
    d->syncAlgorithms(true);
}

void InspectorPanel::showPropertiesTab()
{
    if (d->tabs) {
        d->tabs->setCurrentIndex(0);
    }
}

void InspectorPanel::showProcessTab()
{
    if (d->tabs) {
        d->syncAlgorithms(false);
        d->tabs->setCurrentIndex(1);
    }
}

void InspectorPanel::selectAlgorithm(const QString& algorithmId)
{
    d->syncAlgorithms(false);
    const pcv::algo::AlgorithmSpec* sp =
        pcv::algo::AlgorithmRegistry::instance().specification(algorithmId);
    if (!sp) {
        return;
    }
    if (d->selectedAlgoId == algorithmId && d->hasSelectedSpec && d->paramFormAlgoId == algorithmId) {
        if (d->tabs) {
            d->tabs->setCurrentIndex(1);
        }
        d->updateAlgoButtonStyles();
        return;
    }
    d->selectedAlgoId = algorithmId;
    d->selectedSpec = *sp;
    d->hasSelectedSpec = true;
    d->updateAlgoButtonStyles();
    d->rebuildParamForm();
    d->refreshProcessInputs();
    d->updateRunEnabled();
    if (d->tabs) {
        d->tabs->setCurrentIndex(1);
    }
}

QString InspectorPanel::selectedAlgorithm() const
{
    return d->selectedAlgoId;
}

void InspectorPanel::refresh()
{
    d->refreshProperties();
    d->refreshProcessInputs();
    d->updateAlgoButtonStyles();
    d->updateRunEnabled();
}

} // namespace pcv::ui
