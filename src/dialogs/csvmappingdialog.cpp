#include "csvmappingdialog.h"

#include "src/widgets/uihelpers.h"

#include <QCheckBox>
#include <QComboBox>
#include <QDialogButtonBox>
#include <QFormLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QPushButton>
#include <QVBoxLayout>

namespace pcv::ui {

namespace {

bool matchesName(const QString& column, const QStringList& candidates)
{
    const QString lower = column.trimmed().toLower();
    for (const QString& cand : candidates) {
        if (lower == cand) {
            return true;
        }
    }
    return false;
}

int findColumn(const QStringList& columns, const QStringList& candidates, const QList<int>& exclude = {})
{
    for (int i = 0; i < columns.size(); ++i) {
        if (exclude.contains(i)) {
            continue;
        }
        if (matchesName(columns.at(i), candidates)) {
            return i;
        }
    }
    return -1;
}

QComboBox* makeColumnCombo(QWidget* parent, const QString& objectName, const QStringList& columns,
                           bool optional)
{
    auto* combo = new QComboBox(parent);
    combo->setObjectName(objectName);
    combo->addItem(optional ? QObject::tr("（未使用）") : QObject::tr("（请选择）"), -1);
    for (int i = 0; i < columns.size(); ++i) {
        const QString name = columns.at(i).trimmed().isEmpty()
            ? QObject::tr("列 %1").arg(i + 1)
            : columns.at(i);
        combo->addItem(QObject::tr("%1：%2").arg(i + 1).arg(name), i);
    }
    combo->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
    return combo;
}

void selectComboValue(QComboBox* combo, int value)
{
    const int idx = combo->findData(value);
    if (idx >= 0) {
        combo->setCurrentIndex(idx);
    } else if (combo->count() > 0) {
        combo->setCurrentIndex(0);
    }
}

QComboBox* addRow(QFormLayout* form, QWidget* parent, const QString& label, const QString& objectName,
                  const QStringList& columns, bool optional, int value)
{
    auto* combo = makeColumnCombo(parent, objectName, columns, optional);
    selectComboValue(combo, value);
    form->addRow(label, combo);
    return combo;
}

} // namespace

pcv::io::CsvColumnMapping CsvMappingDialog::inferMapping(const pcv::io::CsvPreview& preview)
{
    pcv::io::CsvColumnMapping m;
    m.delimiter = preview.delimiter;
    m.hasHeader = preview.hasHeader;
    const QStringList& cols = preview.columns;
    const int n = cols.size();

    const QList<int> none;
    m.xColumn = findColumn(cols, {QStringLiteral("x"), QStringLiteral("coord_x"), QStringLiteral("x坐标")});
    m.yColumn = findColumn(cols, {QStringLiteral("y"), QStringLiteral("coord_y"), QStringLiteral("y坐标")});
    m.zColumn = findColumn(cols, {QStringLiteral("z"), QStringLiteral("coord_z"), QStringLiteral("z坐标")});

    // Fall back to the first available columns for any unmatched coordinate axis.
    auto pickUnused = [&](const QList<int>& used) {
        for (int i = 0; i < n; ++i) {
            if (!used.contains(i)) {
                return i;
            }
        }
        return -1;
    };
    if (m.xColumn < 0) {
        m.xColumn = pickUnused({m.yColumn, m.zColumn});
    }
    if (m.yColumn < 0) {
        m.yColumn = pickUnused({m.xColumn, m.zColumn});
    }
    if (m.zColumn < 0) {
        m.zColumn = pickUnused({m.xColumn, m.yColumn});
    }

    m.redColumn = findColumn(cols, {QStringLiteral("r"), QStringLiteral("red")}, none);
    m.greenColumn = findColumn(cols, {QStringLiteral("g"), QStringLiteral("green")}, none);
    m.blueColumn = findColumn(cols, {QStringLiteral("b"), QStringLiteral("blue")}, none);
    m.intensityColumn = findColumn(cols, {QStringLiteral("intensity"), QStringLiteral("i")}, none);
    m.classificationColumn = findColumn(
        cols, {QStringLiteral("classification"), QStringLiteral("class"), QStringLiteral("cls"),
               QStringLiteral("label")}, none);
    return m;
}

struct CsvMappingDialog::Private {
    pcv::io::CsvPreview preview;
    QComboBox* delimiterCombo = nullptr;
    QCheckBox* headerCheck = nullptr;
    QComboBox* xCombo = nullptr;
    QComboBox* yCombo = nullptr;
    QComboBox* zCombo = nullptr;
    QComboBox* rCombo = nullptr;
    QComboBox* gCombo = nullptr;
    QComboBox* bCombo = nullptr;
    QComboBox* intensityCombo = nullptr;
    QComboBox* classCombo = nullptr;
    QLabel* errorLabel = nullptr;
    QLabel* summaryLabel = nullptr;

    QString delimiter() const
    {
        return delimiterCombo ? delimiterCombo->currentData().toString() : QStringLiteral(",");
    }
    int columnValue(QComboBox* combo) const
    {
        return combo ? combo->currentData().toInt() : -1;
    }
};

CsvMappingDialog::CsvMappingDialog(const pcv::io::CsvPreview& preview, QWidget* parent)
    : QDialog(parent)
    , d(std::make_unique<Private>())
{
    d->preview = preview;
    setWindowTitle(tr("CSV / 文本列映射"));
    setModal(true);
    setMinimumWidth(440);

    const pcv::io::CsvColumnMapping inferred = inferMapping(preview);

    auto* root = new QVBoxLayout(this);
    root->setContentsMargins(16, 16, 16, 16);
    root->setSpacing(12);

    d->summaryLabel = new QLabel(this);
    d->summaryLabel->setObjectName(QStringLiteral("csvSummaryLabel"));
    d->summaryLabel->setWordWrap(true);
    d->summaryLabel->setProperty("role", QStringLiteral("subtitle"));
    d->summaryLabel->setText(
        tr("检测到 %1 列、%2 行采样数据。请确认分隔符与各字段对应的列。")
            .arg(preview.columns.size())
            .arg(preview.sampleRowCount));
    root->addWidget(d->summaryLabel);

    auto* formatRow = new QHBoxLayout();
    formatRow->setSpacing(12);
    auto* delimLabel = new QLabel(tr("分隔符"), this);
    d->delimiterCombo = new QComboBox(this);
    d->delimiterCombo->setObjectName(QStringLiteral("delimiterCombo"));
    const struct {
        const char* text;
        const char* value;
    } kDelims[] = {
        {QT_TR_NOOP("逗号 (,)"), ","},
        {QT_TR_NOOP("分号 (;)"), ";"},
        {QT_TR_NOOP("制表符"), "\t"},
        {QT_TR_NOOP("空格"), " "},
    };
    for (const auto& entry : kDelims) {
        d->delimiterCombo->addItem(tr(entry.text), QString::fromLatin1(entry.value));
    }
    int delimIndex = d->delimiterCombo->findData(preview.delimiter);
    if (delimIndex < 0 && !preview.delimiter.isEmpty()) {
        d->delimiterCombo->addItem(tr("自定义 (%1)").arg(QString(preview.delimiter).replace("\t", tr("制表符")).replace(" ", tr("空格"))),
                                   preview.delimiter);
        delimIndex = d->delimiterCombo->count() - 1;
    }
    if (delimIndex >= 0) {
        d->delimiterCombo->setCurrentIndex(delimIndex);
    }
    formatRow->addWidget(delimLabel);
    formatRow->addWidget(d->delimiterCombo, 1);

    d->headerCheck = new QCheckBox(tr("首行是表头"), this);
    d->headerCheck->setObjectName(QStringLiteral("headerCheck"));
    d->headerCheck->setChecked(preview.hasHeader);
    formatRow->addWidget(d->headerCheck);
    root->addLayout(formatRow);

    auto* coordGroup = new QGroupBox(tr("坐标列（必填）"), this);
    auto* coordForm = new QFormLayout(coordGroup);
    coordForm->setContentsMargins(12, 14, 12, 12);
    coordForm->setSpacing(8);
    d->xCombo = addRow(coordForm, coordGroup, tr("X 列"), QStringLiteral("xCombo"), preview.columns, false,
                       inferred.xColumn);
    d->yCombo = addRow(coordForm, coordGroup, tr("Y 列"), QStringLiteral("yCombo"), preview.columns, false,
                       inferred.yColumn);
    d->zCombo = addRow(coordForm, coordGroup, tr("Z 列"), QStringLiteral("zCombo"), preview.columns, false,
                       inferred.zColumn);
    root->addWidget(coordGroup);

    auto* attrGroup = new QGroupBox(tr("可选属性列"), this);
    auto* attrForm = new QFormLayout(attrGroup);
    attrForm->setContentsMargins(12, 14, 12, 12);
    attrForm->setSpacing(8);
    d->rCombo = addRow(attrForm, attrGroup, tr("红色 (R)"), QStringLiteral("rCombo"), preview.columns, true,
                       inferred.redColumn);
    d->gCombo = addRow(attrForm, attrGroup, tr("绿色 (G)"), QStringLiteral("gCombo"), preview.columns, true,
                       inferred.greenColumn);
    d->bCombo = addRow(attrForm, attrGroup, tr("蓝色 (B)"), QStringLiteral("bCombo"), preview.columns, true,
                       inferred.blueColumn);
    d->intensityCombo = addRow(attrForm, attrGroup, tr("强度 (Intensity)"),
                               QStringLiteral("intensityCombo"), preview.columns, true,
                               inferred.intensityColumn);
    d->classCombo = addRow(attrForm, attrGroup, tr("分类 (Classification)"),
                           QStringLiteral("classificationCombo"), preview.columns, true,
                           inferred.classificationColumn);
    root->addWidget(attrGroup);

    d->errorLabel = new QLabel(this);
    d->errorLabel->setObjectName(QStringLiteral("errorLabel"));
    d->errorLabel->setProperty("role", QStringLiteral("danger"));
    d->errorLabel->setWordWrap(true);
    d->errorLabel->setVisible(false);
    root->addWidget(d->errorLabel);

    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, this);
    if (QPushButton* ok = buttons->button(QDialogButtonBox::Ok)) {
        ok->setText(tr("确定"));
        ok->setDefault(true);
    }
    if (QPushButton* cancel = buttons->button(QDialogButtonBox::Cancel)) {
        cancel->setText(tr("取消"));
    }
    connect(buttons, &QDialogButtonBox::accepted, this, &CsvMappingDialog::accept);
    connect(buttons, &QDialogButtonBox::rejected, this, &CsvMappingDialog::reject);
    root->addWidget(buttons);

    auto clearError = [this]() {
        if (d->errorLabel->isVisible()) {
            d->errorLabel->clear();
            d->errorLabel->setVisible(false);
        }
    };
    for (QComboBox* combo : {d->delimiterCombo, d->xCombo, d->yCombo, d->zCombo, d->rCombo, d->gCombo,
                             d->bCombo, d->intensityCombo, d->classCombo}) {
        connect(combo, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [clearError](int) { clearError(); });
    }
    connect(d->headerCheck, &QCheckBox::toggled, this, [clearError](bool) { clearError(); });
}

CsvMappingDialog::~CsvMappingDialog() = default;

pcv::io::CsvColumnMapping CsvMappingDialog::mapping() const
{
    pcv::io::CsvColumnMapping m;
    m.delimiter = d->delimiter();
    m.hasHeader = d->headerCheck ? d->headerCheck->isChecked() : d->preview.hasHeader;
    m.xColumn = d->columnValue(d->xCombo);
    m.yColumn = d->columnValue(d->yCombo);
    m.zColumn = d->columnValue(d->zCombo);
    m.redColumn = d->columnValue(d->rCombo);
    m.greenColumn = d->columnValue(d->gCombo);
    m.blueColumn = d->columnValue(d->bCombo);
    m.intensityColumn = d->columnValue(d->intensityCombo);
    m.classificationColumn = d->columnValue(d->classCombo);
    return m;
}

void CsvMappingDialog::accept()
{
    const pcv::io::CsvColumnMapping m = mapping();
    const int columnCount = d->preview.columns.size();
    auto invalidOrMissing = [columnCount](int c) { return c < 0 || (columnCount > 0 && c >= columnCount); };

    QString error;
    if (invalidOrMissing(m.xColumn) || invalidOrMissing(m.yColumn) || invalidOrMissing(m.zColumn)) {
        error = tr("请为 X、Y、Z 分别选择有效的列。");
    } else if (m.xColumn == m.yColumn || m.xColumn == m.zColumn || m.yColumn == m.zColumn) {
        error = tr("X、Y、Z 列不能重复，请重新选择互不相同的列。");
    }
    if (!error.isEmpty()) {
        d->errorLabel->setText(error);
        d->errorLabel->setVisible(true);
        d->xCombo->setFocus();
        return;
    }
    d->errorLabel->setVisible(false);
    QDialog::accept();
}

} // namespace pcv::ui
