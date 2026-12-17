#include "src/dialogs/csvmappingdialog.h"

#include "pcv/io/cloud_io.h"

#include <QCheckBox>
#include <QComboBox>
#include <QLabel>
#include <QtTest/QtTest>

using namespace pcv::ui;

class CsvMappingDialogTest : public QObject {
    Q_OBJECT
private slots:
    void inferMappingByHeaderNames();
    void inferMappingFallsBackToFirstThreeColumns();
    void dialogDefaultMapping();
    void dialogRejectsDuplicateCoordinates();
    void dialogAcceptsValidMapping();
};

void CsvMappingDialogTest::inferMappingByHeaderNames()
{
    pcv::io::CsvPreview preview;
    preview.delimiter = QStringLiteral(",");
    preview.hasHeader = true;
    preview.sampleRowCount = 5;
    preview.columns = {QStringLiteral("x"), QStringLiteral("y"), QStringLiteral("z"), QStringLiteral("r"),
                       QStringLiteral("g"), QStringLiteral("b"), QStringLiteral("intensity"),
                       QStringLiteral("classification")};
    const pcv::io::CsvColumnMapping m = CsvMappingDialog::inferMapping(preview);
    QCOMPARE(m.delimiter, QStringLiteral(","));
    QCOMPARE(m.hasHeader, true);
    QCOMPARE(m.xColumn, 0);
    QCOMPARE(m.yColumn, 1);
    QCOMPARE(m.zColumn, 2);
    QCOMPARE(m.redColumn, 3);
    QCOMPARE(m.greenColumn, 4);
    QCOMPARE(m.blueColumn, 5);
    QCOMPARE(m.intensityColumn, 6);
    QCOMPARE(m.classificationColumn, 7);
}

void CsvMappingDialogTest::inferMappingFallsBackToFirstThreeColumns()
{
    pcv::io::CsvPreview preview;
    preview.delimiter = QStringLiteral(";");
    preview.hasHeader = false;
    preview.columns = {QStringLiteral("列 1"), QStringLiteral("列 2"), QStringLiteral("列 3"),
                       QStringLiteral("列 4")};
    const pcv::io::CsvColumnMapping m = CsvMappingDialog::inferMapping(preview);
    QCOMPARE(m.xColumn, 0);
    QCOMPARE(m.yColumn, 1);
    QCOMPARE(m.zColumn, 2);
    QCOMPARE(m.redColumn, -1);
    QCOMPARE(m.intensityColumn, -1);

    // Columns in shuffled order should still be inferred by header name.
    pcv::io::CsvPreview reordered;
    reordered.hasHeader = true;
    reordered.columns = {QStringLiteral("red"), QStringLiteral("green"), QStringLiteral("blue"),
                         QStringLiteral("z"), QStringLiteral("y"), QStringLiteral("x"),
                         QStringLiteral("class")};
    const pcv::io::CsvColumnMapping m2 = CsvMappingDialog::inferMapping(reordered);
    QCOMPARE(m2.redColumn, 0);
    QCOMPARE(m2.greenColumn, 1);
    QCOMPARE(m2.blueColumn, 2);
    QCOMPARE(m2.zColumn, 3);
    QCOMPARE(m2.yColumn, 4);
    QCOMPARE(m2.xColumn, 5);
    QCOMPARE(m2.classificationColumn, 6);
}

void CsvMappingDialogTest::dialogDefaultMapping()
{
    pcv::io::CsvPreview preview;
    preview.delimiter = QStringLiteral("\t");
    preview.hasHeader = true;
    preview.sampleRowCount = 3;
    preview.columns = {QStringLiteral("x"), QStringLiteral("y"), QStringLiteral("z"),
                       QStringLiteral("intensity")};
    CsvMappingDialog dialog(preview);
    const pcv::io::CsvColumnMapping m = dialog.mapping();
    QCOMPARE(m.delimiter, QStringLiteral("\t"));
    QCOMPARE(m.hasHeader, true);
    QCOMPARE(m.xColumn, 0);
    QCOMPARE(m.yColumn, 1);
    QCOMPARE(m.zColumn, 2);
    QCOMPARE(m.intensityColumn, 3);
    QVERIFY(dialog.findChild<QComboBox*>(QStringLiteral("delimiterCombo")) != nullptr);
    QVERIFY(dialog.findChild<QCheckBox*>(QStringLiteral("headerCheck")) != nullptr);
    QVERIFY(dialog.findChild<QComboBox*>(QStringLiteral("classificationCombo")) != nullptr);
}

void CsvMappingDialogTest::dialogRejectsDuplicateCoordinates()
{
    pcv::io::CsvPreview preview;
    preview.delimiter = QStringLiteral(",");
    preview.hasHeader = true;
    preview.columns = {QStringLiteral("x"), QStringLiteral("y"), QStringLiteral("z")};
    CsvMappingDialog dialog(preview);
    auto* xCombo = dialog.findChild<QComboBox*>(QStringLiteral("xCombo"));
    auto* yCombo = dialog.findChild<QComboBox*>(QStringLiteral("yCombo"));
    QVERIFY(xCombo);
    QVERIFY(yCombo);
    yCombo->setCurrentIndex(yCombo->findData(0)); // duplicate X
    dialog.accept();
    QVERIFY(dialog.result() != QDialog::Accepted);
    auto* errorLabel = dialog.findChild<QLabel*>(QStringLiteral("errorLabel"));
    QVERIFY(errorLabel);
    QVERIFY(!errorLabel->text().isEmpty());
}

void CsvMappingDialogTest::dialogAcceptsValidMapping()
{
    pcv::io::CsvPreview preview;
    preview.delimiter = QStringLiteral(",");
    preview.hasHeader = true;
    preview.columns = {QStringLiteral("a"), QStringLiteral("b"), QStringLiteral("c"), QStringLiteral("i")};
    CsvMappingDialog dialog(preview);
    auto* xCombo = dialog.findChild<QComboBox*>(QStringLiteral("xCombo"));
    auto* zCombo = dialog.findChild<QComboBox*>(QStringLiteral("zCombo"));
    auto* intensityCombo = dialog.findChild<QComboBox*>(QStringLiteral("intensityCombo"));
    QVERIFY(xCombo && zCombo && intensityCombo);
    xCombo->setCurrentIndex(xCombo->findData(2));
    zCombo->setCurrentIndex(zCombo->findData(0));
    intensityCombo->setCurrentIndex(intensityCombo->findData(3));
    dialog.accept();
    QCOMPARE(dialog.result(), static_cast<int>(QDialog::Accepted));
    const pcv::io::CsvColumnMapping m = dialog.mapping();
    QCOMPARE(m.xColumn, 2);
    QCOMPARE(m.zColumn, 0);
    QCOMPARE(m.intensityColumn, 3);
}

QTEST_MAIN(CsvMappingDialogTest)
#include "test_csvmappingdialog.moc"
