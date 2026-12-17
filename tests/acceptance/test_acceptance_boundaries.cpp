// Independent acceptance tests for module boundaries and dependency hygiene.
#include "pcv/algorithms/algorithm.h"
#include "pcv/algorithms/registry.h"
#include "pcv/algorithms/runner.h"
#include "pcv/core/document.h"
#include "pcv/core/layer.h"
#include "pcv/core/point_cloud.h"
#include "pcv/core/types.h"
#include "pcv/io/cloud_io.h"
#include "pcv/platform/app_settings.h"
#include "pcv/platform/logging.h"
#include "pcv/platform/theme.h"
#include "pcv/render/viewport_widget.h"

#include <QDir>
#include <QDirIterator>
#include <QFile>
#include <QRegularExpression>
#include <QtTest>

using namespace pcv;

namespace {

QString sourceRoot()
{
    QString root = qEnvironmentVariable("PCV_SOURCE_DIR");
    if (!root.isEmpty() && QDir(root).exists())
        return root;
    root = QDir::currentPath();
    QDir d(root);
    for (int i = 0; i < 4; ++i) {
        if (d.exists("include/pcv") && d.exists("src"))
            return d.absolutePath();
        if (!d.cdUp())
            break;
    }
    return root;
}

QStringList includeTargets(const QString& filePath, QStringList* outRaw = nullptr)
{
    QFile f(filePath);
    if (!f.open(QIODevice::ReadOnly | QIODevice::Text))
        return {};
    QStringList targets;
    const QRegularExpression re(QStringLiteral("^\\s*#\\s*include\\s*[<\"]([^>\"]+)[>\"]"));
    while (!f.atEnd()) {
        const QString line = QString::fromUtf8(f.readLine());
        const auto m = re.match(line);
        if (m.hasMatch()) {
            targets << m.captured(1);
            if (outRaw)
                *outRaw << line.trimmed();
        }
    }
    return targets;
}

bool isThirdPartyImplHeader(const QString& target)
{
    static const QRegularExpression re(
        QStringLiteral("(^|/)(vtk[^/]*|VTK|pcl|PCL|Eigen|eigen3)(/|$)"));
    return re.match(target).hasMatch();
}

bool isQtWidgetHeader(const QString& target)
{
    static const QStringList widgets = {
        "QWidget", "QMainWindow", "QDialog", "QLabel", "QPushButton", "QComboBox",
        "QSpinBox", "QDoubleSpinBox", "QSplitter", "QToolBar", "QStatusBar", "QMenu",
        "QAction", "QListWidget", "QTreeWidget", "QTableWidget", "QTabWidget", "QSlider",
        "QCheckBox", "QLineEdit", "QLayout", "QVBoxLayout", "QHBoxLayout", "QGridLayout",
        "QApplication", "QColorDialog", "QFileDialog", "QMessageBox", "QProgressDialog",
        "QPainter", "QToolButton", "QFrame", "QScrollArea", "QHeaderView", "QAbstractItemView",
    };
    for (const QString& w : widgets) {
        if (target == w || target.startsWith(w + "/") || target.startsWith(w + "."))
            return true;
    }
    return false;
}

QStringList cppFilesRecursive(const QString& dir)
{
    QStringList out;
    QDirIterator it(dir, {"*.cpp", "*.h", "*.hpp"}, QDir::Files, QDirIterator::Subdirectories);
    while (it.hasNext())
        out << it.next();
    return out;
}

} // namespace

class TestAcceptanceBoundaries : public QObject {
    Q_OBJECT

private slots:
    void publicHeadersAreIndependent()
    {
        const QString root = sourceRoot();
        const QDir includeDir(root + "/include/pcv");
        QVERIFY2(includeDir.exists(), qPrintable("include/pcv not found under " + root));
        int headerCount = 0;
        QDirIterator it(includeDir.absolutePath(), {"*.h", "*.hpp"}, QDir::Files,
                        QDirIterator::Subdirectories);
        while (it.hasNext()) {
            const QString path = it.next();
            ++headerCount;
            const QString rel = includeDir.relativeFilePath(path);
            const QStringList targets = includeTargets(path);
            for (const QString& t : targets) {
                QVERIFY2(!isThirdPartyImplHeader(t),
                         qPrintable(QString("public header %1 leaks implementation include %2")
                                        .arg(rel, t)));
            }
            const bool isRenderHeader = rel.startsWith("render/");
            if (!isRenderHeader) {
                for (const QString& t : targets) {
                    QVERIFY2(!isQtWidgetHeader(t),
                             qPrintable(QString("non-GUI public header %1 includes Qt Widgets %2")
                                            .arg(rel, t)));
                }
            }
            // Core/io/algorithms/registration public headers may only need QtCore/QtGui
            // (QUndoStack/QColor/QImage are allowed); no QWidget/QObject UI dependencies.
            if (rel.startsWith("core/") || rel.startsWith("io/") ||
                rel.startsWith("algorithms/")) {
                for (const QString& t : targets) {
                    QVERIFY2(!t.startsWith("QtWidgets") && !t.startsWith("QtGui/QWidget") &&
                                 !t.startsWith("QWidget"),
                             qPrintable(QString("algorithm/data header %1 includes %2")
                                            .arg(rel, t)));
                }
            }
        }
        QVERIFY2(headerCount >= 10, "expected public contract headers under include/pcv");
    }

    void modulesDoNotIncludeForbiddenLibraries()
    {
        const QString root = sourceRoot();
        // Data / algorithm / io layers must not pull VTK/PCL/Eigen directly.
        for (const QString& sub : {QString("src/core"), QString("src/io"),
                                   QString("src/platform")}) {
            const QDir dir(root + "/" + sub);
            QVERIFY2(dir.exists(), qPrintable(sub + " missing"));
            for (const QString& file : cppFilesRecursive(dir.absolutePath())) {
                for (const QString& t : includeTargets(file)) {
                    QVERIFY2(!isThirdPartyImplHeader(t),
                             qPrintable(QString("%1 must not include %2")
                                            .arg(QDir(root).relativeFilePath(file), t)));
                }
            }
        }
        // UI layer must not depend on VTK/PCL/Eigen or backend private headers.
        int uiFiles = 0;
        for (const QString& sub : {QString("src/app"), QString("src/panels"),
                                   QString("src/widgets"), QString("src/dialogs")}) {
            const QDir dir(root + "/" + sub);
            if (!dir.exists())
                continue;
            for (const QString& file : cppFilesRecursive(dir.absolutePath())) {
                ++uiFiles;
                for (const QString& raw : includeTargets(file)) {
                    QVERIFY2(!isThirdPartyImplHeader(raw),
                             qPrintable(QString("UI file %1 must not include %2")
                                            .arg(QDir(root).relativeFilePath(file), raw)));
                    QVERIFY2(!raw.contains("..") && !raw.endsWith("_p.h") &&
                                 !raw.endsWith("_internal.h") &&
                                 !raw.contains("src/render/") &&
                                 !raw.contains("src/algorithms/"),
                             qPrintable(QString("UI file %1 includes backend private header %2")
                                            .arg(QDir(root).relativeFilePath(file), raw)));
                }
            }
        }
        QVERIFY2(uiFiles > 0, "no UI source files found");
    }

    void contractHeadersCompileTogether()
    {
        // Reaching this test means every public header compiled in one translation unit
        // without VTK/PCL include paths while linking all modules.
        QVERIFY(true);
    }
};

QTEST_GUILESS_MAIN(TestAcceptanceBoundaries)
#include "test_acceptance_boundaries.moc"
