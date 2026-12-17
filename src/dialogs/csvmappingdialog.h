#pragma once

#include "pcv/io/cloud_io.h"

#include <QDialog>
#include <memory>

namespace pcv::ui {

/**
 * Dialog shown before loading CSV/XYZ/TXT files. Displays detected delimiter/header and lets
 * the user map columns to coordinates and optional attributes, with automatic inference.
 */
class CsvMappingDialog : public QDialog {
    Q_OBJECT
public:
    explicit CsvMappingDialog(const pcv::io::CsvPreview& preview, QWidget* parent = nullptr);
    ~CsvMappingDialog() override;

    /** Current mapping derived from the dialog controls. */
    pcv::io::CsvColumnMapping mapping() const;

    /** Validates X/Y/Z selection; refuses to accept when required columns are missing/duplicated. */
    void accept() override;

    /** Automatic column inference shared with tests. */
    static pcv::io::CsvColumnMapping inferMapping(const pcv::io::CsvPreview& preview);

private:
    struct Private;
    std::unique_ptr<Private> d;
};

} // namespace pcv::ui
