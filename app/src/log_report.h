#pragma once

#include <QString>

#include "log_analysis.h"

class QTextDocument;

namespace loganalysis
{
// The report as an HTML document. Charts are referenced as "chart:" URLs,
// which only resolve inside a QTextDocument prepared by fillDocument().
QString reportToHtml(const Report& report);

// Fills `document` with the report and the rendered charts. The same call
// backs the Analysis tab and the PDF, so what you read on screen is
// exactly what you hand over.
void fillDocument(QTextDocument& document, const Report& report);

// Renders the report to `path` as a paginated A4 PDF. Returns false (with
// `error` set) if the file could not be written.
bool writeReportPdf(const Report& report, const QString& path, QString* error);

// Same report as an editable Word document (.docx), with the charts
// embedded, so a reviewer can amend the wording and add their own
// conclusions - sections 51 and 52 exist precisely for that.
bool writeReportDocx(const Report& report, const QString& path, QString* error);
}  // namespace loganalysis
