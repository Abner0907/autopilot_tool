#pragma once

#include <QString>

#include "log_analysis.h"

class QTextDocument;

namespace loganalysis
{
// The report as an HTML document. Charts are referenced as "chart:" URLs,
// which only resolve inside a QTextDocument prepared by fillDocument().
// `chapterPages` fills the contents table's page column; pass an empty
// list (the screen view) to leave it out, or one entry per chapter in
// chapter order. The PDF writer measures them and comes back for a second
// pass - see writeReportPdf().
// Figure widths in layout pixels. The defaults suit the on-screen
// preview; the PDF export passes what its (wider, landscape) page can
// hold. The headline chart is the taller of the two shapes - 3:2 against
// the in-section charts' 2.4:1 - so on a page short enough for its height
// to bind before its width, it gets the narrower number.
struct ChartWidths
{
  int inSection = 620;
  int headline = 620;
};

QString reportToHtml(const Report& report, const QVector<int>& chapterPages = {}, ChartWidths widths = {});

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
