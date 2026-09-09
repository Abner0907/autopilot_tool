#include "log_report.h"

#include <QFileInfo>
#include <QMarginsF>
#include <QPageLayout>
#include <QPageSize>
#include <QPainter>
#include <QPdfWriter>
#include <QAbstractTextDocumentLayout>
#include <QTextBlock>
#include <QTextDocument>
#include <QTextFrame>
#include <QUrl>

#include <algorithm>
#include <memory>

#include "docx_writer.h"
#include "pdf_outline.h"
#include "log_report_charts.h"

namespace loganalysis
{
namespace
{
QString severityColour(Severity severity)
{
  switch (severity)
  {
    case Severity::Critical: return "#c0392b";
    case Severity::Warning: return "#c07a15";
    case Severity::Ok: return "#2e7d32";
    case Severity::Info: return "#37474f";
    case Severity::NoData: return "#9e9e9e";
  }
  return "#37474f";
}

QString escape(const QString& text)
{
  return text.toHtmlEscaped();
}

QString badge(Severity severity)
{
  return QString("<span style=\"color:%1; font-weight:bold;\">%2</span>")
      .arg(severityColour(severity))
      .arg(escape(severityName(severity)));
}

// Charts live as document resources rather than inline data, which the
// rich-text engine does not read.
QString chartUrl(int section, int index)
{
  return QString("chart:%1/%2").arg(section).arg(index);
}

QString headlineChartUrl()
{
  return QString("chart:headline");
}

QString formatClock(double seconds)
{
  const int minutes = static_cast<int>(seconds) / 60;
  return QString("%1:%2").arg(minutes, 2, 10, QChar('0')).arg(seconds - minutes * 60, 4, 'f', 1, QChar('0'));
}

// The report has one hierarchy: chapters, and subsections numbered
// within them. A section's own number stays in the data model (the
// analyzers and the matrix are organised by it) but never reaches the
// page - two numbering schemes side by side read as two contents.
QString subsectionLabel(const Report& report, int sectionNumber)
{
  for (const Chapter& chapter : report.chapters)
  {
    for (int i = 0; i < chapter.sections.size(); ++i)
    {
      if (chapter.sections[i] != sectionNumber)
      {
        continue;
      }
      // A chapter with a single section is that section: the chapter
      // heading already names it, so it gets no number of its own.
      return chapter.sections.size() == 1 ? QString::number(chapter.number)
                                          : QString("%1.%2").arg(chapter.number).arg(i + 1);
    }
  }
  return QString();
}

const Section* findSection(const Report& report, int number)
{
  for (const Section& section : report.sections)
  {
    if (section.number == number)
    {
      return &section;
    }
  }
  return nullptr;
}

QString findingBlock(const Finding& finding, const QString& whereLabel)
{
  QString html;
  html += "<table width=\"100%\" cellpadding=\"4\" cellspacing=\"0\" border=\"0\">";
  html += QString("<tr><td bgcolor=\"%1\" width=\"4\"></td><td bgcolor=\"#f5f6f8\">")
              .arg(severityColour(finding.severity));
  html += QString("<b>%1</b> &nbsp; %2").arg(escape(finding.title)).arg(badge(finding.severity));
  if (!whereLabel.isEmpty())
  {
    html += QString(" &nbsp; <font color=\"#78909c\">see %1</font>").arg(whereLabel);
  }
  html += QString("<br/>%1").arg(escape(finding.detail));
  if (!finding.evidence.isEmpty())
  {
    html += QString("<br/><font color=\"#546e7a\"><i>Evidence:</i> %1</font>").arg(escape(finding.evidence));
  }
  if (!finding.related.isEmpty())
  {
    html +=
        QString("<br/><font color=\"#546e7a\"><i>Related:</i> %1</font>").arg(escape(finding.related.join(", ")));
  }
  if (!finding.recommendation.isEmpty())
  {
    html += QString("<br/><font color=\"#546e7a\"><i>Recommendation:</i> %1</font>")
                .arg(escape(finding.recommendation));
  }
  html += "</td></tr></table>";
  return html;
}
}  // namespace

QString reportToHtml(const Report& report, const QVector<int>& chapterPages, ChartWidths widths)
{
  const bool showPages = !chapterPages.isEmpty();
  QString html;
  html += "<html><body style=\"font-family: sans-serif; font-size: 10pt; color: #263238;\">";

  // --- cover -------------------------------------------------------
  html += "<h1 style=\"margin-bottom:2px;\">Flight Data Analysis Report</h1>";
  html += QString("<div style=\"color:#607d8b;\">%1</div>").arg(escape(report.fileName));
  // Every data table is ruled. Without a grid the eye cannot tell which
  // value belongs to which row once a cell wraps onto a second line.
  html += "<table width=\"100%\" cellpadding=\"4\" cellspacing=\"0\" border=\"1\">";
  const auto coverRow = [&html](const QString& name, const QString& value) {
    if (!value.isEmpty())
    {
      html += QString("<tr><td width=\"28%\" bgcolor=\"#eceff1\"><b>%1</b></td><td>%2</td></tr>")
                  .arg(escape(name))
                  .arg(escape(value));
    }
  };
  coverRow("Generated", report.generated);
  coverRow("Log format", report.logFormat);
  coverRow("Duration", QString::number(report.durationSec, 'f', 1) + " s");
  coverRow("Vehicle", report.vehicle);
  coverRow("Firmware", report.firmware);
  html += QString("<tr><td bgcolor=\"#eceff1\"><b>Overall</b></td><td>%1</td></tr>").arg(badge(report.overall));
  html += QString("<tr><td bgcolor=\"#eceff1\"><b>Sections</b></td><td>%1 critical, %2 warning, %3 ok, %4 without "
                  "data</td></tr>")
              .arg(report.criticalCount)
              .arg(report.warningCount)
              .arg(report.okCount)
              .arg(report.noDataCount);
  html += "</table>";

  // --- contents ----------------------------------------------------
  html += "<h2>Contents</h2>";
  html += "<table width=\"100%\" cellpadding=\"3\" cellspacing=\"0\" border=\"1\">";
  html += showPages ? "<tr bgcolor=\"#eceff1\"><td width=\"6%\"><b>#</b></td><td width=\"32%\"><b>Chapter</b></td>"
                      "<td width=\"11%\"><b>Status</b></td><td width=\"8%\"><b>Page</b></td>"
                      "<td><b>Summary</b></td></tr>"
                    : "<tr bgcolor=\"#eceff1\"><td width=\"6%\"><b>#</b></td><td width=\"34%\"><b>Chapter</b></td>"
                      "<td width=\"12%\"><b>Status</b></td><td><b>Summary</b></td></tr>";
  int chapterIndex = 0;
  for (const Chapter& chapter : report.chapters)
  {
    Severity chapterSeverity = Severity::NoData;
    QString summary;
    for (int number : chapter.sections)
    {
      if (const Section* section = findSection(report, number))
      {
        chapterSeverity = worse(chapterSeverity, section->severity);
        // One-section chapters can show that section's own summary; a
        // chapter of several is summarised by what it contains.
        if (chapter.sections.size() == 1)
        {
          summary = section->summary;
        }
      }
    }
    if (chapter.sections.size() > 1)
    {
      summary = QString("%1 checks").arg(chapter.sections.size());
    }
    if (showPages)
    {
      const int page = chapterPages.value(chapterIndex, 0);
      html += QString("<tr><td>%1</td><td><b>%2</b></td><td>%3</td><td>%4</td><td>%5</td></tr>")
                  .arg(chapter.number)
                  .arg(escape(chapter.title))
                  .arg(chapter.sections.isEmpty() ? QString("-") : badge(chapterSeverity))
                  .arg(page > 0 ? QString::number(page) : QString("-"))
                  .arg(escape(summary));
    }
    else
    {
      html += QString("<tr><td>%1</td><td><b>%2</b></td><td>%3</td><td>%4</td></tr>")
                  .arg(chapter.number)
                  .arg(escape(chapter.title))
                  .arg(chapter.sections.isEmpty() ? QString("-") : badge(chapterSeverity))
                  .arg(escape(summary));
    }
    ++chapterIndex;
  }
  html += "</table>";

  // --- chapters ----------------------------------------------------
  for (const Chapter& chapter : report.chapters)
  {
    html += QString("<h1 style=\"margin-top:22px;\">%1. %2</h1>").arg(chapter.number).arg(escape(chapter.title));

    // 0 Flight Trajectory: the ground track, up front.
    if (chapter.number == 0)
    {
      if (report.hasHeadlineChart)
      {
        html += QString("<p><img src=\"%1\" width=\"%2\"/></p>").arg(headlineChartUrl()).arg(widths.headline);
      }
      else
      {
        html += "<p>This log has no usable GPS track.</p>";
      }
      continue;
    }

    // 1 Executive Summary: the verdict and everything that crossed a limit.
    if (chapter.number == 1)
    {
      html += QString("<p>Overall assessment: %1. %2 sections critical, %3 warning, %4 within limits, %5 without "
                      "data in this log.</p>")
                  .arg(badge(report.overall))
                  .arg(report.criticalCount)
                  .arg(report.warningCount)
                  .arg(report.okCount)
                  .arg(report.noDataCount);
      bool anySerious = false;
      for (const Finding& finding : report.findings)
      {
        if (finding.severity == Severity::Warning || finding.severity == Severity::Critical)
        {
          html += findingBlock(finding, subsectionLabel(report, finding.section));
          anySerious = true;
        }
      }
      if (!anySerious)
      {
        html += "<p>No finding was raised: every check that had data to work with passed.</p>";
      }
      continue;
    }

    // 5 Flight Timeline / 15 Event Timeline: two views of one timeline.
    if (chapter.number == 5 || chapter.number == 15)
    {
      const bool events = chapter.number == 15;
      html += "<table width=\"100%\" cellpadding=\"3\" cellspacing=\"0\" border=\"1\">";
      html += "<tr bgcolor=\"#eceff1\"><td width=\"12%\"><b>Time</b></td><td width=\"34%\"><b>Entry</b></td>"
              "<td width=\"14%\"><b>Severity</b></td><td><b>Detail</b></td></tr>";
      int rows = 0;
      for (const TimelineEntry& entry : report.timeline)
      {
        if (entry.isEvent != events)
        {
          continue;
        }
        html += QString("<tr><td>%1</td><td>%2</td><td>%3</td><td><font color=\"#607d8b\">%4</font></td></tr>")
                    .arg(formatClock(entry.timeSec))
                    .arg(escape(entry.label))
                    .arg(badge(entry.severity))
                    .arg(escape(entry.detail));
        ++rows;
      }
      html += "</table>";
      if (rows == 0)
      {
        html += events ? "<p>No events, errors or messages were logged.</p>"
                        : "<p>Nothing in this log marks out the phases of the flight.</p>";
      }
    }

    // The chapter's own sections.
    for (int i = 0; i < chapter.sections.size(); ++i)
    {
      const Section* section = findSection(report, chapter.sections[i]);
      if (!section)
      {
        continue;
      }
      if (chapter.sections.size() == 1)
      {
        // The chapter heading is this section's heading; only its status
        // needs saying.
        html += QString("<p>Status: %1</p>").arg(badge(section->severity));
      }
      else
      {
        html += QString("<h2 style=\"margin-top:16px;\">%1.%2 %3 &nbsp; %4</h2>")
                    .arg(chapter.number)
                    .arg(i + 1)
                    .arg(escape(section->title))
                    .arg(badge(section->severity));
      }
      if (!section->summary.isEmpty())
      {
        html += QString("<p>%1</p>").arg(escape(section->summary));
      }
      if (!section->sources.isEmpty())
      {
        html += QString("<p><font color=\"#78909c\">Source: %1</font></p>").arg(escape(section->sources.join(", ")));
      }

      if (!section->metrics.isEmpty())
      {
        html += "<table width=\"100%\" cellpadding=\"3\" cellspacing=\"0\" border=\"1\">";
        html += "<tr bgcolor=\"#eceff1\"><td width=\"32%\"><b>Metric</b></td><td width=\"44%\"><b>Value</b></td>"
                "<td><b>Note</b></td></tr>";
        for (const Metric& metric : section->metrics)
        {
          html += QString("<tr><td>%1</td><td>%2 %3</td><td><font color=\"#607d8b\">%4</font></td></tr>")
                      .arg(escape(metric.name))
                      .arg(escape(metric.value))
                      .arg(escape(metric.unit))
                      .arg(escape(metric.note));
        }
        html += "</table>";
      }

      // Verbatim blocks - the boot console output, the perf dumps. In a
      // monospace <pre> because their columns only line up in one.
      for (const TextBlock& block : section->texts)
      {
        html += QString("<p style=\"margin-bottom:2px;\"><b>%1</b>").arg(escape(block.title));
        if (!block.note.isEmpty())
        {
          html += QString(" &nbsp; <font color=\"#78909c\">%1</font>").arg(escape(block.note));
        }
        html += "</p>";
        html += QString("<pre style=\"font-family: monospace; font-size: 8pt; background-color:#f5f6f8;\">%1</pre>")
                    .arg(escape(block.text));
      }

      for (const Finding& finding : section->findings)
      {
        html += findingBlock(finding, QString());
      }
      for (int i = 0; i < section->charts.size(); ++i)
      {
        html += QString("<p><img src=\"%1\" width=\"%2\"/></p>").arg(chartUrl(section->number, i)).arg(widths.inSection);
      }
    }

    // The matrix closes the appendix.
    if (chapter.number == 21)
    {
      html += "<h2 style=\"margin-top:16px;\">Analysis matrix</h2>";
      html += "<p>Every check in this report, in the form it was designed: from the raw data through a derived "
              "metric and a detection rule to a conclusion, with the components each result implicates.</p>";

      // Ruled grid, and a smaller face than the body text: seven columns
      // across a portrait page leaves each one narrower than a word like
      // "Scheduler" at 10 pt, and Qt breaks mid-word rather than
      // overflowing the cell.
      const auto matrixCell = [](const QString& text, const QString& extraStyle = QString()) {
        return QString("<td style=\"font-size:8pt;%1\">%2</td>").arg(extraStyle).arg(escape(text));
      };
      html += "<table width=\"100%\" cellpadding=\"3\" cellspacing=\"0\" border=\"1\">";
      // <thead> sets the table's header row count, so the column titles
      // repeat when the matrix runs onto a second page.
      html += "<thead><tr bgcolor=\"#eceff1\">";
      static const struct
      {
        const char* title;
        int width;
      } kMatrixColumns[] = {
        // Widths are set by the longest single word in each column - the
        // bold headers are the widest words here, and a column narrower
        // than its header gets broken mid-word.
        { "Information", 14 }, { "Raw data", 16 }, { "Derived metric", 16 }, { "Detection", 14 },
        { "Related", 13 },     { "Conclusion", 16 }, { "Outcome", 11 },
      };
      for (const auto& column : kMatrixColumns)
      {
        html += QString("<td width=\"%1%\" style=\"font-size:8pt;\"><b>%2</b></td>")
                    .arg(column.width)
                    .arg(column.title);
      }
      html += "</tr></thead>";
      for (const Section& section : report.sections)
      {
        for (const MatrixRow& row : section.matrix)
        {
          html += "<tr>";
          html += matrixCell(row.information);
          html += matrixCell(row.rawData);
          html += matrixCell(row.derivedMetric);
          html += matrixCell(row.detection);
          html += matrixCell(row.related);
          html += matrixCell(row.conclusion);
          html += QString("<td style=\"font-size:8pt; color:%1;\"><b>%2</b></td>")
                      .arg(severityColour(row.outcome))
                      .arg(escape(severityName(row.outcome)));
          html += "</tr>";
        }
      }
      html += "</table>";
    }
  }

  html += "<p style=\"margin-top:16px; color:#90a4ae;\">Generated by Autopilot Tools. Thresholds are general "
          "guidance, not airframe-specific limits: read the evidence, not just the verdict.</p>";
  html += "</body></html>";
  return html;
}

void fillDocument(QTextDocument& document, const Report& report)
{
  document.clear();
  if (report.hasHeadlineChart)
  {
    // Wider than the in-section charts: it is the opening figure.
    document.addResource(QTextDocument::ImageResource, QUrl(headlineChartUrl()),
                          QVariant(renderChart(report.headlineChart, QSize(1500, 1000))));
  }
  for (const Section& section : report.sections)
  {
    for (int i = 0; i < section.charts.size(); ++i)
    {
      document.addResource(QTextDocument::ImageResource, QUrl(chartUrl(section.number, i)),
                            QVariant(renderChart(section.charts[i])));
    }
  }
  document.setHtml(reportToHtml(report));
}

namespace
{
// Content is inset from the page's printable area by 2 cm, which is what
// QTextDocument::print() does for a document it has to paginate itself.
// Doing the pagination here instead of calling print() is what makes the
// page numbers knowable: page N is exactly floor(y / pageHeight), so the
// contents table and the bookmarks can name pages before they exist.
double contentInset(const QPdfWriter& writer)
{
  return static_cast<int>((2.0 / 2.54) * writer.logicalDpiY());
}

// Where a chapter heading lands once the document is paginated.
struct HeadingPosition
{
  QString title;
  int page = 0;          // 0-based
  double yPixels = 0.0;  // from the top of that page's content, in device pixels
};

QVector<HeadingPosition> measureHeadings(const QTextDocument& document, const QStringList& headings)
{
  QVector<HeadingPosition> found;
  const double pageHeight = document.pageSize().height();
  if (pageHeight <= 0.0)
  {
    return found;
  }
  int next = 0;
  for (QTextBlock block = document.begin(); block.isValid() && next < headings.size(); block = block.next())
  {
    if (block.text().trimmed() != headings[next])
    {
      continue;
    }
    const double top = document.documentLayout()->blockBoundingRect(block).top();
    HeadingPosition position;
    position.title = headings[next];
    position.page = static_cast<int>(top / pageHeight);
    position.yPixels = top - position.page * pageHeight;
    found.append(position);
    ++next;
  }
  return found;
}

void printPaginated(QTextDocument& document, QPdfWriter& writer)
{
  const double inset = contentInset(writer);
  const double pageHeight = document.pageSize().height();
  QPainter painter(&writer);
  for (int page = 0; page < document.pageCount(); ++page)
  {
    if (page > 0)
    {
      writer.newPage();
    }
    painter.save();
    painter.translate(inset, inset - page * pageHeight);
    QAbstractTextDocumentLayout::PaintContext context;
    context.clip = QRectF(0, page * pageHeight, document.pageSize().width(), pageHeight);
    document.documentLayout()->draw(&painter, context);
    painter.restore();
  }
}
}  // namespace

bool writeReportPdf(const Report& report, const QString& path, QString* error)
{
  QVector<HeadingPosition> positions;
  double pageHeightPoints = 0.0;
  double topMarginPoints = 0.0;
  double pixelsPerPoint = 1.0;
  double inset = 0.0;

  // The writer holds the file open until it is destroyed, so it lives in
  // a scope of its own: the outline below appends to the finished file.
  {
    QPdfWriter writer(path);
    writer.setPageSize(QPageSize(QPageSize::A4));
    // Landscape: the report's widest tables (the analysis matrix, seven
    // columns) wrapped every cell over several lines on a portrait page.
    // A turned page fits each row on one line and gives the charts half
    // as much width again.
    writer.setPageOrientation(QPageLayout::Landscape);
    writer.setTitle("Flight Log Analysis Report");
    writer.setCreator("Autopilot Tools");
#if QT_VERSION >= QT_VERSION_CHECK(5, 15, 0)
    writer.setPageMargins(QMarginsF(14, 14, 14, 14), QPageLayout::Millimeter);
#else
    writer.setMargins({ 14, 14, 14, 14 });
#endif

    inset = contentInset(writer);
    const QPageLayout layout = writer.pageLayout();
    pageHeightPoints = layout.fullRectPoints().height();
    topMarginPoints = layout.marginsPoints().top();
    pixelsPerPoint = writer.resolution() / 72.0;

    // The layout has to know the device and the page before the HTML is
    // set: changing either afterwards discards the pagination.
    QTextDocument document;
    document.documentLayout()->setPaintDevice(&writer);
    document.setPageSize(QSizeF(writer.width() - 2 * inset, writer.height() - 2 * inset));
    fillDocument(document, report);

    // Figure widths are given to the rich-text engine in layout pixels at
    // 96 dpi and scaled up by the device's resolution, so the page's own
    // size has to come back down the same way before it can be used as a
    // figure width. 92% of the text column leaves the figures visibly
    // inset rather than running edge to edge.
    const double pixelsAt96Dpi = 96.0 / writer.resolution();
    const double contentWidth = (writer.width() - 2 * inset) * pixelsAt96Dpi;
    const double contentHeight = (writer.height() - 2 * inset) * pixelsAt96Dpi;
    ChartWidths chartWidths;
    chartWidths.inSection = static_cast<int>(contentWidth * 0.92);
    // A landscape page is short enough that the 3:2 headline chart would
    // be taller than the text column if it took the full width - and an
    // image taller than a page is not moved to the next one, it is cut
    // off by the paginator. Cap it on height instead.
    constexpr double kHeadlineAspect = 1000.0 / 1500.0;  // see fillDocument()
    chartWidths.headline =
        static_cast<int>(std::min(contentWidth * 0.92, contentHeight * 0.95 / kHeadlineAspect));

    // The contents can only carry page numbers once the document has been
    // laid out, and filling them in can move what comes after. So:
    // measure, rewrite, measure again, until the numbers stop changing.
    // The column is there from the first pass (as "-") so that filling it
    // cannot change the table's geometry.
    QStringList headings;
    for (const Chapter& chapter : report.chapters)
    {
      headings << QString("%1. %2").arg(chapter.number).arg(chapter.title);
    }
    QVector<int> pages(report.chapters.size(), 0);
    for (int pass = 0; pass < 4; ++pass)
    {
      document.setHtml(reportToHtml(report, pages, chartWidths));
      positions = measureHeadings(document, headings);
      QVector<int> measured(report.chapters.size(), 0);
      for (int i = 0; i < positions.size() && i < measured.size(); ++i)
      {
        measured[i] = positions[i].page + 1;
      }
      if (measured == pages)
      {
        break;
      }
      pages = measured;
    }

    printPaginated(document, writer);
  }

  const QFileInfo info(path);
  if (!info.exists() || info.size() == 0)
  {
    if (error)
    {
      *error = QString("Could not write %1").arg(path);
    }
    return false;
  }

  // Bookmarks, so the report can be navigated from a viewer's sidebar
  // rather than only by page number. Qt cannot write them, so they are
  // appended to the finished file - see pdf_outline.h.
  QVector<PdfOutlineEntry> outline;
  for (const HeadingPosition& position : positions)
  {
    PdfOutlineEntry entry;
    entry.title = position.title;
    entry.page = position.page;
    // Device pixels run down from the top of the content area; PDF points
    // run up from the bottom of the whole page.
    entry.yPoints = pageHeightPoints - topMarginPoints - (inset + position.yPixels) / pixelsPerPoint;
    outline.append(entry);
  }
  // A report without bookmarks is still a report, so a failure here is
  // reported through `error` but does not fail the export.
  QString outlineError;
  if (!addPdfOutline(path, outline, &outlineError) && error)
  {
    *error = outlineError;
  }
  return true;
}

bool writeReportDocx(const Report& report, const QString& path, QString* error)
{
  DocxWriter docx;
  // Landscape, for the same reason as the PDF: the wide tables fit a row
  // per line instead of wrapping every cell. Set before any content -
  // table columns are sized against the text width as they are added.
  docx.setLandscape(true);

  // Figures span most of the text column, whatever the orientation makes
  // that. The headline chart is 3:2, so on a landscape page it is capped
  // on height instead: A4 landscape leaves about 6.5 in of text height
  // once the 2 cm margins are taken off.
  const double imageWidth = docx.contentWidthInches() * 0.9;
  const double headlineWidth = std::min(imageWidth, 6.2 / (1000.0 / 1500.0));

  const auto severityRun = [](Severity severity, int halfPoints = 20) {
    DocxWriter::Run run;
    run.text = severityName(severity);
    run.bold = true;
    run.colour = severityColour(severity).mid(1).toUpper();  // "#c0392b" -> "C0392B"
    run.halfPoints = halfPoints;
    return run;
  };
  const auto severityCell = [](Severity severity, int halfPoints = 18) {
    return DocxWriter::Cell{ severityName(severity), true, severityColour(severity).mid(1).toUpper(), QString(),
                              halfPoints };
  };

  const auto findingBlocks = [&docx, &severityRun](const Finding& finding, const QString& whereLabel) {
    DocxWriter::Run title;
    title.text = finding.title + "   ";
    title.bold = true;
    QVector<DocxWriter::Run> heading{ title, severityRun(finding.severity) };
    if (!whereLabel.isEmpty())
    {
      DocxWriter::Run where;
      where.text = QString("   see %1").arg(whereLabel);
      where.colour = "78909C";
      heading.append(where);
    }
    docx.addParagraph(heading, DocxWriter::Align::Left, "F5F6F8");
    docx.addParagraph({ { finding.detail } }, DocxWriter::Align::Left, "F5F6F8");
    if (!finding.evidence.isEmpty())
    {
      docx.addParagraph(
          { { "Evidence: ", false, true, "546E7A", 18 }, { finding.evidence, false, false, "546E7A", 18 } },
          DocxWriter::Align::Left, "F5F6F8");
    }
    if (!finding.related.isEmpty())
    {
      docx.addParagraph(
          { { "Related: ", false, true, "546E7A", 18 }, { finding.related.join(", "), false, false, "546E7A", 18 } },
          DocxWriter::Align::Left, "F5F6F8");
    }
    if (!finding.recommendation.isEmpty())
    {
      docx.addParagraph({ { "Recommendation: ", false, true, "546E7A", 18 },
                          { finding.recommendation, false, false, "546E7A", 18 } },
                        DocxWriter::Align::Left, "F5F6F8");
    }
    docx.addSpacer();
  };

  // --- cover ---------------------------------------------------------
  docx.addHeading("Flight Data Analysis Report", 0);
  docx.addParagraph(report.fileName, 20, "607D8B");

  QVector<DocxWriter::Row> cover;
  const auto coverRow = [&cover](const QString& name, const QString& value) {
    if (!value.isEmpty())
    {
      cover.append(DocxWriter::Row{ { name, true, QString(), "ECEFF1" }, { value } });
    }
  };
  coverRow("Generated", report.generated);
  coverRow("Log format", report.logFormat);
  coverRow("Duration", QString::number(report.durationSec, 'f', 1) + " s");
  coverRow("Vehicle", report.vehicle);
  coverRow("Firmware", report.firmware);
  cover.append(DocxWriter::Row{ { "Overall", true, QString(), "ECEFF1" }, severityCell(report.overall) });
  cover.append(DocxWriter::Row{ { "Sections", true, QString(), "ECEFF1" },
                                { QString("%1 critical, %2 warning, %3 ok, %4 without data")
                                      .arg(report.criticalCount)
                                      .arg(report.warningCount)
                                      .arg(report.okCount)
                                      .arg(report.noDataCount) } });
  docx.addTable(cover, { 28, 72 }, /*headerRow=*/false);

  // --- contents ------------------------------------------------------
  docx.addHeading("Contents", 1);
  QVector<DocxWriter::Row> contents;
  contents.append(DocxWriter::Row{ { "#" }, { "Chapter" }, { "Status" }, { "Summary" } });
  for (const Chapter& chapter : report.chapters)
  {
    Severity chapterSeverity = Severity::NoData;
    QString summary;
    for (int number : chapter.sections)
    {
      if (const Section* section = findSection(report, number))
      {
        chapterSeverity = worse(chapterSeverity, section->severity);
        if (chapter.sections.size() == 1)
        {
          summary = section->summary;
        }
      }
    }
    if (chapter.sections.size() > 1)
    {
      summary = QString("%1 checks").arg(chapter.sections.size());
    }
    contents.append(DocxWriter::Row{ { QString::number(chapter.number) },
                                      { chapter.title, true },
                                      chapter.sections.isEmpty() ? DocxWriter::Cell{ "-" }
                                                                  : severityCell(chapterSeverity),
                                      { summary } });
  }
  docx.addTable(contents, { 6, 34, 12, 48 });

  // --- chapters ------------------------------------------------------
  for (const Chapter& chapter : report.chapters)
  {
    docx.addHeading(QString("%1. %2").arg(chapter.number).arg(chapter.title), 1);

    if (chapter.number == 0)
    {
      if (report.hasHeadlineChart)
      {
        docx.addImage(renderChart(report.headlineChart, QSize(1500, 1000)), headlineWidth);
      }
      else
      {
        docx.addParagraph("This log has no usable GPS track.");
      }
      continue;
    }

    if (chapter.number == 1)
    {
      docx.addParagraph(QString("Overall assessment: %1. %2 sections critical, %3 warning, %4 within limits, "
                                "%5 without data in this log.")
                            .arg(severityName(report.overall))
                            .arg(report.criticalCount)
                            .arg(report.warningCount)
                            .arg(report.okCount)
                            .arg(report.noDataCount));
      bool anySerious = false;
      for (const Finding& finding : report.findings)
      {
        if (finding.severity == Severity::Warning || finding.severity == Severity::Critical)
        {
          findingBlocks(finding, subsectionLabel(report, finding.section));
          anySerious = true;
        }
      }
      if (!anySerious)
      {
        docx.addParagraph("No finding was raised: every check that had data to work with passed.");
      }
      continue;
    }

    if (chapter.number == 5 || chapter.number == 15)
    {
      const bool events = chapter.number == 15;
      QVector<DocxWriter::Row> rows;
      rows.append(DocxWriter::Row{ { "Time" }, { "Entry" }, { "Severity" }, { "Detail" } });
      for (const TimelineEntry& entry : report.timeline)
      {
        if (entry.isEvent != events)
        {
          continue;
        }
        rows.append(DocxWriter::Row{ { formatClock(entry.timeSec) },
                                      { entry.label },
                                      severityCell(entry.severity),
                                      { entry.detail, false, "607D8B" } });
      }
      if (rows.size() > 1)
      {
        docx.addTable(rows, { 12, 34, 14, 40 });
      }
      else
      {
        docx.addParagraph(events ? "No events, errors or messages were logged."
                                  : "Nothing in this log marks out the phases of the flight.");
      }
    }

    for (int i = 0; i < chapter.sections.size(); ++i)
    {
      const Section* section = findSection(report, chapter.sections[i]);
      if (!section)
      {
        continue;
      }

      if (chapter.sections.size() == 1)
      {
        docx.addParagraph({ { "Status: " }, severityRun(section->severity) });
      }
      else
      {
        DocxWriter::Run heading;
        heading.text = QString("%1.%2 %3   ").arg(chapter.number).arg(i + 1).arg(section->title);
        heading.bold = true;
        heading.halfPoints = 24;
        heading.colour = "1F3864";
        docx.addHeadingRuns({ heading, severityRun(section->severity) }, 2);
      }

      if (!section->summary.isEmpty())
      {
        docx.addParagraph(section->summary);
      }
      if (!section->sources.isEmpty())
      {
        docx.addParagraph("Source: " + section->sources.join(", "), 18, "78909C");
      }
      if (!section->metrics.isEmpty())
      {
        QVector<DocxWriter::Row> table;
        table.append(DocxWriter::Row{ { "Metric" }, { "Value" }, { "Note" } });
        for (const Metric& metric : section->metrics)
        {
          table.append(DocxWriter::Row{ { metric.name },
                                        { (metric.value + " " + metric.unit).trimmed() },
                                        { metric.note, false, "607D8B" } });
        }
        docx.addTable(table, { 32, 44, 24 });
      }
      for (const TextBlock& block : section->texts)
      {
        docx.addParagraph(block.note.isEmpty() ? block.title : block.title + "  -  " + block.note, 20, "455A64");
        // One paragraph per line, so Word keeps the line breaks the
        // dump's alignment depends on.
        for (const QString& line : block.text.split('\n'))
        {
          DocxWriter::Run run;
          run.text = line.isEmpty() ? QString(" ") : line;
          run.monospace = true;
          run.halfPoints = 16;
          docx.addParagraph({ run });
        }
      }
      for (const Finding& finding : section->findings)
      {
        findingBlocks(finding, QString());
      }
      for (const Chart& chart : section->charts)
      {
        docx.addImage(renderChart(chart), imageWidth);
      }
    }

    if (chapter.number == 21)
    {
      docx.addHeading("Analysis matrix", 2);
      docx.addParagraph("Every check in this report, in the form it was designed: from the raw data through a "
                        "derived metric and a detection rule to a conclusion, with the components each result "
                        "implicates.");
      // 8 pt across seven columns, as in the PDF: at the body size the
      // columns are narrower than words like "Scheduler".
      constexpr int kMatrixPoints = 16;
      // Captured explicitly: reading an enclosing constexpr from a
      // captureless lambda is legal (it is not odr-used), but MSVC
      // rejects it - C3493.
      const auto matrixCell = [kMatrixPoints](const QString& text) {
        return DocxWriter::Cell{ text, false, QString(), QString(), kMatrixPoints };
      };
      QVector<DocxWriter::Row> matrix;
      matrix.append(DocxWriter::Row{ { "Information", true, QString(), QString(), kMatrixPoints },
                                      { "Raw data", true, QString(), QString(), kMatrixPoints },
                                      { "Derived metric", true, QString(), QString(), kMatrixPoints },
                                      { "Detection", true, QString(), QString(), kMatrixPoints },
                                      { "Related", true, QString(), QString(), kMatrixPoints },
                                      { "Conclusion", true, QString(), QString(), kMatrixPoints },
                                      { "Outcome", true, QString(), QString(), kMatrixPoints } });
      for (const Section& section : report.sections)
      {
        for (const MatrixRow& row : section.matrix)
        {
          matrix.append(DocxWriter::Row{ matrixCell(row.information),
                                          matrixCell(row.rawData),
                                          matrixCell(row.derivedMetric),
                                          matrixCell(row.detection),
                                          matrixCell(row.related),
                                          matrixCell(row.conclusion),
                                          severityCell(row.outcome, kMatrixPoints) });
        }
      }
      docx.addTable(matrix, { 14, 16, 16, 14, 13, 16, 11 });
    }
  }

  docx.addParagraph("Generated by Autopilot Tools. Thresholds are general guidance, not airframe-specific limits: "
                    "read the evidence, not just the verdict.",
                    18, "90A4AE");

  return docx.save(path, error);
}
}  // namespace loganalysis
