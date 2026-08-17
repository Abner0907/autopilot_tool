#include "log_report.h"

#include <QFileInfo>
#include <QMarginsF>
#include <QPageLayout>
#include <QPageSize>
#include <QPdfWriter>
#include <QTextDocument>
#include <QUrl>

#include "docx_writer.h"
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

// Width in layout pixels. QTextDocument multiplies this by the paint
// device's DPI ratio, so one number suits both the screen and the PDF.
constexpr int kChartWidth = 620;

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

QString reportToHtml(const Report& report)
{
  QString html;
  html += "<html><body style=\"font-family: sans-serif; font-size: 10pt; color: #263238;\">";

  // --- cover -------------------------------------------------------
  html += "<h1 style=\"margin-bottom:2px;\">Flight Data Analysis Report</h1>";
  html += QString("<div style=\"color:#607d8b;\">%1</div>").arg(escape(report.fileName));
  html += "<table width=\"100%\" cellpadding=\"4\" cellspacing=\"0\" border=\"0\">";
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
  html += "<table width=\"100%\" cellpadding=\"3\" cellspacing=\"0\" border=\"0\">";
  html += "<tr bgcolor=\"#eceff1\"><td width=\"6%\"><b>#</b></td><td width=\"34%\"><b>Chapter</b></td>"
          "<td width=\"12%\"><b>Status</b></td><td><b>Summary</b></td></tr>";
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
    html += QString("<tr><td>%1</td><td><b>%2</b></td><td>%3</td><td>%4</td></tr>")
                .arg(chapter.number)
                .arg(escape(chapter.title))
                .arg(chapter.sections.isEmpty() ? QString("-") : badge(chapterSeverity))
                .arg(escape(summary));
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
        html += QString("<p><img src=\"%1\" width=\"%2\"/></p>").arg(headlineChartUrl()).arg(kChartWidth);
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
      html += "<table width=\"100%\" cellpadding=\"3\" cellspacing=\"0\" border=\"0\">";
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
        html += "<table width=\"100%\" cellpadding=\"3\" cellspacing=\"0\" border=\"0\">";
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

      for (const Finding& finding : section->findings)
      {
        html += findingBlock(finding, QString());
      }
      for (int i = 0; i < section->charts.size(); ++i)
      {
        html += QString("<p><img src=\"%1\" width=\"%2\"/></p>").arg(chartUrl(section->number, i)).arg(kChartWidth);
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

bool writeReportPdf(const Report& report, const QString& path, QString* error)
{
  QPdfWriter writer(path);
  writer.setPageSize(QPageSize(QPageSize::A4));
  writer.setTitle("Flight Log Analysis Report");
  writer.setCreator("Autopilot Tools");
#if QT_VERSION >= QT_VERSION_CHECK(5, 15, 0)
  writer.setPageMargins(QMarginsF(14, 14, 14, 14), QPageLayout::Millimeter);
#else
  writer.setMargins({ 14, 14, 14, 14 });
#endif

  QTextDocument document;
  fillDocument(document, report);
  document.print(&writer);

  const QFileInfo info(path);
  if (!info.exists() || info.size() == 0)
  {
    if (error)
    {
      *error = QString("Could not write %1").arg(path);
    }
    return false;
  }
  return true;
}
bool writeReportDocx(const Report& report, const QString& path, QString* error)
{
  DocxWriter docx;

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
        docx.addImage(renderChart(report.headlineChart, QSize(1500, 1000)), 6.0);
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
      for (const Finding& finding : section->findings)
      {
        findingBlocks(finding, QString());
      }
      for (const Chart& chart : section->charts)
      {
        docx.addImage(renderChart(chart), 6.0);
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
