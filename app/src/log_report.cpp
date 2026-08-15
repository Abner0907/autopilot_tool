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

// Width in layout pixels. QTextDocument multiplies this by the paint
// device's DPI ratio, so one number suits both the screen and the PDF.
constexpr int kChartWidth = 620;

QString findingBlock(const Finding& finding, bool showSection)
{
  QString html;
  html += "<table width=\"100%\" cellpadding=\"4\" cellspacing=\"0\" border=\"0\">";
  html += QString("<tr><td bgcolor=\"%1\" width=\"4\"></td><td bgcolor=\"#f5f6f8\">")
              .arg(severityColour(finding.severity));
  html += QString("<b>%1</b> &nbsp; %2").arg(escape(finding.title)).arg(badge(finding.severity));
  if (showSection && finding.section > 0)
  {
    html += QString(" &nbsp; <font color=\"#78909c\">section %1</font>").arg(finding.section);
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
  html += "<h1 style=\"margin-bottom:2px;\">Flight Log Analysis Report</h1>";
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

  // --- summary of findings -----------------------------------------
  html += "<h2>Summary</h2>";
  if (report.findings.isEmpty())
  {
    html += "<p>No finding was raised: every check that had data to work with passed.</p>";
  }
  else
  {
    for (const Finding& finding : report.findings)
    {
      if (finding.severity == Severity::Warning || finding.severity == Severity::Critical)
      {
        html += findingBlock(finding, /*showSection=*/true);
      }
    }
    bool anySerious = false;
    for (const Finding& finding : report.findings)
    {
      anySerious = anySerious || finding.severity == Severity::Warning || finding.severity == Severity::Critical;
    }
    if (!anySerious)
    {
      html += "<p>No warnings or critical findings.</p>";
    }
  }

  // --- contents ----------------------------------------------------
  html += "<h2>Contents</h2>";
  html += "<table width=\"100%\" cellpadding=\"3\" cellspacing=\"0\" border=\"0\">";
  html += "<tr bgcolor=\"#eceff1\"><td width=\"8%\"><b>#</b></td><td width=\"32%\"><b>Section</b></td>"
          "<td width=\"14%\"><b>Status</b></td><td><b>Summary</b></td></tr>";
  for (const Section& section : report.sections)
  {
    html += QString("<tr><td>%1</td><td>%2</td><td>%3</td><td>%4</td></tr>")
                .arg(section.number)
                .arg(escape(section.title))
                .arg(badge(section.severity))
                .arg(escape(section.summary));
  }
  html += "</table>";

  // --- sections ----------------------------------------------------
  for (const Section& section : report.sections)
  {
    html += QString("<h2 style=\"margin-top:18px;\">%1. %2 &nbsp; %3</h2>")
                .arg(section.number)
                .arg(escape(section.title))
                .arg(badge(section.severity));
    if (!section.summary.isEmpty())
    {
      html += QString("<p>%1</p>").arg(escape(section.summary));
    }
    if (!section.sources.isEmpty())
    {
      html += QString("<p><font color=\"#78909c\">Source: %1</font></p>").arg(escape(section.sources.join(", ")));
    }

    if (!section.metrics.isEmpty())
    {
      html += "<table width=\"100%\" cellpadding=\"3\" cellspacing=\"0\" border=\"0\">";
      html += "<tr bgcolor=\"#eceff1\"><td width=\"40%\"><b>Metric</b></td><td width=\"20%\"><b>Value</b></td>"
              "<td><b>Note</b></td></tr>";
      for (const Metric& metric : section.metrics)
      {
        html += QString("<tr><td>%1</td><td>%2 %3</td><td><font color=\"#607d8b\">%4</font></td></tr>")
                    .arg(escape(metric.name))
                    .arg(escape(metric.value))
                    .arg(escape(metric.unit))
                    .arg(escape(metric.note));
      }
      html += "</table>";
    }

    for (const Finding& finding : section.findings)
    {
      html += findingBlock(finding, /*showSection=*/section.number >= 45);
    }

    for (int i = 0; i < section.charts.size(); ++i)
    {
      html += QString("<p><img src=\"%1\" width=\"%2\"/></p>").arg(chartUrl(section.number, i)).arg(kChartWidth);
    }
  }

  // --- the matrix, generated from what actually ran ------------------
  html += "<h2 style=\"margin-top:20px;\">Appendix: analysis matrix</h2>";
  html += "<p>Every check in this report, in the form it was designed: from the raw data through a derived "
          "metric and a detection rule to a conclusion, with the components each result implicates.</p>";
  html += "<table width=\"100%\" cellpadding=\"3\" cellspacing=\"0\" border=\"0\">";
  // Explicit widths: left to itself the layout gives every column the same
  // share and hyphenates the headers down the middle.
  html += "<tr bgcolor=\"#eceff1\"><td width=\"11%\"><b>Information</b></td><td width=\"18%\"><b>Raw data</b></td>"
          "<td width=\"17%\"><b>Derived metric</b></td><td width=\"15%\"><b>Detection</b></td>"
          "<td width=\"14%\"><b>Related</b></td><td width=\"16%\"><b>Conclusion</b></td>"
          "<td width=\"9%\"><b>Outcome</b></td></tr>";
  for (const Section& section : report.sections)
  {
    for (const MatrixRow& row : section.matrix)
    {
      html += QString("<tr><td>%1</td><td>%2</td><td>%3</td><td>%4</td><td>%5</td><td>%6</td><td>%7</td></tr>")
                  .arg(escape(row.information))
                  .arg(escape(row.rawData))
                  .arg(escape(row.derivedMetric))
                  .arg(escape(row.detection))
                  .arg(escape(row.related))
                  .arg(escape(row.conclusion))
                  .arg(badge(row.outcome));
    }
  }
  html += "</table>";

  html += "<p style=\"margin-top:16px; color:#90a4ae;\">Generated by Autopilot Tools. Thresholds are general "
          "guidance, not airframe-specific limits: read the evidence, not just the verdict.</p>";
  html += "</body></html>";
  return html;
}

void fillDocument(QTextDocument& document, const Report& report)
{
  document.clear();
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

  const auto severityRun = [](Severity severity) {
    DocxWriter::Run run;
    run.text = severityName(severity);
    run.bold = true;
    run.colour = severityColour(severity).mid(1).toUpper();  // "#c0392b" -> "C0392B"
    return run;
  };

  // --- cover ---------------------------------------------------------
  docx.addHeading("Flight Log Analysis Report", 0);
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
  cover.append(DocxWriter::Row{ { "Overall", true, QString(), "ECEFF1" },
                                { severityName(report.overall), true, severityColour(report.overall).mid(1).toUpper() } });
  cover.append(DocxWriter::Row{ { "Sections", true, QString(), "ECEFF1" },
                                { QString("%1 critical, %2 warning, %3 ok, %4 without data")
                                      .arg(report.criticalCount)
                                      .arg(report.warningCount)
                                      .arg(report.okCount)
                                      .arg(report.noDataCount) } });
  docx.addTable(cover, { 28, 72}, /*headerRow=*/false);

  // --- summary -------------------------------------------------------
  docx.addHeading("Summary", 1);
  bool anySerious = false;
  for (const Finding& finding : report.findings)
  {
    if (finding.severity != Severity::Warning && finding.severity != Severity::Critical)
    {
      continue;
    }
    anySerious = true;

    DocxWriter::Run title;
    title.text = finding.title + "   ";
    title.bold = true;
    DocxWriter::Run section;
    section.text = QString("   section %1").arg(finding.section);
    section.colour = "78909C";
    docx.addParagraph({ title, severityRun(finding.severity), section }, DocxWriter::Align::Left, "F5F6F8");
    docx.addParagraph({ { finding.detail } }, DocxWriter::Align::Left, "F5F6F8");
    if (!finding.evidence.isEmpty())
    {
      docx.addParagraph({ { "Evidence: ", false, true, "546E7A", 18 }, { finding.evidence, false, false, "546E7A", 18 } },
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
  }
  if (!anySerious)
  {
    docx.addParagraph("No warnings or critical findings.");
  }

  // --- contents ------------------------------------------------------
  docx.addHeading("Contents", 1);
  QVector<DocxWriter::Row> contents;
  contents.append(DocxWriter::Row{ { "#" }, { "Section" }, { "Status" }, { "Summary" } });
  for (const Section& section : report.sections)
  {
    contents.append(DocxWriter::Row{ { QString::number(section.number) },
                                      { section.title },
                                      { severityName(section.severity), true,
                                        severityColour(section.severity).mid(1).toUpper() },
                                      { section.summary } });
  }
  docx.addTable(contents, { 6, 26, 14, 54 });

  // --- sections ------------------------------------------------------
  for (const Section& section : report.sections)
  {
    DocxWriter::Run heading;
    heading.text = QString("%1. %2   ").arg(section.number).arg(section.title);
    heading.bold = true;
    heading.halfPoints = 24;
    heading.colour = "1F3864";
    DocxWriter::Run status = severityRun(section.severity);
    status.halfPoints = 20;
    docx.addHeadingRuns({ heading, status }, 2);

    if (!section.summary.isEmpty())
    {
      docx.addParagraph(section.summary);
    }
    if (!section.sources.isEmpty())
    {
      docx.addParagraph("Source: " + section.sources.join(", "), 18, "78909C");
    }

    if (!section.metrics.isEmpty())
    {
      QVector<DocxWriter::Row> table;
      table.append(DocxWriter::Row{ { "Metric" }, { "Value" }, { "Note" } });
      for (const Metric& metric : section.metrics)
      {
        table.append(DocxWriter::Row{ { metric.name },
                                      { (metric.value + " " + metric.unit).trimmed() },
                                      { metric.note, false, "607D8B" } });
      }
      docx.addTable(table, { 40, 20, 40 });
    }

    for (const Finding& finding : section.findings)
    {
      DocxWriter::Run title;
      title.text = finding.title + "   ";
      title.bold = true;
      docx.addParagraph({ title, severityRun(finding.severity) }, DocxWriter::Align::Left, "F5F6F8");
      docx.addParagraph({ { finding.detail } }, DocxWriter::Align::Left, "F5F6F8");
      if (!finding.evidence.isEmpty())
      {
        docx.addParagraph({ { "Evidence: ", false, true, "546E7A", 18 },
                            { finding.evidence, false, false, "546E7A", 18 } },
                          DocxWriter::Align::Left, "F5F6F8");
      }
      if (!finding.recommendation.isEmpty())
      {
        docx.addParagraph({ { "Recommendation: ", false, true, "546E7A", 18 },
                            { finding.recommendation, false, false, "546E7A", 18 } },
                          DocxWriter::Align::Left, "F5F6F8");
      }
      docx.addSpacer();
    }

    for (const Chart& chart : section.charts)
    {
      docx.addImage(renderChart(chart), 6.0);
    }
  }

  // --- matrix appendix -------------------------------------------------
  docx.addHeading("Appendix: analysis matrix", 1);
  docx.addParagraph("Every check in this report, in the form it was designed: from the raw data through a derived "
                    "metric and a detection rule to a conclusion, with the components each result implicates.");
  QVector<DocxWriter::Row> matrix;
  matrix.append(DocxWriter::Row{ { "Information" },
                                  { "Raw data" },
                                  { "Derived metric" },
                                  { "Detection" },
                                  { "Related" },
                                  { "Conclusion" },
                                  { "Outcome" } });
  for (const Section& section : report.sections)
  {
    for (const MatrixRow& row : section.matrix)
    {
      matrix.append(DocxWriter::Row{ { row.information },
                                      { row.rawData },
                                      { row.derivedMetric },
                                      { row.detection },
                                      { row.related },
                                      { row.conclusion },
                                      { severityName(row.outcome), true,
                                        severityColour(row.outcome).mid(1).toUpper() } });
    }
  }
  docx.addTable(matrix, { 11, 18, 17, 15, 14, 16, 9 });

  docx.addParagraph("Generated by Autopilot Tools. Thresholds are general guidance, not airframe-specific limits: "
                    "read the evidence, not just the verdict.",
                    18, "90A4AE");

  return docx.save(path, error);
}
}  // namespace loganalysis
