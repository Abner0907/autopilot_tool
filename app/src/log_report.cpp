#include "log_report.h"

#include <QFileInfo>
#include <QHash>
#include <QMarginsF>
#include <QPageLayout>
#include <QPageSize>
#include <QPainter>
#include <QPdfWriter>
#include <QAbstractTextDocumentLayout>
#include <QTextBlock>
#include <QTextDocument>
#include <QTextLayout>
#include <QUrl>

#include <algorithm>

#include "docx_writer.h"
#include "pdf_outline.h"
#include "log_report_charts.h"

namespace loganalysis
{
namespace
{
// Each topic has a single reading order across preview, PDF and Word.
// Charts are borrowed from the immutable analysis for the duration of export.
struct Topic
{
  QString title;
  QString lead;
  QVector<AnalysisTable> tables;
  QVector<const Chart*> figures;
  QString note;
  QString extract = {};
};
using Review = QVector<Topic>;

AnalysisTable measurements(const Section& s)
{
  AnalysisTable t{ s.title + "   /   " + severityName(s.severity),
                   { "Measurement", "Value", "Unit", "Context" }, { 30, 24, 10, 36 }, {}, s.sources.join(", ") };
  for (const auto& m : s.metrics) t.rows.append(QStringList{ m.name, m.value, m.unit, m.note });
  return t;
}

Review evidence(const Report& r)
{
  Review pages;
  Topic assessment;
  assessment.title = "Diagnostic review";
  AnalysisTable status{ "Assessment by category", { "Category", "Assessment" }, { 24, 76 }, {}, {} };
  AnalysisTable hypotheses{ "Hypotheses for investigation",
      { "References", "Hypothesis", "Evidence to check" }, { 19, 28, 53 }, {}, {} };
  AnalysisTable matrix{ {}, { "Information", "Raw data", "Derived metric", "Detection rule", "Related systems",
                             "Flag condition", "Outcome" }, { 12, 15, 15, 16, 13, 18, 11 }, {}, {} };
  for (const auto& s : r.sections)
  {
    if (s.number >= 45 && s.number <= 49)
    {
      const QStringList labels{ "Anomalies", "Critical findings", "Diagnostic scope", "Risk review", "Follow-up" };
      status.rows.append(QStringList{ labels[s.number - 45], s.summary });
    }
    if (s.number == 47)
    {
      for (const auto& h : s.findings)
      {
        QStringList ids;
        for (const auto& f : r.findings)
          if (h.related.contains(f.title) && (f.severity == Severity::Warning || f.severity == Severity::Critical))
            ids << f.id;
        hypotheses.rows.append(QStringList{ ids.join(", "), h.title, h.detail });
      }
    }
    for (const auto& m : s.matrix)
      matrix.rows.append(QStringList{ m.information, m.rawData, m.derivedMetric, m.detection,
                                      m.related, m.conclusion, severityName(m.outcome) });
  }
  if (!status.rows.isEmpty()) assessment.tables.append(status);
  if (!hypotheses.rows.isEmpty()) assessment.tables.append(hypotheses);
  if (!assessment.tables.isEmpty()) pages.append(assessment);

  if (!r.findings.isEmpty())
  {
    AnalysisTable findings{ {}, { "ID", "Level", "Finding", "Related systems", "Observation" },
                            { 9, 11, 20, 23, 37 }, {}, {} };
    AnalysisTable info{ "Informational observations", { "ID", "Evidence", "Review task" }, { 10, 42, 48 }, {}, {} };
    for (const auto& f : r.findings)
    {
      findings.rows.append(QStringList{ f.id, severityName(f.severity), f.title, f.related.join(", "), f.detail });
      if (f.severity == Severity::Info) info.rows.append(QStringList{ f.id, f.evidence, f.recommendation });
    }
    Topic registerPage{ "Finding register", "References link the observations to the review tasks and measurements.",
                        { findings }, {}, {} };
    if (!info.rows.isEmpty()) registerPage.tables.append(info);
    pages.append(registerPage);
  }

  for (const auto& group : r.chapters)
  {
    if (group.number < 2 || group.number == 5 || (group.number > 15 && group.number != 21)) continue;
    Topic page;
    page.title = group.title;
    for (int number : group.sections)
    {
      for (const auto& s : r.sections)
      {
        if (s.number != number) continue;
        auto table = measurements(s);
        if (number == 50)
        {
          table.headers = QStringList{ "Finding", "Measured evidence", "System" };
          table.widths = { 26, 56, 18 };
          table.rows.clear();
          for (const auto& m : s.metrics) table.rows.append(QStringList{ m.name, m.value, m.note });
        }
        if (table.rows.isEmpty())
        {
          table.headers = QStringList{ "Assessment" };
          table.widths = { 100 };
          table.rows.append(QStringList{ s.summary.isEmpty() ? severityName(s.severity) : s.summary });
        }
        else if (!s.summary.isEmpty()) table.note.prepend(s.summary + "  ");
        page.tables.append(table);
        // The signal audit and flight comparison are already included in full.
        if (number != 4 && number != 5) page.tables += s.tables;
        for (int i = 0; i < s.charts.size(); ++i)
        {
          const auto& c = s.charts[i];
          if (c.equalAxes && r.hasHeadlineChart && c.title == r.headlineChart.title) continue;
          if (number == 15 && i == 0 && (s.severity == Severity::Warning || s.severity == Severity::Critical)) continue;
          page.figures.append(&c);
        }
      }
    }
    if (!page.tables.isEmpty()) pages.append(page);
  }
  if (!matrix.rows.isEmpty())
    pages.append(Topic{ "Analysis matrix", "Rules and outcomes for the evaluated checks.", { matrix }, {}, {} });
  if (!r.timeline.isEmpty())
  {
    AnalysisTable events{ {}, { "Time (s)", "Type", "Record", "Level", "Detail" }, { 10, 10, 21, 11, 48 }, {}, {} };
    for (const auto& e : r.timeline)
      events.rows.append(QStringList{ QString::number(e.timeSec, 'f', 3), e.isEvent ? "Event" : "Phase",
                                      e.label, severityName(e.severity), e.detail });
    pages.append(Topic{ "Chronological record", "Elapsed time from the first topic sample.", { events }, {}, {} });
  }
  for (const auto& s : r.sections)
  {
    if (s.number == 51 && !s.tables.isEmpty())
      pages.append(Topic{ "Recorder messages", s.summary, { s.tables.first() }, {}, {} });
    for (const auto& block : s.texts)
    {
      Topic dump;
      dump.title = "Recorder extract - " + block.title;
      dump.lead = block.note;
      dump.extract = block.text;
      pages.append(dump);
    }
  }
  return pages;
}

Review review(const Report& r)
{
  const Section empty;
  const auto section = [&](int id) -> const Section& {
    for (const auto& s : r.sections) if (s.number == id) return s;
    return empty;
  };
  Review pages;
  const auto& flights = section(5);
  const auto& rtl = section(41);
  const auto& pitch = section(52);
  Topic first;
  first.title = "Flight data review";
  first.lead = QString("%1    /    %2    /    %3 s recorded    /    %4")
      .arg(r.fileName, r.vehicle.isEmpty() ? r.logFormat : r.vehicle, QString::number(r.durationSec, 'f', 2), r.generated);
  AnalysisTable scope{ "Operational summary", { "Area", "Recorded outcome" }, { 18, 82 }, {}, {} };
  scope.rows.append(QStringList{ "Flight activity", flights.tables.isEmpty() ?
      "Airborne intervals could not be established. Whole-record statistics may include ground operation." : flights.summary });
  if (!rtl.tables.isEmpty()) scope.rows.append(QStringList{ "Return to launch", rtl.summary });
  if (!pitch.tables.isEmpty()) scope.rows.append(QStringList{ "Pitch tracking", pitch.summary });
  const auto& recorder = section(51);
  if (recorder.tables.size() > 1) scope.rows.append(QStringList{ "Recorder messages", recorder.summary });
  first.tables.append(scope);
  AnalysisTable alerts{ QString("Screening result   /   %1   /   %2 critical and %3 warning sections")
                            .arg(severityName(r.overall)).arg(r.criticalCount).arg(r.warningCount),
                        { "Reference", "Level", "System", "Observation" }, { 11, 12, 19, 58 }, {}, {} };
  AnalysisTable actions{ {}, { "Reference", "Evidence and screening limits", "Review task" }, { 11, 43, 46 }, {}, {} };
  for (const auto& f : r.findings)
  {
    if (f.severity != Severity::Critical && f.severity != Severity::Warning) continue;
    alerts.rows.append(QStringList{ f.id, severityName(f.severity), section(f.section).title, f.detail });
    actions.rows.append(QStringList{ f.id, f.evidence, f.recommendation });
  }
  for (const auto& s : r.sections)
  {
    if (s.number >= 45 || (s.severity != Severity::Critical && s.severity != Severity::Warning)) continue;
    if (std::any_of(r.findings.cbegin(), r.findings.cend(), [&](const Finding& f) {
          return f.section == s.number && f.severity == s.severity;
        })) continue;
    alerts.rows.append(QStringList{ "S" + QString::number(s.number), severityName(s.severity), s.title, s.summary });
  }
  if (alerts.rows.isEmpty())
    alerts.rows.append(QStringList{ "-", severityName(r.overall), "Evaluated checks",
        r.okCount ? "No warning or critical threshold was crossed in the available checks." : "Insufficient data for grading." });
  first.tables.append(alerts);
  first.note = QString("%1 sections could not be evaluated. Generic screening thresholds require aircraft-specific "
                       "validation. This review does not establish airworthiness or authorize release.").arg(r.noDataCount);
  pages.append(first);

  if (!flights.tables.isEmpty())
  {
    Topic history{ "Flight history", "Times are seconds from the first recorded topic sample.", flights.tables, {}, {} };
    AnalysisTable context{ "Operating context", { "System", "Recorded state" }, { 20, 80 }, {}, {} };
    for (int id : { 42, 38, 33, 30 })
    {
      const auto& s = section(id);
      if (s.severity != Severity::NoData && !s.summary.isEmpty()) context.rows.append(QStringList{ s.title, s.summary });
    }
    if (!context.rows.isEmpty()) history.tables.append(context);
    pages.append(history);
  }
  if (recorder.tables.size() > 1)
    pages.append(Topic{ "Recorder alert review", recorder.summary, { recorder.tables[1] }, {},
        "Compare the timestamps with the chronological record and the full messages at the end of this report." });
  if (r.hasHeadlineChart) pages.append(Topic{ "Recorded ground track", section(44).summary, {}, { &r.headlineChart }, {} });

  if (!rtl.tables.isEmpty())
  {
    Topic returns;
    returns.title = "Return to launch";
    returns.lead = "Each row covers one airborne RTL interval. Distance is horizontal range from home. "
                   "A change of mode alone cannot establish why RTL ended.";
    if (rtl.tables.size() == 2)
    {
      AnalysisTable joined{ "Approach and exit by interval",
        { "RTL", "Flight", "Start (s)", "Time (s)", "Entry (m)", "Min (m)", "Exit (m)", "To 5 m (s)", "Approach", "Exit observation" },
        { 5, 6, 9, 9, 9, 8, 8, 10, 17, 19 }, {}, {} };
      joined.note = "Time to 5 m runs from entry to the first recorded fix inside the radius. "
                    "This radius is descriptive. A changed home reference or insufficient coverage "
                    "prevents assessment. N/A indicates no qualifying observation.";
      QHash<QString, QStringList> approach;
      for (const auto& row : rtl.tables[1].rows) approach.insert(row.value(0), row);
      for (const auto& row : rtl.tables[0].rows)
      {
        const auto a = approach.value(row.value(0));
        joined.rows.append(QStringList{ row.value(0), row.value(1), row.value(2), row.value(4), row.value(5),
            a.value(2, "N/A"), row.value(6), a.value(4, "N/A"), a.value(7, "N/A"), row.value(7) });
        if (a.value(7) == "No fix within 5 m")
          returns.note += QString("RTL %1 lasted %2 s. Closest recorded range was %3 m. Exit observation was %4. ")
                              .arg(row.value(0), row.value(4), a.value(2), row.value(7));
      }
      returns.tables.append(joined);
    }
    else returns.tables = rtl.tables;
    pages.append(returns);
  }

  if (!pitch.tables.isEmpty())
  {
    auto byFlight = pitch.tables.first();
    auto byMode = byFlight;
    byFlight.title = "Pitch error by flight";
    byMode.title = "Pitch error by mode";
    byFlight.rows.clear();
    byMode.rows.clear();
    byFlight.note.clear();
    for (const auto& row : pitch.tables.first().rows)
      (row.value(0).startsWith("Flight ") ? byFlight : byMode).rows.append(row);
    pages.append(Topic{ "Pitch tracking", "RMS measures error per sample. Error share measures each group's "
        "contribution to the total squared error across all flights.", { byFlight, byMode }, {}, {} });
    if (pitch.tables.size() > 1 && !pitch.tables[1].rows.isEmpty())
    {
      const auto& peak = pitch.tables[1].rows.first();
      Topic detail;
      detail.title = "Pitch excursions";
      detail.lead = QString("The largest absolute error was %1 deg in %2 mode at %3 s on Flight %4. "
                            "Peaks within a flight are separated by at least 5 s.")
                        .arg(peak.value(4), peak.value(2), peak.value(1), peak.value(0));
      detail.tables.append(pitch.tables[1]);
      for (const auto& c : pitch.charts) detail.figures.append(&c);
      pages.append(detail);
    }
  }
  const auto& rpm = section(54);
  if (!rpm.tables.isEmpty()) pages.append(Topic{ "Propulsion load distribution", rpm.summary, rpm.tables, {}, {} });
  const auto& energy = section(53);
  if (!energy.tables.isEmpty()) pages.append(Topic{ "Electrical demand", energy.summary, energy.tables, {}, {} });
  const auto& mag = section(15);
  if (mag.severity == Severity::Warning || mag.severity == Severity::Critical)
  {
    Topic field;
    field.title = "Magnetic field and estimator response";
    field.lead = mag.summary + " Field variation alone cannot establish interference or a heading error.";
    auto values = measurements(mag);
    values.title = "Field and estimator measurements";
    values.note.clear();
    for (const auto& m : section(20).metrics)
      if (m.name.startsWith("Magnetometer")) values.rows.append(QStringList{ m.name, m.value, m.unit, m.note });
    if (!values.rows.isEmpty()) field.tables.append(values);
    if (!mag.charts.isEmpty()) field.figures.append(&mag.charts.first());
    pages.append(field);
  }
  if (!actions.rows.isEmpty())
    pages.append(Topic{ "Engineering review tasks",
        "Match each reference to the opening assessment. Paired limits show warning then critical thresholds. "
        "Confirm timing and operating conditions before assigning a cause.", { actions }, {},
        "Record the supporting interval, disposition and reviewer for each item." });
  QStringList missing;
  for (const auto& s : r.sections)
    if (s.number < 45 && s.severity == Severity::NoData) missing << s.title;
  Topic coverage;
  coverage.title = "Coverage and traceability";
  coverage.lead = missing.isEmpty() ? "All primary sections have observations." : "Unavailable checks include " + missing.join(", ") + ".";
  coverage.tables = section(4).tables;
  AnalysisTable identity{ "Analysis record", { "Item", "Record" }, { 18, 82 }, {}, {} };
  identity.rows.append(QStringList{ "Source", r.fileName + "   /   " + r.logFormat });
  if (!r.sourceSha256.isEmpty()) identity.rows.append(QStringList{ "SHA-256", r.sourceSha256 });
  identity.rows.append(QStringList{ "Analysis", r.analysisVersion + "   /   " + r.generated });
  if (!r.firmware.isEmpty()) identity.rows.append(QStringList{ "Firmware", r.firmware });
  coverage.tables.append(identity);
  coverage.note = "Missing signals limit the assessment. N/A denotes an unavailable measurement. "
                  "Consult the original log for recorder text omitted from the English edition.";
  pages.append(coverage);
  pages += evidence(r);
  Topic contents;
  contents.title = "Contents";
  contents.lead = r.fileName + "    /    " + r.analysisVersion;
  pages.insert(1, contents);
  return pages;
}

QString chartUrl(int topic, int index)
{
  return QString("chart:%1/%2").arg(topic).arg(index);
}

QString heading(const Review& pages, int i)
{
  return QString::number(i + 1) + ". " + pages[i].title;
}

// Two balanced columns keep the index compact. Reserve the page columns
// during the first PDF pass so resolving the numbers preserves pagination.
AnalysisTable contentsTable(const Review& pages, const QVector<int>& numbers)
{
  AnalysisTable table;
  const bool numbered = !numbers.isEmpty();
  if (numbered)
  {
    table.headers = QStringList{ "Section", "Page", "Section", "Page" };
    table.widths = { 42, 8, 42, 8 };
  }
  else
  {
    table.headers = QStringList{ "Section", "Section" };
    table.widths = { 50, 50 };
  }
  const int height = pages.size() / 2;
  for (int i = 0; i < height; ++i)
  {
    QStringList row;
    for (int j : { i, i + height })
    {
      const int k = j == 0 ? 0 : j + 1; // omit the contents page itself
      row << (k < pages.size() ? heading(pages, k) : QString());
      if (numbered) row << (numbers.value(k) ? QString::number(numbers[k]) : QString());
    }
    table.rows.append(row);
  }
  return table;
}

QString html(const Review& pages, ChartWidths widths, const QVector<int>& numbers = {})
{
  QString out = "<html><head><style>body{font-family:'DejaVu Sans';color:#183449;font-size:10pt}"
      "h1{color:#133653;font-size:19pt;margin-top:0px;margin-bottom:10px}"
      "h2{color:#076c71;font-size:12pt;margin-top:14px;margin-bottom:6px}"
      "p{margin-top:6px;margin-bottom:8px}td{font-size:9pt}"
      ".note{font-size:8.5pt;color:#425e70}</style></head><body>";
  for (int i = 0; i < pages.size(); ++i)
  {
    const auto& p = pages[i];
    out += i ? "<h1 style='page-break-before:always'>" : "<h1>";
    out += heading(pages, i).toHtmlEscaped() + "</h1>";
    if (!p.lead.isEmpty()) out += "<p>" + p.lead.toHtmlEscaped() + "</p>";
    auto tables = p.tables;
    if (i == 1) tables.append(contentsTable(pages, numbers));
    if (!p.extract.isEmpty())
      out += "<p style='font-family:monospace;font-size:8pt;white-space:pre-wrap'>" +
             p.extract.toHtmlEscaped().replace("\n", "<br/>") + "</p>";
    for (const auto& t : tables)
    {
      if (!t.title.isEmpty()) out += "<h2>" + t.title.toHtmlEscaped() + "</h2>";
      out += "<table width='100%' cellspacing='0' cellpadding='5'><thead>";
      for (int row = -1; row < t.rows.size(); ++row)
      {
        const auto& cells = row < 0 ? t.headers : t.rows[row];
        out += "<tr>";
        for (int col = 0; col < t.headers.size(); ++col)
        {
          const QString value = cells.value(col).toHtmlEscaped();
          const QString bg = row < 0 ? "#183d57" : row % 2 ? "#f4f8fa" : "#e7f0f4";
          out += "<td bgcolor='" + bg + "'";
          if (row < 0 && col < t.widths.size()) out += QString(" width='%1%'").arg(t.widths[col]);
          out += ">";
          if (row < 0) out += "<font color='#ffffff'><b>" + value + "</b></font>";
          else if (value == "Warning" || value == "Critical")
            out += "<font color='#a34516'><b>" + value + "</b></font>";
          else out += value;
          out += "</td>";
        }
        out += row < 0 ? "</tr></thead>" : "</tr>";
      }
      out += "</table>";
      if (!t.note.isEmpty()) out += "<p class='note'>" + t.note.toHtmlEscaped() + "</p>";
    }
    for (int k = 0; k < p.figures.size(); ++k)
      out += QString("<p align='center'><img src='%1' width='%2'/></p>").arg(chartUrl(i, k))
                  .arg(p.figures[k]->equalAxes ? widths.headline : widths.inSection);
    if (!p.note.isEmpty()) out += "<p class='note'>" + p.note.toHtmlEscaped() + "</p>";
  }
  return out + "</body></html>";
}

QImage figure(const Chart& chart)
{
  return chart.equalAxes ? renderChart(chart, QSize(1500, 1000)) : renderChart(chart);
}

void populate(QTextDocument& document, const Review& pages, ChartWidths widths, bool paginated = false)
{
  document.clear();
  for (int i = 0; i < pages.size(); ++i)
    for (int k = 0; k < pages[i].figures.size(); ++k)
      document.addResource(QTextDocument::ImageResource, QUrl(chartUrl(i, k)), figure(*pages[i].figures[k]));
  document.setHtml(html(pages, widths, paginated ? QVector<int>(pages.size(), 0) : QVector<int>()));
}

double contentInset(const QPdfWriter& writer)
{
  return writer.logicalDpiY() * 0.15;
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
    // Contents cells repeat the headings verbatim. Only root blocks can
    // be actual topic headings.
    if (document.frameAt(block.position()) != document.rootFrame() ||
        block.text().simplified() != headings[next].simplified())
    {
      continue;
    }
    // Pagination can push the first line to the next page while the
    // block itself still starts on the preceding page.
    const QRectF bounds = document.documentLayout()->blockBoundingRect(block);
    const QTextLayout* layout = block.layout();
    const double top = bounds.top() + (layout && layout->lineCount() ? layout->lineAt(0).y() : 0.0);
    HeadingPosition position;
    position.title = headings[next];
    position.page = static_cast<int>(top / pageHeight);
    position.yPixels = top - position.page * pageHeight;
    found.append(position);
    ++next;
  }
  return found;
}

void printPaginated(QTextDocument& document, QPdfWriter& writer, const QVector<HeadingPosition>& positions)
{
  const double inset = contentInset(writer);
  const double pageHeight = document.pageSize().height();
  QPainter painter(&writer);
  int current = 0;
  for (int page = 0; page < document.pageCount(); ++page)
  {
    if (page > 0)
    {
      writer.newPage();
    }
    painter.save();
    painter.setClipRect(QRectF(inset, inset, document.pageSize().width(), pageHeight));
    painter.translate(inset, inset - page * pageHeight);
    QAbstractTextDocumentLayout::PaintContext context;
    context.clip = QRectF(0, page * pageHeight, document.pageSize().width(), pageHeight);
    document.documentLayout()->draw(&painter, context);
    painter.restore();
    painter.setFont(QFont("sans-serif", 8));
    painter.setPen(QColor("#476574"));
    const QRectF footer(inset, writer.height() - inset, document.pageSize().width(), inset);
    while (current + 1 < positions.size() && positions[current + 1].page <= page) ++current;
    const auto label = "ATHENA     /     FLIGHT DATA ANALYSIS     /     " + positions[current].title;
    painter.drawText(footer, Qt::AlignLeft | Qt::AlignVCenter,
                     painter.fontMetrics().elidedText(label, Qt::ElideRight, int(footer.width() * 0.88)));
    painter.drawText(footer, Qt::AlignRight | Qt::AlignVCenter,
                     QString("%1   /   %2").arg(page + 1).arg(document.pageCount()));
  }
}
static bool writePdf(const Review& pages, const QString& path, QString* error)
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
    writer.setPageOrientation(QPageLayout::Landscape);
    writer.setTitle("Flight Log Analysis Report");
    writer.setCreator("Athena");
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

    // Figure widths are given to the rich-text engine in layout pixels at
    // 96 dpi and scaled up by the device's resolution, so the page's own
    // size has to come back down the same way before it can be used as a
    // figure width. Limit the height so two standard charts fit per page.
    const double pixelsAt96Dpi = 96.0 / writer.resolution();
    const double contentWidth = (writer.width() - 2 * inset) * pixelsAt96Dpi;
    const double contentHeight = (writer.height() - 2 * inset) * pixelsAt96Dpi;
    ChartWidths chartWidths;
    chartWidths.inSection = static_cast<int>(std::min(contentWidth * 0.92, contentHeight * 1.10));
    // A landscape page is short enough that the 3:2 headline chart would
    // be taller than the text column if it took the full width - and an
    // image taller than a page is not moved to the next one, it is cut
    // off by the paginator. Cap it on height instead.
    constexpr double kHeadlineAspect = 1000.0 / 1500.0;  // see fillDocument()
    chartWidths.headline =
        static_cast<int>(std::min(contentWidth * 0.92, contentHeight * 0.82 / kHeadlineAspect));

    populate(document, pages, chartWidths, true);
    QStringList headings;
    for (int i = 0; i < pages.size(); ++i) headings << heading(pages, i);
    QVector<int> numbers(pages.size(), 0);
    for (int pass = 0; pass < 4; ++pass)
    {
      positions = measureHeadings(document, headings);
      if (positions.size() != pages.size())
      {
        if (error) *error = "Could not locate all report headings.";
        return false;
      }
      QVector<int> measured;
      for (const auto& h : positions) measured.append(h.page + 1);
      if (measured == numbers) break;
      if (pass == 3)
      {
        if (error) *error = "Could not stabilize report pagination.";
        return false;
      }
      numbers = measured;
      document.setHtml(html(pages, chartWidths, numbers));
    }
    printPaginated(document, writer, positions);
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

}  // namespace

QString reportToHtml(const Report& report, ChartWidths widths)
{
  return html(review(report), widths);
}

void fillDocument(QTextDocument& document, const Report& report)
{
  populate(document, review(report), {});
}

bool writeReportPdf(const Report& report, const QString& path, QString* error)
{
  return writePdf(review(report), path, error);
}

bool writeReportDocx(const Report& report, const QString& path, QString* error)
{
  DocxWriter docx;
  docx.setLandscape(true);
  const auto pages = review(report);
  for (int i = 0; i < pages.size(); ++i)
  {
    const auto& page = pages[i];
    if (i) docx.addPageBreak();
    docx.addHeading(heading(pages, i), 1, "133653");
    if (!page.lead.isEmpty()) docx.addParagraph(page.lead);
    auto tables = page.tables;
    if (i == 1) tables.append(contentsTable(pages, {}));
    if (!page.extract.isEmpty())
      for (const auto& line : page.extract.split('\n')) docx.addParagraph(line, 16);
    for (const auto& t : tables)
    {
      if (!t.title.isEmpty()) docx.addHeading(t.title, 2, "076C71");
      QVector<DocxWriter::Row> rows;
      for (int j = -1; j < t.rows.size(); ++j)
      {
        const auto& cells = j < 0 ? t.headers : t.rows[j];
        DocxWriter::Row row;
        for (const auto& cell : cells)
          row.append(DocxWriter::Cell{ cell, j < 0, j < 0 ? "FFFFFF" : "183449",
                                      j < 0 ? "183D57" : j % 2 ? "F4F8FA" : "E7F0F4", 18 });
        rows.append(row);
      }
      docx.addTable(rows, t.widths);
      if (!t.note.isEmpty()) docx.addParagraph(t.note, 17, "425E70");
    }
    for (const auto* c : page.figures) docx.addImage(figure(*c), c->equalAxes ? 7.4 : 6.4);
    if (!page.note.isEmpty()) docx.addParagraph(page.note, 17, "425E70");
  }
  return docx.save(path, error);
}
}  // namespace loganalysis
