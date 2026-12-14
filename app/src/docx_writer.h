#pragma once

#include <QByteArray>
#include <QImage>
#include <QString>
#include <QVector>

// Minimal Office Open XML (.docx) writer - enough for a report: headings,
// paragraphs with per-run formatting, tables and images.
//
// A .docx is a ZIP of XML parts. Qt has no public ZIP writer (QZipWriter
// is private API), so this builds the container itself with stored
// (uncompressed) entries, which is a perfectly valid ZIP and avoids
// depending on private headers that move between Qt versions.
//
// The point of the format is that the result is editable: a reviewer can
// change wording, drop sections, and add their own conclusions, which a
// PDF does not allow.
class DocxWriter
{
public:
  struct Run
  {
    QString text;
    bool bold = false;
    bool italic = false;
    QString colour;             // "RRGGBB", empty for the default
    int halfPoints = 20;        // 20 = 10 pt, as Word counts it
    // For text whose columns have to line up - a console dump, a perf
    // table - rather than for emphasis.
    bool monospace = false;
  };

  struct Cell
  {
    QString text;
    bool bold = false;
    QString colour;       // text colour, "RRGGBB"
    QString shading;      // cell background, "RRGGBB"
    int halfPoints = 18;  // 18 = 9 pt
  };

  using Row = QVector<Cell>;

  enum class Align
  {
    Left,
    Centre,
    Right,
  };

  // Landscape A4 instead of portrait: the report's tables have many
  // columns, and a wider page keeps each row on one line instead of
  // wrapping every cell. Call this before adding any content - table
  // column widths are resolved against the text width as they are added.
  void setLandscape(bool landscape);
  // Width of the text column in inches (page width less the margins), so
  // callers can size images against the page they are actually writing.
  double contentWidthInches() const;

  // level 0 is the document title, 1 and 2 are headings.
  void addPageBreak() { _body += QStringLiteral("<w:p><w:r><w:br w:type=\"page\"/></w:r></w:p>"); }
  void addHeading(const QString& text, int level, const QString& colour = QString());
  // Same, but with mixed formatting on one line - a section title
  // followed by its status. Still a real Word heading, so it shows up in
  // the navigation pane and in a generated table of contents.
  void addHeadingRuns(const QVector<Run>& runs, int level);
  void addParagraph(const QString& text, int halfPoints = 20, const QString& colour = QString());
  void addParagraph(const QVector<Run>& runs, Align align = Align::Left, const QString& shading = QString());
  void addSpacer();
  // `widths` are percentages of the page width and must sum to 100.
  void addTable(const QVector<Row>& rows, const QVector<int>& widths, bool headerRow = true);
  void addImage(const QImage& image, double widthInches = 6.0);

  bool save(const QString& path, QString* error) const;

private:
  QString _body;                    // accumulated <w:p>/<w:tbl> XML
  QVector<QByteArray> _images;      // PNG bytes, one per addImage()
  QVector<QPair<int, int>> _sizes;  // pixel size of each image
  QVector<double> _widths;          // requested width in inches
  bool _landscape = false;          // A4 landscape rather than portrait

  // Text width in twentieths of a point: A4's long or short edge, less
  // the 2 cm margins on each side.
  int textWidthTwips() const;
};
