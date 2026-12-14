#include "docx_writer.h"

#include <QBuffer>
#include <QDateTime>
#include <QFile>
#include <QRegularExpression>

#include <algorithm>

namespace
{
// A4 in twentieths of a point (twips): 210 x 297 mm. Which edge is the
// page width depends on the orientation - see DocxWriter::setLandscape().
constexpr int kA4ShortEdgeTwips = 11906;
constexpr int kA4LongEdgeTwips = 16838;
constexpr int kMarginTwips = 1134;  // 2 cm

// --- ZIP container ---------------------------------------------------
//
// Stored (method 0) entries only: the parts are small, and it keeps the
// writer free of any compression dependency. Every size is known before
// anything is written, so no data descriptors are needed either.

quint32 crc32Of(const QByteArray& data)
{
  static quint32 table[256];
  static bool built = false;
  if (!built)
  {
    for (quint32 i = 0; i < 256; ++i)
    {
      quint32 value = i;
      for (int bit = 0; bit < 8; ++bit)
      {
        value = (value & 1u) ? (0xEDB88320u ^ (value >> 1)) : (value >> 1);
      }
      table[i] = value;
    }
    built = true;
  }

  quint32 crc = 0xFFFFFFFFu;
  for (char byte : data)
  {
    crc = table[(crc ^ static_cast<quint8>(byte)) & 0xFFu] ^ (crc >> 8);
  }
  return crc ^ 0xFFFFFFFFu;
}

void appendLE16(QByteArray& out, quint16 value)
{
  out.append(static_cast<char>(value & 0xFF));
  out.append(static_cast<char>((value >> 8) & 0xFF));
}

void appendLE32(QByteArray& out, quint32 value)
{
  out.append(static_cast<char>(value & 0xFF));
  out.append(static_cast<char>((value >> 8) & 0xFF));
  out.append(static_cast<char>((value >> 16) & 0xFF));
  out.append(static_cast<char>((value >> 24) & 0xFF));
}

struct ZipEntry
{
  QString name;
  QByteArray data;
};

QByteArray buildZip(const QVector<ZipEntry>& entries)
{
  // MS-DOS timestamp: the epoch is 1980 and seconds have 2-second
  // resolution. Word does not care, but a sane date keeps archivers happy.
  const QDateTime now = QDateTime::currentDateTime();
  const quint16 dosTime = static_cast<quint16>((now.time().hour() << 11) | (now.time().minute() << 5) |
                                                (now.time().second() / 2));
  const quint16 dosDate = static_cast<quint16>(((now.date().year() - 1980) << 9) | (now.date().month() << 5) |
                                                now.date().day());

  QByteArray zip;
  QByteArray directory;
  for (const ZipEntry& entry : entries)
  {
    const QByteArray name = entry.name.toUtf8();
    const quint32 crc = crc32Of(entry.data);
    const quint32 offset = static_cast<quint32>(zip.size());

    appendLE32(zip, 0x04034b50);  // local file header
    appendLE16(zip, 20);          // version needed
    appendLE16(zip, 0);           // flags
    appendLE16(zip, 0);           // method: stored
    appendLE16(zip, dosTime);
    appendLE16(zip, dosDate);
    appendLE32(zip, crc);
    appendLE32(zip, static_cast<quint32>(entry.data.size()));
    appendLE32(zip, static_cast<quint32>(entry.data.size()));
    appendLE16(zip, static_cast<quint16>(name.size()));
    appendLE16(zip, 0);  // extra field length
    zip.append(name);
    zip.append(entry.data);

    appendLE32(directory, 0x02014b50);  // central directory header
    appendLE16(directory, 20);          // version made by
    appendLE16(directory, 20);          // version needed
    appendLE16(directory, 0);
    appendLE16(directory, 0);
    appendLE16(directory, dosTime);
    appendLE16(directory, dosDate);
    appendLE32(directory, crc);
    appendLE32(directory, static_cast<quint32>(entry.data.size()));
    appendLE32(directory, static_cast<quint32>(entry.data.size()));
    appendLE16(directory, static_cast<quint16>(name.size()));
    appendLE16(directory, 0);  // extra
    appendLE16(directory, 0);  // comment
    appendLE16(directory, 0);  // disk number
    appendLE16(directory, 0);  // internal attributes
    appendLE32(directory, 0);  // external attributes
    appendLE32(directory, offset);
    directory.append(name);
  }

  const quint32 directoryOffset = static_cast<quint32>(zip.size());
  zip.append(directory);
  appendLE32(zip, 0x06054b50);  // end of central directory
  appendLE16(zip, 0);
  appendLE16(zip, 0);
  appendLE16(zip, static_cast<quint16>(entries.size()));
  appendLE16(zip, static_cast<quint16>(entries.size()));
  appendLE32(zip, static_cast<quint32>(directory.size()));
  appendLE32(zip, directoryOffset);
  appendLE16(zip, 0);  // comment length
  return zip;
}

// --- XML helpers -----------------------------------------------------

QString escape(const QString& text)
{
  QString out = text;
  // Recorder text may contain terminal controls forbidden in XML 1.0.
  static const QRegularExpression invalidXml(R"([\x00-\x08\x0B\x0C\x0E-\x1F\x{FFFE}\x{FFFF}])");
  out.remove(invalidXml);
  out.replace('&', "&amp;");
  out.replace('<', "&lt;");
  out.replace('>', "&gt;");
  out.replace('"', "&quot;");
  return out;
}

QString runXml(const DocxWriter::Run& run)
{
  QString properties;
  if (run.bold)
  {
    properties += "<w:b/>";
  }
  if (run.italic)
  {
    properties += "<w:i/>";
  }
  if (!run.colour.isEmpty())
  {
    properties += QString("<w:color w:val=\"%1\"/>").arg(run.colour);
  }
  if (run.monospace)
  {
    properties += "<w:rFonts w:ascii=\"Consolas\" w:hAnsi=\"Consolas\" w:cs=\"Consolas\"/>";
  }
  properties += QString("<w:sz w:val=\"%1\"/><w:szCs w:val=\"%1\"/>").arg(run.halfPoints);

  // xml:space="preserve" keeps the spaces that separate runs.
  return QString("<w:r><w:rPr>%1</w:rPr><w:t xml:space=\"preserve\">%2</w:t></w:r>")
      .arg(properties)
      .arg(escape(run.text));
}

QString alignXml(DocxWriter::Align align)
{
  switch (align)
  {
    case DocxWriter::Align::Centre: return "<w:jc w:val=\"center\"/>";
    case DocxWriter::Align::Right: return "<w:jc w:val=\"right\"/>";
    case DocxWriter::Align::Left: break;
  }
  return QString();
}

constexpr int kEmuPerInch = 914400;
}  // namespace

void DocxWriter::addHeading(const QString& text, int level, const QString& colour)
{
  const int size = level == 0 ? 44 : (level == 1 ? 30 : 24);
  Run run;
  run.text = text;
  run.bold = true;
  run.halfPoints = size;
  run.colour = colour.isEmpty() ? QString("1F3864") : colour;

  // A named style as well as direct formatting: Word's navigation pane
  // and table of contents work off the style, and the direct formatting
  // keeps it looking right in editors that do not know the style.
  const QString style = level == 0 ? "Title" : QString("Heading%1").arg(level);
  _body += QString("<w:p><w:pPr><w:pStyle w:val=\"%1\"/><w:spacing w:before=\"240\" w:after=\"120\"/></w:pPr>%2</w:p>")
                .arg(style)
                .arg(runXml(run));
}

void DocxWriter::addHeadingRuns(const QVector<Run>& runs, int level)
{
  QString content;
  for (const Run& run : runs)
  {
    content += runXml(run);
  }
  _body += QString("<w:p><w:pPr><w:pStyle w:val=\"Heading%1\"/><w:spacing w:before=\"240\" w:after=\"120\"/>"
                    "</w:pPr>%2</w:p>")
                .arg(level)
                .arg(content);
}

void DocxWriter::addParagraph(const QString& text, int halfPoints, const QString& colour)
{
  Run run;
  run.text = text;
  run.halfPoints = halfPoints;
  run.colour = colour;
  addParagraph(QVector<Run>{ run });
}

void DocxWriter::addParagraph(const QVector<Run>& runs, Align align, const QString& shading)
{
  QString properties = alignXml(align);
  if (!shading.isEmpty())
  {
    properties += QString("<w:shd w:val=\"clear\" w:color=\"auto\" w:fill=\"%1\"/>").arg(shading);
    properties += "<w:spacing w:after=\"0\"/>";
  }

  QString content;
  for (const Run& run : runs)
  {
    content += runXml(run);
  }
  _body += QString("<w:p><w:pPr>%1</w:pPr>%2</w:p>").arg(properties).arg(content);
}

void DocxWriter::addSpacer()
{
  _body += "<w:p/>";
}

void DocxWriter::addTable(const QVector<Row>& rows, const QVector<int>& widths, bool headerRow)
{
  if (rows.isEmpty())
  {
    return;
  }

  QString table =
      "<w:tbl><w:tblPr><w:tblW w:w=\"5000\" w:type=\"pct\"/>"
      "<w:tblBorders>"
      "<w:top w:val=\"single\" w:sz=\"4\" w:color=\"CFD8DC\"/>"
      "<w:left w:val=\"single\" w:sz=\"4\" w:color=\"CFD8DC\"/>"
      "<w:bottom w:val=\"single\" w:sz=\"4\" w:color=\"CFD8DC\"/>"
      "<w:right w:val=\"single\" w:sz=\"4\" w:color=\"CFD8DC\"/>"
      // The inside rules carry the grid, so they are the same weight as
      // the outside ones - a rule too faint to see is the same as none.
      "<w:insideH w:val=\"single\" w:sz=\"4\" w:color=\"CFD8DC\"/>"
      "<w:insideV w:val=\"single\" w:sz=\"4\" w:color=\"CFD8DC\"/>"
      "</w:tblBorders></w:tblPr>";

  // w:tblGrid is required by the schema. Widths are in twentieths of a
  // point across the page's text width, which depends on the orientation.
  const int kTextWidthTwips = textWidthTwips();
  const int columns = static_cast<int>(rows.first().size());
  table += "<w:tblGrid>";
  for (int c = 0; c < columns; ++c)
  {
    const int percent = c < widths.size() ? widths[c] : (100 / std::max(1, columns));
    table += QString("<w:gridCol w:w=\"%1\"/>").arg(percent * kTextWidthTwips / 100);
  }
  table += "</w:tblGrid>";

  for (int r = 0; r < rows.size(); ++r)
  {
    // Repeat the header on every page the table spills onto.
    table += (headerRow && r == 0) ? "<w:tr><w:trPr><w:tblHeader/></w:trPr>" : "<w:tr>";
    for (int c = 0; c < rows[r].size(); ++c)
    {
      const Cell& cell = rows[r][c];
      const int cells = static_cast<int>(rows[r].size());
      const int width = c < widths.size() ? widths[c] : (100 / std::max(1, cells));
      QString cellProperties = QString("<w:tcW w:w=\"%1\" w:type=\"pct\"/>").arg(width * 50);
      const QString fill = cell.shading.isEmpty() && headerRow && r == 0 ? QString("ECEFF1") : cell.shading;
      if (!fill.isEmpty())
      {
        cellProperties += QString("<w:shd w:val=\"clear\" w:color=\"auto\" w:fill=\"%1\"/>").arg(fill);
      }

      Run run;
      run.text = cell.text;
      run.bold = cell.bold || (headerRow && r == 0);
      run.colour = cell.colour;
      run.halfPoints = cell.halfPoints;
      table += QString("<w:tc><w:tcPr>%1</w:tcPr><w:p><w:pPr><w:spacing w:after=\"0\"/></w:pPr>%2</w:p></w:tc>")
                    .arg(cellProperties)
                    .arg(runXml(run));
    }
    table += "</w:tr>";
  }
  table += "</w:tbl><w:p/>";
  _body += table;
}

void DocxWriter::setLandscape(bool landscape)
{
  _landscape = landscape;
}

int DocxWriter::textWidthTwips() const
{
  return (_landscape ? kA4LongEdgeTwips : kA4ShortEdgeTwips) - 2 * kMarginTwips;
}

double DocxWriter::contentWidthInches() const
{
  // 1440 twentieths of a point to the inch.
  return textWidthTwips() / 1440.0;
}

void DocxWriter::addImage(const QImage& image, double widthInches)
{
  if (image.isNull())
  {
    return;
  }

  QByteArray png;
  QBuffer buffer(&png);
  buffer.open(QIODevice::WriteOnly);
  if (!image.save(&buffer, "PNG"))
  {
    return;
  }
  buffer.close();

  _images.append(png);
  _sizes.append({ image.width(), image.height() });
  _widths.append(widthInches);

  const int index = static_cast<int>(_images.size());  // 1-based: relationship and part ids
  const qint64 width = static_cast<qint64>(widthInches * kEmuPerInch);
  const qint64 height = image.width() > 0 ? width * image.height() / image.width() : width;

  _body += QString(
                "<w:p><w:pPr><w:jc w:val=\"center\"/></w:pPr><w:r><w:drawing>"
                "<wp:inline distT=\"0\" distB=\"0\" distL=\"0\" distR=\"0\">"
                "<wp:extent cx=\"%1\" cy=\"%2\"/><wp:effectExtent l=\"0\" t=\"0\" r=\"0\" b=\"0\"/>"
                "<wp:docPr id=\"%3\" name=\"Chart %3\"/>"
                "<wp:cNvGraphicFramePr><a:graphicFrameLocks "
                "xmlns:a=\"http://schemas.openxmlformats.org/drawingml/2006/main\" noChangeAspect=\"1\"/>"
                "</wp:cNvGraphicFramePr>"
                "<a:graphic xmlns:a=\"http://schemas.openxmlformats.org/drawingml/2006/main\">"
                "<a:graphicData uri=\"http://schemas.openxmlformats.org/drawingml/2006/picture\">"
                "<pic:pic xmlns:pic=\"http://schemas.openxmlformats.org/drawingml/2006/picture\">"
                "<pic:nvPicPr><pic:cNvPr id=\"%3\" name=\"chart%3.png\"/><pic:cNvPicPr/></pic:nvPicPr>"
                "<pic:blipFill><a:blip r:embed=\"rId%3\"/><a:stretch><a:fillRect/></a:stretch></pic:blipFill>"
                "<pic:spPr><a:xfrm><a:off x=\"0\" y=\"0\"/><a:ext cx=\"%1\" cy=\"%2\"/></a:xfrm>"
                "<a:prstGeom prst=\"rect\"><a:avLst/></a:prstGeom></pic:spPr>"
                "</pic:pic></a:graphicData></a:graphic></wp:inline></w:drawing></w:r></w:p>")
                .arg(width)
                .arg(height)
                .arg(index);
}

bool DocxWriter::save(const QString& path, QString* error) const
{
  QVector<ZipEntry> entries;

  QString contentTypes =
      "<?xml version=\"1.0\" encoding=\"UTF-8\" standalone=\"yes\"?>"
      "<Types xmlns=\"http://schemas.openxmlformats.org/package/2006/content-types\">"
      "<Default Extension=\"rels\" ContentType=\"application/vnd.openxmlformats-package.relationships+xml\"/>"
      "<Default Extension=\"xml\" ContentType=\"application/xml\"/>"
      "<Default Extension=\"png\" ContentType=\"image/png\"/>"
      "<Override PartName=\"/word/document.xml\" "
      "ContentType=\"application/vnd.openxmlformats-officedocument.wordprocessingml.document.main+xml\"/>"
      "<Override PartName=\"/word/styles.xml\" "
      "ContentType=\"application/vnd.openxmlformats-officedocument.wordprocessingml.styles+xml\"/>"
      "</Types>";
  entries.append({ "[Content_Types].xml", contentTypes.toUtf8() });

  entries.append({ "_rels/.rels",
                    QString("<?xml version=\"1.0\" encoding=\"UTF-8\" standalone=\"yes\"?>"
                            "<Relationships xmlns=\"http://schemas.openxmlformats.org/package/2006/relationships\">"
                            "<Relationship Id=\"rIdDoc\" "
                            "Type=\"http://schemas.openxmlformats.org/officeDocument/2006/relationships/"
                            "officeDocument\" Target=\"word/document.xml\"/>"
                            "</Relationships>")
                        .toUtf8() });

  // Styles: only what the headings reference, so Word's navigation pane
  // and "update table of contents" work on the exported file.
  QString styles =
      "<?xml version=\"1.0\" encoding=\"UTF-8\" standalone=\"yes\"?>"
      "<w:styles xmlns:w=\"http://schemas.openxmlformats.org/wordprocessingml/2006/main\">"
      "<w:style w:type=\"paragraph\" w:default=\"1\" w:styleId=\"Normal\"><w:name w:val=\"Normal\"/>"
      "<w:rPr><w:sz w:val=\"20\"/></w:rPr></w:style>"
      "<w:style w:type=\"paragraph\" w:styleId=\"Title\"><w:name w:val=\"Title\"/>"
      "<w:basedOn w:val=\"Normal\"/><w:rPr><w:b/><w:sz w:val=\"44\"/></w:rPr></w:style>"
      "<w:style w:type=\"paragraph\" w:styleId=\"Heading1\"><w:name w:val=\"heading 1\"/>"
      "<w:basedOn w:val=\"Normal\"/><w:pPr><w:outlineLvl w:val=\"0\"/></w:pPr>"
      "<w:rPr><w:b/><w:sz w:val=\"30\"/></w:rPr></w:style>"
      "<w:style w:type=\"paragraph\" w:styleId=\"Heading2\"><w:name w:val=\"heading 2\"/>"
      "<w:basedOn w:val=\"Normal\"/><w:pPr><w:outlineLvl w:val=\"1\"/></w:pPr>"
      "<w:rPr><w:b/><w:sz w:val=\"24\"/></w:rPr></w:style>"
      "</w:styles>";
  entries.append({ "word/styles.xml", styles.toUtf8() });

  QString documentRels =
      "<?xml version=\"1.0\" encoding=\"UTF-8\" standalone=\"yes\"?>"
      "<Relationships xmlns=\"http://schemas.openxmlformats.org/package/2006/relationships\">"
      "<Relationship Id=\"rIdStyles\" "
      "Type=\"http://schemas.openxmlformats.org/officeDocument/2006/relationships/styles\" Target=\"styles.xml\"/>";
  for (int i = 0; i < _images.size(); ++i)
  {
    documentRels += QString("<Relationship Id=\"rId%1\" "
                            "Type=\"http://schemas.openxmlformats.org/officeDocument/2006/relationships/image\" "
                            "Target=\"media/chart%1.png\"/>")
                        .arg(i + 1);
    entries.append({ QString("word/media/chart%1.png").arg(i + 1), _images[i] });
  }
  documentRels += "</Relationships>";
  entries.append({ "word/_rels/document.xml.rels", documentRels.toUtf8() });

  // A4 with 2 cm margins (twentieths of a point). Landscape swaps the two
  // page dimensions; w:orient is what tells Word the page is turned
  // rather than a custom paper size, so printing picks the right tray
  // setting.
  const QString sectionProperties =
      QString("<w:sectPr><w:pgSz w:w=\"%1\" w:h=\"%2\"%3/>"
              "<w:pgMar w:top=\"1134\" w:right=\"1134\" w:bottom=\"1134\" w:left=\"1134\" w:header=\"709\" "
              "w:footer=\"709\" w:gutter=\"0\"/></w:sectPr>")
          .arg(_landscape ? kA4LongEdgeTwips : kA4ShortEdgeTwips)
          .arg(_landscape ? kA4ShortEdgeTwips : kA4LongEdgeTwips)
          .arg(_landscape ? " w:orient=\"landscape\"" : "");

  const QString document =
      "<?xml version=\"1.0\" encoding=\"UTF-8\" standalone=\"yes\"?>"
      "<w:document "
      "xmlns:w=\"http://schemas.openxmlformats.org/wordprocessingml/2006/main\" "
      "xmlns:r=\"http://schemas.openxmlformats.org/officeDocument/2006/relationships\" "
      "xmlns:wp=\"http://schemas.openxmlformats.org/drawingml/2006/wordprocessingDrawing\" "
      "xmlns:a=\"http://schemas.openxmlformats.org/drawingml/2006/main\" "
      "xmlns:pic=\"http://schemas.openxmlformats.org/drawingml/2006/picture\">"
      "<w:body>" +
      _body + sectionProperties + "</w:body></w:document>";
  entries.append({ "word/document.xml", document.toUtf8() });

  QFile file(path);
  if (!file.open(QIODevice::WriteOnly))
  {
    if (error)
    {
      *error = QString("Could not write %1: %2").arg(path).arg(file.errorString());
    }
    return false;
  }
  const QByteArray zip = buildZip(entries);
  const bool ok = file.write(zip) == zip.size();
  file.close();
  if (!ok && error)
  {
    *error = QString("Could not write %1").arg(path);
  }
  return ok;
}
