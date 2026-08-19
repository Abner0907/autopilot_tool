#include "pdf_outline.h"

#include <QByteArray>
#include <QFile>
#include <QRegularExpression>

#include <algorithm>

namespace
{
// PDF text string. Anything outside ASCII goes out as UTF-16BE with a
// byte-order mark, which is the only encoding every viewer agrees on.
QByteArray pdfString(const QString& text)
{
  bool ascii = true;
  for (const QChar c : text)
  {
    if (c.unicode() < 32 || c.unicode() > 126)
    {
      ascii = false;
      break;
    }
  }
  if (ascii)
  {
    QByteArray out = "(";
    for (const QChar c : text)
    {
      const char ch = static_cast<char>(c.unicode());
      if (ch == '(' || ch == ')' || ch == '\\')
      {
        out += '\\';
      }
      out += ch;
    }
    return out + ")";
  }

  QByteArray out = "<FEFF";
  for (const QChar c : text)
  {
    out += QString("%1").arg(c.unicode(), 4, 16, QChar('0')).toUpper().toLatin1();
  }
  return out + ">";
}

// A PDF is binary and full of NUL bytes, which Qt 5's
// QString::fromLatin1(QByteArray) truncates at - so the file is searched
// as bytes, and only the small pieces that come back are ever turned into
// text.
QString asText(const QByteArray& bytes)
{
  return QString::fromLatin1(bytes.constData(), bytes.size());
}

// Body of the object numbered `number`, i.e. what sits between "N 0 obj"
// and "endobj". Empty when there is no such object.
QByteArray objectBody(const QByteArray& pdf, int number)
{
  const QByteArray needle = QByteArray::number(number) + " 0 obj";
  int start = -1;
  for (int at = pdf.indexOf(needle); at >= 0; at = pdf.indexOf(needle, at + 1))
  {
    // A search for "12 0 obj" would otherwise also find "112 0 obj".
    if (at > 0 && pdf[at - 1] >= '0' && pdf[at - 1] <= '9')
    {
      continue;
    }
    // The last definition wins: a file that has already been updated
    // incrementally carries the older ones too.
    start = at + needle.size();
  }
  if (start < 0)
  {
    return {};
  }
  const int end = pdf.indexOf("endobj", start);
  return end < 0 ? QByteArray() : pdf.mid(start, end - start);
}

// Object numbers in "a 0 R b 0 R ..." order.
QVector<int> parseReferences(const QByteArray& text)
{
  QVector<int> refs;
  const QRegularExpression pattern("(\\d+)\\s+0\\s+R");
  QRegularExpressionMatchIterator it = pattern.globalMatch(asText(text));
  while (it.hasNext())
  {
    refs.append(it.next().captured(1).toInt());
  }
  return refs;
}

bool fail(QString* error, const QString& message)
{
  if (error)
  {
    *error = message;
  }
  return false;
}
}  // namespace

bool addPdfOutline(const QString& path, const QVector<PdfOutlineEntry>& entries, QString* error)
{
  if (entries.isEmpty())
  {
    return true;
  }

  QFile file(path);
  if (!file.open(QIODevice::ReadOnly))
  {
    return fail(error, QString("Could not read %1").arg(path));
  }
  const QByteArray pdf = file.readAll();
  file.close();

  // --- what the existing file says about itself ----------------------
  const int trailerAt = pdf.lastIndexOf("trailer");
  const int startxrefAt = pdf.lastIndexOf("startxref");
  if (trailerAt < 0 || startxrefAt < 0)
  {
    return fail(error, "The PDF has no trailer to extend");
  }
  const QByteArray trailer = pdf.mid(trailerAt, startxrefAt - trailerAt);

  const QRegularExpression rootPattern("/Root\\s+(\\d+)\\s+0\\s+R");
  const QRegularExpression sizePattern("/Size\\s+(\\d+)");
  const auto rootMatch = rootPattern.match(asText(trailer));
  const auto sizeMatch = sizePattern.match(asText(trailer));
  if (!rootMatch.hasMatch() || !sizeMatch.hasMatch())
  {
    return fail(error, "The PDF trailer has no /Root or /Size");
  }
  const int rootNumber = rootMatch.captured(1).toInt();
  const int firstNewObject = sizeMatch.captured(1).toInt();

  // The previous cross-reference offset, as written after "startxref".
  const QRegularExpression prevPattern("startxref\\s+(\\d+)");
  const auto prevMatch = prevPattern.match(asText(pdf.mid(startxrefAt, 64)));
  if (!prevMatch.hasMatch())
  {
    return fail(error, "The PDF has no cross-reference offset");
  }
  const QString previousXref = prevMatch.captured(1);

  // --- the page objects, so a destination can name one ---------------
  const QByteArray catalog = objectBody(pdf, rootNumber);
  if (catalog.isEmpty())
  {
    return fail(error, "The PDF catalogue could not be read");
  }
  const QRegularExpression pagesPattern("/Pages\\s+(\\d+)\\s+0\\s+R");
  const auto pagesMatch = pagesPattern.match(asText(catalog));
  if (!pagesMatch.hasMatch())
  {
    return fail(error, "The PDF catalogue has no page tree");
  }
  const QByteArray pagesNode = objectBody(pdf, pagesMatch.captured(1).toInt());
  const int kidsAt = pagesNode.indexOf("/Kids");
  const int kidsEnd = pagesNode.indexOf(']', kidsAt);
  if (kidsAt < 0 || kidsEnd < 0)
  {
    return fail(error, "The PDF page tree has no /Kids");
  }
  const QVector<int> pageObjects = parseReferences(pagesNode.mid(kidsAt, kidsEnd - kidsAt));
  if (pageObjects.isEmpty())
  {
    return fail(error, "The PDF page tree lists no pages");
  }

  // --- build the outline ---------------------------------------------
  // Object numbering: one per entry, then the outline root, then the
  // replacement catalogue.
  const int itemBase = firstNewObject;
  const int outlineRoot = itemBase + entries.size();
  const int newCatalog = rootNumber;  // an incremental update overrides it

  struct Item
  {
    int number = 0;
    int parent = 0;
    int previous = 0;
    int next = 0;
    int first = 0;
    int last = 0;
    int descendants = 0;
  };
  QVector<Item> items(entries.size());
  for (int i = 0; i < entries.size(); ++i)
  {
    items[i].number = itemBase + i;
  }

  // Link siblings within each level, and children to the level-0 entry
  // they follow. Only two levels are supported, which is all a chapter
  // and section report needs.
  int topFirst = 0;
  int topLast = 0;
  int topCount = 0;
  int currentParentIndex = -1;
  int previousTopIndex = -1;
  int previousChildIndex = -1;
  for (int i = 0; i < entries.size(); ++i)
  {
    const bool child = entries[i].level > 0 && currentParentIndex >= 0;
    if (child)
    {
      items[i].parent = items[currentParentIndex].number;
      if (previousChildIndex >= 0)
      {
        items[i].previous = items[previousChildIndex].number;
        items[previousChildIndex].next = items[i].number;
      }
      else
      {
        items[currentParentIndex].first = items[i].number;
      }
      items[currentParentIndex].last = items[i].number;
      ++items[currentParentIndex].descendants;
      previousChildIndex = i;
      continue;
    }

    items[i].parent = outlineRoot;
    if (previousTopIndex >= 0)
    {
      items[i].previous = items[previousTopIndex].number;
      items[previousTopIndex].next = items[i].number;
    }
    else
    {
      topFirst = items[i].number;
    }
    topLast = items[i].number;
    ++topCount;
    previousTopIndex = i;
    currentParentIndex = i;
    previousChildIndex = -1;
  }

  QByteArray update;
  QVector<QPair<int, int>> offsets;  // object number, byte offset
  const auto appendObject = [&](int number, const QByteArray& body) {
    offsets.append({ number, pdf.size() + update.size() });
    update += QByteArray::number(number) + " 0 obj\n" + body + "\nendobj\n";
  };

  for (int i = 0; i < entries.size(); ++i)
  {
    const PdfOutlineEntry& entry = entries[i];
    const int page = qBound(0, entry.page, pageObjects.size() - 1);
    QByteArray body = "<< /Title " + pdfString(entry.title);
    body += " /Parent " + QByteArray::number(items[i].parent) + " 0 R";
    if (items[i].previous)
    {
      body += " /Prev " + QByteArray::number(items[i].previous) + " 0 R";
    }
    if (items[i].next)
    {
      body += " /Next " + QByteArray::number(items[i].next) + " 0 R";
    }
    if (items[i].first)
    {
      body += " /First " + QByteArray::number(items[i].first) + " 0 R";
      body += " /Last " + QByteArray::number(items[i].last) + " 0 R";
      // Negative: the children start collapsed, so a long report opens as
      // a list of chapters rather than of everything.
      body += " /Count -" + QByteArray::number(items[i].descendants);
    }
    // /XYZ with a null zoom keeps the viewer's current magnification and
    // scrolls the destination to the top of the window.
    body += " /Dest [" + QByteArray::number(pageObjects[page]) + " 0 R /XYZ 0 " +
            QByteArray::number(entry.yPoints, 'f', 2) + " null]";
    body += " >>";
    appendObject(items[i].number, body);
  }

  appendObject(outlineRoot, "<< /Type /Outlines /First " + QByteArray::number(topFirst) + " 0 R /Last " +
                                QByteArray::number(topLast) + " 0 R /Count " + QByteArray::number(topCount) + " >>");

  // The replacement catalogue is the old one plus the outline, with
  // /PageMode so the sidebar is open when the report is first opened.
  QByteArray catalogBody = catalog.trimmed();
  const int closeAt = catalogBody.lastIndexOf(">>");
  if (closeAt < 0)
  {
    return fail(error, "The PDF catalogue is not a dictionary");
  }
  catalogBody.truncate(closeAt);
  catalogBody += " /Outlines " + QByteArray::number(outlineRoot) + " 0 R /PageMode /UseOutlines >>";
  appendObject(newCatalog, catalogBody);

  // --- cross-reference section for the new objects --------------------
  // Entries have to be grouped into ascending subsections; the catalogue
  // keeps its old number, so it is a subsection of its own.
  const int xrefOffset = pdf.size() + update.size();
  std::sort(offsets.begin(), offsets.end());
  QByteArray xref = "xref\n";
  for (int i = 0; i < offsets.size();)
  {
    int j = i;
    while (j + 1 < offsets.size() && offsets[j + 1].first == offsets[j].first + 1)
    {
      ++j;
    }
    xref += QByteArray::number(offsets[i].first) + " " + QByteArray::number(j - i + 1) + "\n";
    for (int k = i; k <= j; ++k)
    {
      xref += QString("%1 00000 n \n").arg(offsets[k].second, 10, 10, QChar('0')).toLatin1();
    }
    i = j + 1;
  }
  xref += "trailer\n<<\n/Size " + QByteArray::number(outlineRoot + 1) + "\n/Root " + QByteArray::number(newCatalog) +
          " 0 R\n";
  // Carry the document information dictionary over: dropping it would
  // lose the title and creator the writer set.
  const QRegularExpression infoPattern("/Info\\s+(\\d+)\\s+0\\s+R");
  const auto infoMatch = infoPattern.match(asText(trailer));
  if (infoMatch.hasMatch())
  {
    xref += "/Info " + infoMatch.captured(1).toLatin1() + " 0 R\n";
  }
  xref += "/Prev " + previousXref.toLatin1() + "\n>>\nstartxref\n" + QByteArray::number(xrefOffset) + "\n%%EOF\n";

  if (!file.open(QIODevice::WriteOnly | QIODevice::Append))
  {
    return fail(error, QString("Could not append the outline to %1").arg(path));
  }
  const bool written = file.write(update) == update.size() && file.write(xref) == xref.size();
  file.close();
  return written ? true : fail(error, QString("Could not append the outline to %1").arg(path));
}
