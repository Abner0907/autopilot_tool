#pragma once

#include <QString>
#include <QVector>

// Adds a navigable outline - the bookmark tree a PDF viewer shows in its
// sidebar - to a PDF that has already been written.
//
// Qt's PDF writer has no API for this, and it turns an internal HTML
// anchor into a URI action that no viewer can resolve to a page, so the
// entries are appended afterwards as a PDF incremental update: the
// original bytes are left exactly as they were and new objects, a new
// catalogue and a new cross-reference section are written after them.
struct PdfOutlineEntry
{
  QString title;
  int page = 0;          // 0-based page index
  double yPoints = 0.0;  // destination height, in points from the page's bottom
  int level = 0;         // 0 = top level, 1 = nested under the preceding level 0
};

// Returns false and fills `error` if the file cannot be read, cannot be
// parsed far enough to find its page tree, or cannot be written back. The
// file is only modified once the whole update has been built.
bool addPdfOutline(const QString& path, const QVector<PdfOutlineEntry>& entries, QString* error = nullptr);
