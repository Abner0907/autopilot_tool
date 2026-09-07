#pragma once

#include <QImage>
#include <QRectF>
#include <QSize>

class QPainter;

#include "log_analysis.h"

namespace loganalysis
{
// Paints one chart to an image for the report. Rendered at a fixed pixel
// size and scaled down by the layout, so the same image is crisp in the
// on-screen view and in the (much higher resolution) PDF.
QImage renderChart(const Chart& chart, const QSize& size = QSize(1500, 620));

// The same chart painted straight into `target` on an existing painter,
// so a vector device (a QPdfWriter) gets real lines and text instead of a
// scaled-up bitmap. The chart is laid out at `logicalHeight` pixels tall
// and a width in the same proportion as `target`, then scaled to fit -
// one uniform factor for both axes, so nothing is stretched whatever
// shape the target is.
void paintChart(QPainter& painter, const Chart& chart, const QRectF& target, double logicalHeight = 620.0);
}  // namespace loganalysis
