#pragma once

#include <QImage>
#include <QSize>

#include "log_analysis.h"

namespace loganalysis
{
// Paints one chart to an image for the report. Rendered at a fixed pixel
// size and scaled down by the layout, so the same image is crisp in the
// on-screen view and in the (much higher resolution) PDF.
QImage renderChart(const Chart& chart, const QSize& size = QSize(1500, 620));
}  // namespace loganalysis
