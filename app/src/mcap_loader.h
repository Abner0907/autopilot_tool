#pragma once

#include "log_source.h"
#include <memory>

class QWidget;
class QString;

// Returns null on cancellation or after reporting a read error.
std::unique_ptr<LogSource> loadMcap(QWidget* parent, const QString& path, bool chooseTopics, bool& showHealth);
