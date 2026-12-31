#include "mcap_loader.h"
#include "mcap_parser.h"

#include <QComboBox>
#include <QCheckBox>
#include <QDialog>
#include <QDialogButtonBox>
#include <QFileInfo>
#include <QHeaderView>
#include <QLabel>
#include <QLineEdit>
#include <QMessageBox>
#include <QProgressDialog>
#include <QPushButton>
#include <QSignalBlocker>
#include <QTimer>
#include <QTreeWidget>
#include <QVBoxLayout>
#include <atomic>
#include <chrono>
#include <future>

namespace
{
bool choose(QWidget* parent, const QString& path, McapParser::Options& options, bool& showHealth)
{
  const auto catalog = McapParser::catalog(path, &options.allowIncomplete);
  QDialog dialog(parent);
  dialog.setWindowTitle("Open MCAP - " + QFileInfo(path).fileName());
  auto* layout = new QVBoxLayout(&dialog);
  auto* clock = new QComboBox(&dialog);
  clock->addItems({"Publish time (fall back to log time)", "Log time"});
  layout->addWidget(new QLabel("Time axis", &dialog));
  layout->addWidget(clock);
  auto* video = new QCheckBox("Sync camera images (including unchecked camera topics)", &dialog);
  video->setChecked(true);
  layout->addWidget(video);
  auto* health = new QCheckBox("Show VIO health during playback", &dialog);
  health->setObjectName("importVioHealth");
  health->setToolTip("Include VIO odometry, frontend statistics and stereo annotations when available.");
  layout->addWidget(health);
  auto* tree = new QTreeWidget(&dialog);
  tree->setRootIsDecorated(false);
  tree->setHeaderLabels({"Topic", "Message encoding"});
  tree->header()->setSectionResizeMode(0, QHeaderView::Stretch);
  tree->header()->setStretchLastSection(false);
  tree->header()->setSectionResizeMode(1, QHeaderView::ResizeToContents);
  for (auto it = catalog.begin(); it != catalog.end(); ++it)
  {
    auto* item = new QTreeWidgetItem(tree, {it.key(), it.value()});
    item->setCheckState(0, Qt::Checked);
  }
  auto* filter = new QLineEdit(&dialog);
  filter->setPlaceholderText("Filter topics...");
  filter->setClearButtonEnabled(true);
  layout->addWidget(filter);
  layout->addWidget(tree);
  tree->setVisible(!catalog.isEmpty());
  filter->setVisible(!catalog.isEmpty());
  auto* hint = new QLabel(
      catalog.isEmpty()
          ? "No topic summary. Channels will be discovered while loading."
          : "JSON numeric fields are plotted. Octopus stereo annotations provide frame match counts. Other encodings provide timing only.",
      &dialog);
  if (options.allowIncomplete)
    hint->setText("Incomplete recording. Athena will read complete records only. "
                  "The last part may be missing. The original file will stay unchanged.");
  hint->setWordWrap(true);
  layout->addWidget(hint);
  auto* buttons = new QDialogButtonBox(QDialogButtonBox::Open | QDialogButtonBox::Cancel, &dialog);
  auto* open = buttons->button(QDialogButtonBox::Open);
  layout->addWidget(buttons);
  auto selected = [tree, health]
  {
    QSet<QString> result;
    for (int i = 0; i < tree->topLevelItemCount(); ++i)
    {
      auto* item = tree->topLevelItem(i);
      const auto topic = item->text(0);
      if (item->checkState(0) == Qt::Checked ||
          (health->isChecked() && (topic == "/vio/odom" || topic == "/slam/frontend_stats" ||
                                   topic == "/stereo0/annotations" || topic == "/stereo1/annotations")))
        result.insert(item->text(0));
    }
    return result;
  };
  if (!catalog.isEmpty())
  {
    dialog.resize(550, 510);
    auto* all = buttons->addButton("All", QDialogButtonBox::ActionRole);
    auto* none = buttons->addButton("None", QDialogButtonBox::ActionRole);
    auto updateCount = [open, selected]
    {
      const auto count = selected().size();
      open->setEnabled(count > 0);
      open->setText(QString("Open (%1)").arg(count));
    };
    updateCount();
    QObject::connect(health, &QCheckBox::toggled, &dialog, updateCount);
    auto setAll = [tree, updateCount](Qt::CheckState state)
    {
      const QSignalBlocker blocker(tree);
      for (int i = 0; i < tree->topLevelItemCount(); ++i)
        tree->topLevelItem(i)->setCheckState(0, state);
      updateCount();
    };
    QObject::connect(all, &QPushButton::clicked, &dialog, [=] { setAll(Qt::Checked); });
    QObject::connect(none, &QPushButton::clicked, &dialog, [=] { setAll(Qt::Unchecked); });
    QObject::connect(filter, &QLineEdit::textChanged, &dialog,
                     [tree](const QString& text)
                     {
                       for (int i = 0; i < tree->topLevelItemCount(); ++i)
                       {
                         auto* item = tree->topLevelItem(i);
                         item->setHidden(!item->text(0).contains(text.trimmed(), Qt::CaseInsensitive));
                       }
                     });
    QObject::connect(tree, &QTreeWidget::itemChanged, &dialog, updateCount);
  }
  QObject::connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
  QObject::connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
  if (dialog.exec() != QDialog::Accepted)
    return false;
  options.indexImages = video->isChecked();
  options.useLogTime = clock->currentIndex() == 1;
  options.topics = selected();
  showHealth = health->isChecked();
  if (options.topics.size() == catalog.size())
    options.topics.clear();
  return true;
}
} // namespace

std::unique_ptr<LogSource> loadMcap(QWidget* parent, const QString& path, bool chooseTopics, bool& showHealth)
{
  try
  {
    McapParser::Options options;
    // Allow about 1 GiB of numeric samples for long, high-rate VIO recordings.
    // Keep the smaller budget for 32-bit builds and non-interactive imports.
    if (sizeof(void*) >= 8)
      options.maxNumericCells = 128'000'000;
    options.allowIncomplete = true; // Direct open skips the topic picker.
    if (chooseTopics && !choose(parent, path, options, showHealth))
      return {};
    QProgressDialog dialog("Reading " + QFileInfo(path).fileName(), "Cancel", 0, 100, parent);
    dialog.setWindowTitle("Loading MCAP");
    dialog.setAutoClose(false);
    dialog.setAutoReset(false);
    dialog.setMinimumDuration(0);
    dialog.setMinimumWidth(380);
    std::atomic<int> percent{0};
    std::atomic<bool> stop{false};
    auto job = std::async(std::launch::async,
                          [&]
                          {
                            return std::make_unique<McapParser>(path, options,
                                                                [&](int value)
                                                                {
                                                                  percent = value;
                                                                  return !stop.load();
                                                                });
                          });
    QTimer timer;
    QObject::connect(&timer, &QTimer::timeout, &dialog,
                     [&]
                     {
                       if (job.wait_for(std::chrono::seconds(0)) == std::future_status::ready)
                         dialog.accept();
                       else
                         dialog.setValue(percent.load());
                     });
    QObject::connect(&dialog, &QProgressDialog::canceled, &dialog,
                     [&]
                     {
                       stop = true;
                       dialog.reject();
                     });
    timer.start(80);
    if (dialog.exec() != QDialog::Accepted || stop)
    {
      stop = true;
      return {};
    }
    return job.get();
  }
  catch (const std::exception& e)
  {
    QMessageBox::warning(parent, "MCAP import failed", QString::fromUtf8(e.what()));
    return {};
  }
}
