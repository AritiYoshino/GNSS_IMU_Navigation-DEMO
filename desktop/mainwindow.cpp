#include "mainwindow.h"

#include <QtCharts/QChart>
#include <QtCharts/QChartView>
#include <QtCharts/QLegendMarker>
#include <QtCharts/QLineSeries>
#include <QtCharts/QLogValueAxis>
#include <QtCharts/QScatterSeries>
#include <QtCharts/QValueAxis>
#include <QtWebEngineWidgets/QWebEngineView>
#include <QtWebEngineCore/QWebEngineSettings>
#include <QtWebEngineCore/QWebEngineProfile>

#include <QCloseEvent>
#include <QCheckBox>
#include <QApplication>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QCoreApplication>
#include <QCryptographicHash>
#include <QDataStream>
#include <QDateTime>
#include <QDir>
#include <QElapsedTimer>
#include <QFile>
#include <QFileDialog>
#include <QFileInfo>
#include <QGridLayout>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QLabel>
#include <QMainWindow>
#include <QMessageBox>
#include <QMouseEvent>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QRegularExpression>
#include <QSaveFile>
#include <QSplitter>
#include <QStatusBar>
#include <QStringConverter>
#include <QTableWidget>
#include <QTabWidget>
#include <QSlider>
#include <QTimer>
#include <QTextStream>
#include <QTextCursor>
#include <QVBoxLayout>
#include <QWheelEvent>
#include <QWidget>
#include <QtConcurrent/QtConcurrentRun>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>

namespace {
const QColor kCyan("#00a6d6");
const QColor kViolet("#7c4dff");
const QColor kAmber("#ff9800");
const QColor kRose("#e91e63");
const QColor kGreen("#16a085");
const QColor kBlue("#2979ff");
const QColor kText("#263238");
const QColor kMuted("#60717b");
const QColor kGrid("#d9e0e3");

class InteractiveChartView final : public QChartView {
 public:
  explicit InteractiveChartView(QWidget *parent = nullptr) : QChartView(parent) {
    setMouseTracking(true);
    setCursor(Qt::OpenHandCursor);
  }

 protected:
  void mousePressEvent(QMouseEvent *event) override {
    if (event->button() == Qt::LeftButton && isOverPlot(event->position())) {
      const bool doubleClick = hasLastClick_ && lastClickTimer_.isValid() &&
          lastClickTimer_.elapsed() <= QApplication::doubleClickInterval() &&
          (event->position() - lastClickPosition_).manhattanLength() <= 6.0;
      lastClickPosition_ = event->position();
      lastClickTimer_.restart();
      hasLastClick_ = true;
      if (doubleClick && chart()) {
        panning_ = false;
        chart()->zoomReset();
        event->accept();
        return;
      }
      panning_ = true;
      lastPosition_ = event->position();
      setCursor(Qt::ClosedHandCursor);
      event->accept();
      return;
    }
    QChartView::mousePressEvent(event);
  }

  void mouseMoveEvent(QMouseEvent *event) override {
    if (panning_ && chart()) {
      const QPointF delta = event->position() - lastPosition_;
      chart()->scroll(-delta.x(), delta.y());
      lastPosition_ = event->position();
      event->accept();
      return;
    }
    QChartView::mouseMoveEvent(event);
  }

  void mouseReleaseEvent(QMouseEvent *event) override {
    if (panning_ && event->button() == Qt::LeftButton) {
      panning_ = false;
      setCursor(Qt::OpenHandCursor);
      event->accept();
      return;
    }
    QChartView::mouseReleaseEvent(event);
  }

  void mouseDoubleClickEvent(QMouseEvent *event) override {
    if (event->button() == Qt::LeftButton && chart()) {
      chart()->zoomReset();
      event->accept();
      return;
    }
    QChartView::mouseDoubleClickEvent(event);
  }

  void wheelEvent(QWheelEvent *event) override {
    if (chart() && isOverPlot(event->position())) {
      chart()->zoom(event->angleDelta().y() > 0 ? 1.2 : 1.0 / 1.2);
      event->accept();
      return;
    }
    QChartView::wheelEvent(event);
  }

 private:
  bool isOverPlot(const QPointF &position) const {
    return chart() && chart()->plotArea().contains(chart()->mapToScene(position.toPoint()));
  }

  bool panning_ = false;
  bool hasLastClick_ = false;
  QElapsedTimer lastClickTimer_;
  QPointF lastPosition_;
  QPointF lastClickPosition_;
};

void enableChartInteractions(QChart *chart) {
  chart->legend()->setVisible(true);
  chart->legend()->setAlignment(Qt::AlignBottom);
  for (QLegendMarker *marker : chart->legend()->markers()) {
    auto *series = qobject_cast<QLineSeries *>(marker->series());
    if (!series) continue;
    const QColor activeColor = marker->labelBrush().color();
    const QPen activePen = series->pen();
    QObject::connect(marker, &QLegendMarker::clicked, chart, [marker, series, activeColor, activePen]() {
      const bool enabled = series->pen().style() == Qt::NoPen;
      series->setPen(enabled ? activePen : QPen(Qt::NoPen));
      marker->setLabelBrush(QBrush(enabled ? activeColor : QColor("#aeb8bf")));
    });
  }
}

QWidget *makeMetric(const QString &title, QLabel **value, QWidget *parent) {
  auto *box = new QFrame(parent);
  box->setObjectName("metricCard");
  auto *layout = new QVBoxLayout(box);
  layout->setContentsMargins(16, 12, 16, 12);
  auto *label = new QLabel(title, box);
  label->setObjectName("metricTitle");
  *value = new QLabel("--", box);
  (*value)->setObjectName("metricValue");
  layout->addWidget(label);
  layout->addWidget(*value);
  return box;
}

void styleChart(QChart *chart, const QString &title) {
  chart->setTitle(title);
  chart->setTitleBrush(kText);
  chart->setBackgroundBrush(QBrush(QColor("#ffffff")));
  chart->setPlotAreaBackgroundBrush(QBrush(QColor("#f7f9fa")));
  chart->setPlotAreaBackgroundVisible(true);
  chart->legend()->setLabelColor(kMuted);
}

void styleAxes(QChart *chart, QLineSeries *series, const QString &unit) {
  auto *axisX = new QValueAxis(chart);
  auto *axisY = new QValueAxis(chart);
  axisX->setTitleText("时间 (s)");
  axisY->setTitleText(unit);
  axisX->setLabelsColor(kMuted);
  axisY->setLabelsColor(kMuted);
  axisX->setTitleBrush(kMuted);
  axisY->setTitleBrush(kMuted);
  axisX->setGridLineColor(kGrid);
  axisY->setGridLineColor(kGrid);
  chart->addAxis(axisX, Qt::AlignBottom);
  chart->addAxis(axisY, Qt::AlignLeft);
  series->attachAxis(axisX);
  series->attachAxis(axisY);
}
}  // namespace

MainWindow::MainWindow(QWidget *parent) : QMainWindow(parent) {
  setWindowTitle("NAVSIM / GNSS-INS 组合导航分析平台");
  resize(1380, 900);
  setStyleSheet(R"(
    QMainWindow, QWidget { background: #f3f5f6; color: #263238; font-family: "Segoe UI", "Microsoft YaHei"; }
    QGroupBox { background: #ffffff; border: 1px solid #cbd2d7; border-radius: 6px; margin-top: 10px; padding-top: 8px; }
    QGroupBox::title { color: #4b5962; subcontrol-origin: margin; left: 10px; padding: 0 4px; }
    QComboBox { background: #ffffff; border: 1px solid #aeb8bf; border-radius: 4px; padding: 6px 9px; color: #263238; }
    QComboBox:hover { border-color: #607d8b; }
    QPushButton { background: #546e7a; border: 0; border-radius: 4px; padding: 8px 16px; color: white; font-weight: 600; }
    QPushButton:hover { background: #455a64; }
    QPushButton:disabled { background: #c5ccd1; color: #78909c; }
    QTabWidget::pane { border: 1px solid #cbd2d7; border-radius: 5px; background: #ffffff; }
    QTabBar::tab { background: #e7ebed; color: #60717b; padding: 9px 18px; }
    QTabBar::tab:selected { background: #ffffff; color: #263238; border-bottom: 2px solid #607d8b; }
    QTableWidget { background: #ffffff; alternate-background-color: #f0f3f4; border: 1px solid #cbd2d7; gridline-color: #d8dee2; }
    QHeaderView::section { background: #e5eaed; color: #37474f; padding: 8px; border: 0; font-weight: 600; }
    QPlainTextEdit { background: #ffffff; color: #37474f; border: 1px solid #cbd2d7; font-family: Consolas, monospace; }
    #brand { color: #263238; font-size: 21px; font-weight: 700; }
    #subtitle { color: #71808a; font-size: 11px; }
    #metricCard { background: #ffffff; border: 1px solid #cbd2d7; border-radius: 7px; }
    #metricTitle { color: #60717b; font-size: 12px; }
    #metricValue { color: #263238; font-size: 24px; font-weight: 700; }
    #status { color: #60717b; padding: 3px 8px; }
  )");

  auto *root = new QWidget(this);
  auto *rootLayout = new QVBoxLayout(root);
  rootLayout->setContentsMargins(18, 14, 18, 12);
  rootLayout->setSpacing(12);

  auto *header = new QHBoxLayout();
  auto *brandBox = new QVBoxLayout();
  auto *brand = new QLabel("NAVSIM  /  ANALYSIS STUDIO", root);
  brand->setObjectName("brand");
  auto *subtitle = new QLabel("GNSS / INS 组合导航实验分析平台", root);
  subtitle->setObjectName("subtitle");
  brandBox->addWidget(brand);
  brandBox->addWidget(subtitle);
  header->addLayout(brandBox);
  header->addStretch();
  datasetCombo_ = new QComboBox(root);
  datasetCombo_->addItem("KF-GINS / Leador-A15", "kf_data");
  datasetCombo_->addItem("i2NAV / Awesome GINS", "i2nav");
  datasetCombo_->addItem("重庆山区 / AlgoT1-3", "chongqing_data");
  auto *controls = new QWidget(root);
  auto *controlLayout = new QHBoxLayout(controls);
  controlLayout->setContentsMargins(0, 0, 0, 0);
  controlLayout->setSpacing(6);
  auto addField = [&](const QString &label, QComboBox *combo, int width) {
    controlLayout->addWidget(new QLabel(label, controls));
    combo->setMinimumWidth(width);
    combo->setMaximumWidth(width);
    controlLayout->addWidget(combo);
  };
  addField("数据集", datasetCombo_, 190);
  imuCombo_ = new QComboBox(root);
  addField("IMU", imuCombo_, 145);
  modeCombo_ = new QComboBox(root);
  modeCombo_->addItem("松组合 EKF", "ekf");
  modeCombo_->addItem("惯导 INS", "ins");
  modeCombo_->addItem("全部算法", "both");
  addField("模式", modeCombo_, 125);
  controlLayout->addWidget(new QLabel("GNSS 融合间隔", controls));
  gnssIntervalSpin_ = new QDoubleSpinBox(controls);
  gnssIntervalSpin_->setRange(0.1, 3600.0);
  gnssIntervalSpin_->setDecimals(1);
  gnssIntervalSpin_->setSingleStep(1.0);
  gnssIntervalSpin_->setValue(1.0);
  gnssIntervalSpin_->setSuffix(" s");
  gnssIntervalSpin_->setToolTip("每隔多久使用一次 GNSS 观测修正 EKF；原始 GNSS 文件不会被修改。");
  gnssIntervalSpin_->setMinimumWidth(82);
  controlLayout->addWidget(gnssIntervalSpin_);
  runButton_ = new QPushButton("运行实验", controls);
  runButton_->setMinimumWidth(110);
  controlLayout->addWidget(runButton_);
  header->addWidget(controls);
  rootLayout->addLayout(header);

  auto *tabs = new QTabWidget(root);
  rootLayout->addWidget(tabs, 1);

  auto *overview = new QWidget(tabs);
  auto *overviewLayout = new QVBoxLayout(overview);
  auto *metrics = new QHBoxLayout();
  metrics->addWidget(makeMetric("水平位置 RMS", &horValue_, overview));
  metrics->addWidget(makeMetric("三维位置 RMS", &pos3dValue_, overview));
  metrics->addWidget(makeMetric("水平速度 RMS", &velValue_, overview));
  metrics->addWidget(makeMetric("航向角误差 RMS", &yawValue_, overview));
  overviewLayout->addLayout(metrics);
  auto *trajectoryGroup = new QGroupBox("轨迹仿真 / WGS84 经纬度", overview);
  auto *trajectoryLayout = new QVBoxLayout(trajectoryGroup);
  auto *playback = new QHBoxLayout();
  playButton_ = new QPushButton("播放", trajectoryGroup);
  timeSlider_ = new QSlider(Qt::Horizontal, trajectoryGroup);
  timeSlider_->setMinimum(0);
  timeSlider_->setMaximum(0);
  timeLabel_ = new QLabel("00:00 / 00:00", trajectoryGroup);
  showTruth_ = new QCheckBox("Truth", trajectoryGroup);
  showTruth_->setChecked(true);
  showGnss_ = new QCheckBox("GNSS", trajectoryGroup);
  showGnss_->setChecked(true);
  playback->addWidget(playButton_);
  playback->addWidget(timeSlider_, 1);
  playback->addWidget(timeLabel_);
  playback->addSpacing(12);
  trajectoryLayout->addLayout(playback);
  auto *mapTabs = new QTabWidget(trajectoryGroup);
  auto *profile = QWebEngineProfile::defaultProfile();
  const QString webCache = QDir(projectDirectory()).filePath("out/cache/webengine");
  QDir().mkpath(webCache);
  profile->setCachePath(webCache);
  profile->setPersistentStoragePath(webCache);
  profile->setPersistentCookiesPolicy(QWebEngineProfile::ForcePersistentCookies);
  mapView_ = new QWebEngineView(mapTabs);
  mapView_->setContextMenuPolicy(Qt::NoContextMenu);
  mapView_->settings()->setAttribute(QWebEngineSettings::LocalContentCanAccessRemoteUrls, true);
  map2dView_ = new QWebEngineView(mapTabs);
  map2dView_->setContextMenuPolicy(Qt::NoContextMenu);
  map2dView_->settings()->setAttribute(QWebEngineSettings::LocalContentCanAccessRemoteUrls, true);
  mapTabs->addTab(map2dView_, "二维卫星仿真");
  mapTabs->addTab(mapView_, "三维 WGS84 地球");
  trajectoryChart_ = new QChartView(trajectoryGroup);
  trajectoryChart_->setVisible(false);
  trajectoryLayout->addWidget(mapTabs);
  overviewLayout->addWidget(trajectoryGroup, 1);
  tabs->addTab(overview, "总览");

  auto *summary = new QWidget(tabs);
  auto *summaryLayout = new QVBoxLayout(summary);
  auto *summaryGroup = new QGroupBox("实验总结", summary);
  auto *summaryGroupLayout = new QVBoxLayout(summaryGroup);
  summaryTable_ = new QTableWidget(summaryGroup);
  summaryTable_->setEditTriggers(QAbstractItemView::NoEditTriggers);
  summaryTable_->setAlternatingRowColors(true);
  summaryTable_->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
  summaryTable_->verticalHeader()->setVisible(false);
  summaryGroupLayout->addWidget(summaryTable_);
  summaryLayout->addWidget(summaryGroup);
  tabs->addTab(summary, "实验总结");

  auto *charts = new QWidget(tabs);
  auto *chartLayout = new QVBoxLayout(charts);
  chartLayout->setContentsMargins(8, 8, 8, 8);
  auto *chartToolbar = new QHBoxLayout();
  auto *interactionHint = new QLabel("图例可点击显示/隐藏变量；在绘图区按住左键拖动，滚轮缩放，双击复位", charts);
  interactionHint->setObjectName("subtitle");
  auto *exportChartButton = new QPushButton("导出当前图表 PNG", charts);
  chartToolbar->addWidget(interactionHint);
  chartToolbar->addStretch();
  chartToolbar->addWidget(exportChartButton);
  chartLayout->addLayout(chartToolbar);
  analysisTabs_ = new QTabWidget(charts);
  positionChart_ = new InteractiveChartView(analysisTabs_);
  velocityChart_ = new InteractiveChartView(analysisTabs_);
  attitudeChart_ = new InteractiveChartView(analysisTabs_);
  allanChart_ = new InteractiveChartView(analysisTabs_);
  for (auto *view : {positionChart_, velocityChart_, attitudeChart_, allanChart_}) {
    view->setRenderHint(QPainter::Antialiasing);
    view->setMinimumHeight(310);
  }
  analysisTabs_->addTab(positionChart_, "位置误差");
  analysisTabs_->addTab(velocityChart_, "速度误差");
  analysisTabs_->addTab(attitudeChart_, "姿态误差");
  analysisTabs_->addTab(allanChart_, "Allan 方差");
  chartLayout->addWidget(analysisTabs_);
  tabs->addTab(charts, "误差分析");

  auto *logs = new QWidget(tabs);
  auto *logLayout = new QVBoxLayout(logs);
  logEdit_ = new QPlainTextEdit(logs);
  logEdit_->setReadOnly(true);
  logLayout->addWidget(logEdit_);
  tabs->addTab(logs, "运行日志");

  setCentralWidget(root);
  statusLabel_ = new QLabel("就绪", this);
  statusLabel_->setObjectName("status");
  statusBar()->addPermanentWidget(statusLabel_, 1);

  process_ = new QProcess(this);
  process_->setProcessChannelMode(QProcess::MergedChannels);
  referenceWatcher_ = new QFutureWatcher<ReferenceTracks>(this);
  allanWatcher_ = new QFutureWatcher<AllanData>(this);
  playbackTimer_ = new QTimer(this);
  playbackTimer_->setInterval(60);
  connect(runButton_, &QPushButton::clicked, this, &MainWindow::runExperiment);
  connect(datasetCombo_, qOverload<int>(&QComboBox::currentIndexChanged), this, &MainWindow::datasetChanged);
  connect(imuCombo_, qOverload<int>(&QComboBox::currentIndexChanged), this, &MainWindow::selectionChanged);
  connect(modeCombo_, qOverload<int>(&QComboBox::currentIndexChanged), this, &MainWindow::selectionChanged);
  connect(process_, &QProcess::readyReadStandardOutput, this, &MainWindow::readProcessOutput);
  connect(process_, qOverload<int, QProcess::ExitStatus>(&QProcess::finished), this, &MainWindow::processFinished);
  connect(process_, &QProcess::errorOccurred, this, &MainWindow::processError);
  connect(referenceWatcher_, &QFutureWatcher<ReferenceTracks>::finished,
          this, &MainWindow::referenceTracksReady);
  connect(allanWatcher_, &QFutureWatcher<AllanData>::finished, this, [this]() {
    const AllanData data = allanWatcher_->result();
    allanCache_.insert(computingAllanPath_, data);
    if (computingAllanPath_ == requestedAllanPath_) {
      updateAllanChart(data);
      setStatus("数据集已加载");
    } else {
      // QFutureWatcher may still report itself as running while emitting
      // finished. Queue the replacement request for the next event loop.
      QTimer::singleShot(0, this, [this]() { requestAllanChart(); });
    }
  });
  connect(timeSlider_, &QSlider::valueChanged, this, &MainWindow::timeChanged);
  connect(playButton_, &QPushButton::clicked, this, &MainWindow::togglePlayback);
  connect(exportChartButton, &QPushButton::clicked, this, &MainWindow::exportActiveChart);
  connect(playbackTimer_, &QTimer::timeout, this, [this]() {
    if (timeSlider_->value() >= timeSlider_->maximum()) {
      playbackTimer_->stop();
      playButton_->setText("播放");
      return;
    }
    timeSlider_->setValue(timeSlider_->value() + 1);
  });
  connect(showTruth_, &QCheckBox::toggled, this, &MainWindow::updateTrajectoryChart);
  connect(showGnss_, &QCheckBox::toggled, this, &MainWindow::updateTrajectoryChart);
  setStatus("正在加载数据集...");
  QTimer::singleShot(0, this, [this]() { loadDataset(); });
}

MainWindow::~MainWindow() = default;

QString MainWindow::projectDirectory() const {
  QDir dir(QCoreApplication::applicationDirPath());
  for (int i = 0; i < 6; ++i) {
    if (QFileInfo::exists(dir.filePath("config/imus.json"))) return dir.absolutePath();
    if (!dir.cdUp()) break;
  }
  return QDir::currentPath();
}

QString MainWindow::resultsDirectory() const {
  return QDir(projectDirectory()).filePath("results/" + datasetCombo_->currentData().toString());
}

QString MainWindow::selectedImu() const { return imuCombo_->currentText(); }
QString MainWindow::selectedMode() const { return modeCombo_->currentData().toString(); }

QString MainWindow::resultFile(const QString &suffix) const {
  return QDir(resultsDirectory()).filePath(selectedImu() + "_" + selectedMode() + suffix);
}

QString MainWindow::imuDataPath() const {
  if (datasetCombo_->currentData().toString() == "kf_data") {
    return QDir(projectDirectory()).filePath("data/KF_data/Leador-A15.txt");
  }
  if (datasetCombo_->currentData().toString() == "chongqing_data") {
    return QDir(projectDirectory()).filePath("data/ChongQingData/20240417_143143.algoimua");
  }
  const QString imu = selectedImu();
  return QDir(projectDirectory()).filePath("data/" + imu + "/" + imu + "/" + imu + "/" + imu + ".txt");
}

MainWindow::CsvData MainWindow::readCsv(const QString &path) const {
  CsvData data;
  QFile file(path);
  if (!file.open(QIODevice::ReadOnly | QIODevice::Text)) return data;
  QTextStream stream(&file);
  stream.setEncoding(QStringConverter::Utf8);
  if (stream.atEnd()) return data;
  QStringList headers = stream.readLine().split(',');
  for (int i = 0; i < headers.size(); ++i) {
    headers[i] = headers[i].trimmed();
    if (i == 0) headers[i].remove(QChar::ByteOrderMark);
    data.columns.insert(headers[i], {});
    data.strings.insert(headers[i], {});
  }
  while (!stream.atEnd()) {
    const QStringList values = stream.readLine().split(',');
    for (int i = 0; i < headers.size() && i < values.size(); ++i) {
      const QString raw = values[i].trimmed();
      data.strings[headers[i]].append(raw);
      bool ok = false;
      const double value = raw.toDouble(&ok);
      data.columns[headers[i]].append(ok ? value : 0.0);
    }
  }
  return data;
}

QVector<double> MainWindow::numericColumn(const CsvData &data, const QString &name) const {
  return data.columns.value(name);
}

QVector<QPointF> MainWindow::readSpaceTrack(const QString &path, bool truth) const {
  QVector<QPointF> points;
  QFile file(path);
  if (!file.open(QIODevice::ReadOnly | QIODevice::Text)) return points;
  const int decimation = truth ? 200 : 1;
  if (truth) {
    const qint64 size = file.size();
    uchar *mapped = file.map(0, size);
    if (!mapped) return points;
    qint64 start = 0;
    int lineIndex = 0;
    while (start < size) {
      qint64 end = start;
      while (end < size && mapped[end] != '\n') ++end;
      if (lineIndex++ % decimation == 0) {
        const QByteArray row(reinterpret_cast<const char *>(mapped + start), static_cast<int>(end - start));
        const QList<QByteArray> fields = row.simplified().split(' ');
        if (fields.size() > 3) {
          bool latOk = false, lonOk = false;
          const double lat = fields[2].toDouble(&latOk);
          const double lon = fields[3].toDouble(&lonOk);
          if (latOk && lonOk) points.append(QPointF(lon, lat));
        }
      }
      start = end + 1;
    }
    file.unmap(mapped);
    return points;
  }
  QTextStream stream(&file);
  stream.setEncoding(QStringConverter::Utf8);
  int lineIndex = 0;
  while (!stream.atEnd()) {
    const QStringList fields = stream.readLine().trimmed().split(
        QRegularExpression("\\s+"), Qt::SkipEmptyParts);
    if (lineIndex++ % decimation != 0) continue;
    const int latIndex = truth ? 2 : 1;
    const int lonIndex = truth ? 3 : 2;
    if (fields.size() <= lonIndex) continue;
    bool latOk = false;
    bool lonOk = false;
    const double lat = fields[latIndex].toDouble(&latOk);
    const double lon = fields[lonIndex].toDouble(&lonOk);
    if (latOk && lonOk) points.append(QPointF(lon, lat));
  }
  return points;
}

QVector<QPointF> MainWindow::readCachedSpaceTrack(const QString &path, bool truth) const {
  QFile source(path);
  if (!source.open(QIODevice::ReadOnly)) return {};
  const QByteArray key = QCryptographicHash::hash(
      QFileInfo(path).absoluteFilePath().toUtf8(), QCryptographicHash::Sha1).toHex().left(16);
  const QString cacheDir = QDir(projectDirectory()).filePath("out/cache");
  QDir().mkpath(cacheDir);
  const QString cachePath = QDir(cacheDir).filePath(QString("track_%1.bin").arg(QString::fromLatin1(key)));
  const qint64 sourceSize = source.size();
  const qint64 sourceTime = QFileInfo(source).lastModified().toMSecsSinceEpoch();

  QFile cache(cachePath);
  if (cache.open(QIODevice::ReadOnly)) {
    QDataStream header(&cache);
    header.setByteOrder(QDataStream::LittleEndian);
    quint32 magic = 0, count = 0;
    qint64 cachedSize = 0, cachedTime = 0;
    header >> magic >> cachedSize >> cachedTime >> count;
    const qint64 dataOffset = cache.pos();
    if (magic == 0x4E415654 && cachedSize == sourceSize && cachedTime == sourceTime &&
        count < 10000000 && cache.size() >= dataOffset + static_cast<qint64>(count) * sizeof(QPointF)) {
      uchar *mapped = cache.map(dataOffset, static_cast<qint64>(count) * sizeof(QPointF));
      if (mapped) {
        QVector<QPointF> result;
        result.resize(static_cast<int>(count));
        std::memcpy(result.data(), mapped, static_cast<size_t>(count) * sizeof(QPointF));
        cache.unmap(mapped);
        return result;
      }
    }
  }

  const QVector<QPointF> points = readSpaceTrack(path, truth);
  QSaveFile output(cachePath);
  if (output.open(QIODevice::WriteOnly)) {
    QDataStream header(&output);
    header.setByteOrder(QDataStream::LittleEndian);
    header << quint32(0x4E415654) << sourceSize << sourceTime << quint32(points.size());
    output.write(reinterpret_cast<const char *>(points.constData()),
                 static_cast<qint64>(points.size()) * sizeof(QPointF));
    output.commit();
  }
  return points;
}

void MainWindow::loadDataset() {
  const CsvData summary = readCsv(QDir(resultsDirectory()).filePath("summary.csv"));
  const QString previousImu = selectedImu();
  QStringList imus;
  for (const QString &imu : summary.strings.value("imu")) {
    if (!imu.isEmpty() && !imus.contains(imu)) imus.append(imu);
  }
  imuCombo_->blockSignals(true);
  imuCombo_->clear();
  imuCombo_->addItems(imus);
  const int previousIndex = imuCombo_->findText(previousImu);
  if (previousIndex >= 0) imuCombo_->setCurrentIndex(previousIndex);
  imuCombo_->blockSignals(false);
  updateSummaryTable(summary);
  updateMetricCards(summary);
  updateCharts();
  if (mapDataset_ != datasetCombo_->currentData().toString()) startReferenceTrackLoad();
  setStatus(imus.isEmpty() ? "未找到结果数据" : "数据集已加载");
}

void MainWindow::updateSummaryTable(const CsvData &summary) {
  const QStringList columns = {"imu", "mode", "posHor_rms_m", "pos3d_rms_m", "velN_rms_ms", "velE_rms_ms", "yaw_rms_deg"};
  const QStringList labels = {"IMU", "模式", "水平位置 RMS (m)", "三维位置 RMS (m)", "北向速度 RMS", "东向速度 RMS", "航向角 RMS (deg)"};
  summaryTable_->clear();
  summaryTable_->setColumnCount(columns.size());
  summaryTable_->setHorizontalHeaderLabels(labels);
  const int rows = summary.columns.value("imu").size();
  summaryTable_->setRowCount(rows);
  for (int row = 0; row < rows; ++row) {
    summaryTable_->setItem(row, 0, new QTableWidgetItem(summary.strings.value("imu").value(row)));
    const QString mode = summary.strings.value("mode").value(row);
    const QString modeLabel = mode == "ekf" ? "松组合 EKF" : (mode == "ins" ? "惯导 INS" : mode);
    summaryTable_->setItem(row, 1, new QTableWidgetItem(modeLabel));
    for (int col = 2; col < columns.size(); ++col) {
      summaryTable_->setItem(row, col, new QTableWidgetItem(QString::number(summary.columns.value(columns[col]).value(row), 'f', 4)));
    }
  }
  summaryTable_->resizeColumnsToContents();
}

void MainWindow::updateMetricCards(const CsvData &summary) {
  const auto imus = summary.strings.value("imu");
  const auto modes = summary.strings.value("mode");
  for (int i = 0; i < imus.size(); ++i) {
    if (imus[i] != selectedImu() || modes.value(i) != selectedMode()) continue;
    auto format = [](double value) { return std::abs(value) >= 1000 ? QString::number(value / 1000.0, 'f', 2) + " km" : QString::number(value, 'f', 3) + " m"; };
    horValue_->setText(format(summary.columns.value("posHor_rms_m").value(i)));
    pos3dValue_->setText(format(summary.columns.value("pos3d_rms_m").value(i)));
    const double vel = std::hypot(summary.columns.value("velN_rms_ms").value(i), summary.columns.value("velE_rms_ms").value(i));
    velValue_->setText(QString::number(vel, 'f', 3) + " m/s");
    yawValue_->setText(QString::number(summary.columns.value("yaw_rms_deg").value(i), 'f', 3) + " deg");
    return;
  }
  for (auto *label : {horValue_, pos3dValue_, velValue_, yawValue_}) label->setText("--");
}

void MainWindow::updateCharts() {
  const CsvData error = readCsv(resultFile("_error.csv"));
  const QVector<double> time = numericColumn(error, "t_sow");
  auto makeErrorChart = [&](const QString &title, const QString &unit, const QStringList &names, const QList<QColor> &colors) {
    auto *chart = new QChart();
    styleChart(chart, title);
    auto *axisX = new QValueAxis(chart);
    auto *axisY = new QValueAxis(chart);
    axisX->setTitleText("时间 (s)");
    axisY->setTitleText(unit);
    axisX->setLabelsColor(kMuted);
    axisY->setLabelsColor(kMuted);
    axisX->setTitleBrush(kMuted);
    axisY->setTitleBrush(kMuted);
    axisX->setGridLineColor(kGrid);
    axisY->setGridLineColor(kGrid);
    double xMin = 0.0, xMax = 1.0, yMin = 0.0, yMax = 0.0;
    for (int n = 0; n < names.size(); ++n) {
      auto *series = new QLineSeries(chart);
      series->setName(names[n]);
      series->setColor(colors[n]);
      const QVector<double> values = numericColumn(error, names[n]);
      const int count = std::min(time.size(), values.size());
      const double t0 = time.isEmpty() ? 0.0 : time.first();
      for (int i = 0; i < count; ++i) {
        const double x = time[i] - t0;
        series->append(x, values[i]);
        xMax = std::max(xMax, x);
        yMin = std::min(yMin, values[i]);
        yMax = std::max(yMax, values[i]);
      }
      chart->addSeries(series);
    }
    const double yPadding = std::max(1e-6, (yMax - yMin) * 0.08);
    axisX->setRange(xMin, xMax);
    axisY->setRange(yMin - yPadding, yMax + yPadding);
    chart->addAxis(axisX, Qt::AlignBottom);
    chart->addAxis(axisY, Qt::AlignLeft);
    for (auto *series : chart->series()) {
      series->attachAxis(axisX);
      series->attachAxis(axisY);
    }
    enableChartInteractions(chart);
    return chart;
  };
  positionChart_->setChart(makeErrorChart("位置误差", "m", {"dN_m", "dE_m", "dD_m"}, {kCyan, kViolet, kAmber}));
  velocityChart_->setChart(makeErrorChart("速度误差", "m/s", {"dVn_ms", "dVe_ms", "dVd_ms"}, {kCyan, kViolet, kAmber}));
  attitudeChart_->setChart(makeErrorChart("姿态误差", "deg", {"dRoll_deg", "dPitch_deg", "dYaw_deg"}, {kRose, kGreen, kBlue}));

  requestAllanChart();

  QString trajectoryPath = resultFile(".csv");
  if (!QFileInfo::exists(trajectoryPath) && selectedMode() == "both") {
    trajectoryPath = QDir(resultsDirectory()).filePath(selectedImu() + "_ekf.csv");
  }
  const CsvData trajectory = readCsv(trajectoryPath);
  const auto lats = numericColumn(trajectory, "lat_deg");
  const auto lons = numericColumn(trajectory, "lon_deg");
  trajectoryPoints_.clear();
  for (int i = 0; i < std::min(lats.size(), lons.size()); ++i) {
    trajectoryPoints_.append(QPointF(lons[i], lats[i]));
  }
  const QString dataset = datasetCombo_->currentData().toString();
  const QString truthPath = QDir(projectDirectory()).filePath(
      dataset == "kf_data" ? "data/KF_data/truth.nav"
                            : "data/ICM20602/ICM20602/ICM20602/truth.nav");
  const QString gnssPath = QDir(projectDirectory()).filePath(
      dataset == "kf_data" ? "data/KF_data/GNSS-RTK.txt"
                            : "data/GNSS RTK/GNSS_RTK.pos/GNSS_RTK.pos");
  Q_UNUSED(truthPath);
  Q_UNUSED(gnssPath);
  const auto loadResultTrack = [&](const QString &mode) {
    const QString path = QDir(resultsDirectory()).filePath(selectedImu() + "_" + mode + ".csv");
    const CsvData track = readCsv(path);
    const auto lat = numericColumn(track, "lat_deg");
    const auto lon = numericColumn(track, "lon_deg");
    QVector<QPointF> result;
    for (int i = 0; i < std::min(lat.size(), lon.size()); ++i) result.append(QPointF(lon[i], lat[i]));
    return result;
  };
  ekfPoints_ = loadResultTrack("ekf");
  timeSlider_->setMaximum(trajectoryPoints_.isEmpty() ? 0 : static_cast<int>(trajectoryPoints_.size() - 1));
  timeSlider_->setValue(0);
  updateTrajectoryChart();
  if (mapsInitialized_) updateMapTrack();
}

void MainWindow::requestAllanChart() {
  requestedAllanPath_ = imuDataPath();
  if (allanCache_.contains(requestedAllanPath_)) {
    updateAllanChart(allanCache_.value(requestedAllanPath_));
    return;
  }
  if (allanWatcher_->isRunning()) return;

  computingAllanPath_ = requestedAllanPath_;
  setStatus("正在后台计算 Allan 方差...");
  allanWatcher_->setFuture(QtConcurrent::run([path = computingAllanPath_]() {
    AllanData data;
    struct Samples { QVector<double> time; QVector<double> values[6]; } samples;
    QFile file(path);
    if (file.open(QIODevice::ReadOnly | QIODevice::Text)) {
      QTextStream stream(&file);
      constexpr double kInitialAllanSeconds = 27.0 * 60.0;
      while (!stream.atEnd()) {
        const QStringList fields = stream.readLine().trimmed().split(QRegularExpression("\\s+"), Qt::SkipEmptyParts);
        if (fields.size() < 7) continue;
        bool ok = false;
        const double time = fields[0].toDouble(&ok);
        if (!ok) continue;
        double row[6];
        bool valid = true;
        for (int i = 0; i < 6; ++i) { row[i] = fields[i + 1].toDouble(&ok); valid = valid && ok; }
        if (!valid) continue;
        samples.time.append(time);
        for (int i = 0; i < 6; ++i) samples.values[i].append(row[i]);
        if (samples.time.size() > 1 && samples.time.last() - samples.time.first() >= kInitialAllanSeconds) break;
      }
    }
    if (samples.time.size() > 1) {
      data.dt = (samples.time.last() - samples.time.first()) / (samples.time.size() - 1);
    }
    if (data.dt <= 0.0) data.dt = 0.005;
    double minimum = std::numeric_limits<double>::max();
    double maximum = 0.0;
    constexpr double kRadToDegPerHour = 180.0 / 3.14159265358979323846 * 3600.0;
    for (int axis = 0; axis < 6; ++axis) {
      const QVector<double> &increments = samples.values[axis];
      if (increments.size() < 8) continue;
      const double scale = axis < 3 ? kRadToDegPerHour : 1.0;
      QVector<double> rates;
      rates.reserve(increments.size());
      for (const double value : increments) rates.append(value / data.dt * scale);
      const int maxCluster = std::max(1, static_cast<int>(rates.size() / 2));
      int previous = 0;
      for (int k = 0; ; ++k) {
        const int cluster = std::min(maxCluster, std::max(1, static_cast<int>(std::round(std::pow(1.45, k)))));
        if (cluster == previous) continue;
        previous = cluster;
        const int clusters = rates.size() / cluster;
        if (clusters < 2 || cluster == maxCluster) break;
        QVector<double> means(clusters);
        for (int block = 0; block < clusters; ++block) {
          double sum = 0.0;
          for (int i = 0; i < cluster; ++i) sum += rates[block * cluster + i];
          means[block] = sum / cluster;
        }
        double squaredDiff = 0.0;
        for (int i = 0; i + 1 < means.size(); ++i) squaredDiff += std::pow(means[i + 1] - means[i], 2.0);
        const double deviation = std::sqrt(squaredDiff / (2.0 * (means.size() - 1)));
        if (deviation > 0.0 && std::isfinite(deviation)) {
          data.series[axis].append(QPointF(cluster * data.dt, deviation));
          minimum = std::min(minimum, deviation);
          maximum = std::max(maximum, deviation);
        }
      }
    }
    if (maximum > 0.0) { data.minimum = minimum; data.maximum = maximum; }
    return data;
  }));
}

void MainWindow::updateAllanChart(const AllanData &data) {
  auto *chart = new QChart();
  styleChart(chart, "Allan 偏差（原始 IMU 增量数据）");
  const QStringList names = {"陀螺 X", "陀螺 Y", "陀螺 Z", "加计 X", "加计 Y", "加计 Z"};
  const QList<QColor> colors = {kRose, kViolet, kBlue, kAmber, kGreen, kCyan};
  for (int i = 0; i < names.size(); ++i) {
    auto *series = new QLineSeries(chart);
    series->setName(names[i]);
    series->setColor(colors[i]);
    series->replace(data.series[i]);
    chart->addSeries(series);
  }
  auto *axisX = new QLogValueAxis(chart);
  auto *axisY = new QLogValueAxis(chart);
  axisX->setTitleText("平均时间 τ (s)");
  axisY->setTitleText("Allan 偏差（陀螺：deg/h；加计：m/s²）");
  axisX->setBase(10.0); axisY->setBase(10.0);
  axisX->setRange(data.dt, std::max(data.dt * 10.0, 27.0 * 60.0));
  axisY->setRange(data.minimum / 1.8, data.maximum * 1.8);
  for (auto *axis : {static_cast<QAbstractAxis *>(axisX), static_cast<QAbstractAxis *>(axisY)}) {
    axis->setLabelsColor(kMuted);
    axis->setTitleBrush(kMuted);
    axis->setGridLineColor(kGrid);
  }
  chart->addAxis(axisX, Qt::AlignBottom);
  chart->addAxis(axisY, Qt::AlignLeft);
  for (auto *series : chart->series()) { series->attachAxis(axisX); series->attachAxis(axisY); }
  enableChartInteractions(chart);
  allanChart_->setChart(chart);
}

void MainWindow::startReferenceTrackLoad() {
  const QString dataset = datasetCombo_->currentData().toString();
  const QString truthPath = QDir(projectDirectory()).filePath(
      dataset == "kf_data" ? "data/KF_data/truth.nav"
                            : "data/ICM20602/ICM20602/ICM20602/truth.nav");
  const QString gnssPath = QDir(projectDirectory()).filePath(
      dataset == "kf_data" ? "data/KF_data/GNSS-RTK.txt"
                            : "data/GNSS RTK/GNSS_RTK.pos/GNSS_RTK.pos");
  if (referenceWatcher_->isRunning()) return;
  mapsInitialized_ = false;
  mapDataset_ = dataset;
  setStatus("正在后台加载轨迹...");
  referenceWatcher_->setFuture(QtConcurrent::run([this, truthPath, gnssPath]() {
    ReferenceTracks result;
    result.truth = readCachedSpaceTrack(truthPath, true);
    result.gnss = readCachedSpaceTrack(gnssPath, false);
    return result;
  }));
}

void MainWindow::referenceTracksReady() {
  const ReferenceTracks result = referenceWatcher_->result();
  truthPoints_ = result.truth;
  gnssPoints_ = result.gnss;
  updateEmbeddedMap();
  updateOpenLayersMap();
  mapsInitialized_ = true;
  setStatus("数据集已加载");
}

void MainWindow::updateEmbeddedMap() {
  if (!mapView_) return;
  QFile templateFile(QDir(projectDirectory()).filePath("desktop/cesium_map.html"));
  if (!templateFile.open(QIODevice::ReadOnly | QIODevice::Text)) return;
  QString html = QString::fromUtf8(templateFile.readAll());
  auto toJson = [](const QVector<QPointF> &points) {
    QJsonArray array;
    for (const auto &point : points) {
      QJsonArray item;
      item.append(point.x());
      item.append(point.y());
      array.append(item);
    }
    return array;
  };
  QJsonObject data;
  data.insert("truth", toJson(truthPoints_));
  data.insert("gnss", toJson(gnssPoints_));
  data.insert("ekf", toJson(ekfPoints_));
  data.insert("track", toJson(trajectoryPoints_));
  data.insert("current", timeSlider_ ? timeSlider_->value() : 0);
  html.replace("__NAVSIM_DATA__", QString::fromUtf8(QJsonDocument(data).toJson(QJsonDocument::Compact)));
  const QUrl baseUrl = QUrl::fromLocalFile(QDir(projectDirectory()).filePath("webapp/frontend/"));
  mapView_->setHtml(html, baseUrl);
}

void MainWindow::updateOpenLayersMap() {
  if (!map2dView_) return;
  QFile templateFile(QDir(projectDirectory()).filePath("desktop/openlayers_map.html"));
  if (!templateFile.open(QIODevice::ReadOnly | QIODevice::Text)) return;
  QString html = QString::fromUtf8(templateFile.readAll());
  auto toJson = [](const QVector<QPointF> &points) {
    QJsonArray array;
    for (const auto &point : points) {
      QJsonArray item;
      item.append(point.x());
      item.append(point.y());
      array.append(item);
    }
    return array;
  };
  QJsonObject data;
  data.insert("truth", toJson(truthPoints_));
  data.insert("gnss", toJson(gnssPoints_));
  data.insert("ekf", toJson(ekfPoints_));
  data.insert("track", toJson(trajectoryPoints_));
  data.insert("current", timeSlider_ ? timeSlider_->value() : 0);
  html.replace("__NAVSIM_DATA__", QString::fromUtf8(QJsonDocument(data).toJson(QJsonDocument::Compact)));
  map2dView_->setHtml(html, QUrl::fromLocalFile(QDir(projectDirectory()).filePath("webapp/frontend/")));
}

void MainWindow::updateMapPlaybackPosition() {
  const int current = timeSlider_ ? timeSlider_->value() : 0;
  const QString script = QString("window.navsimSetCurrent && window.navsimSetCurrent(%1);").arg(current);
  if (mapView_) mapView_->page()->runJavaScript(script);
  if (map2dView_) map2dView_->page()->runJavaScript(script);
}

void MainWindow::updateMapTrack() {
  QJsonArray points;
  for (const QPointF &point : trajectoryPoints_) {
    QJsonArray item;
    item.append(point.x());
    item.append(point.y());
    points.append(item);
  }
  const QString script = QString("window.navsimSetTrack && window.navsimSetTrack(%1, %2);")
      .arg(QString::fromUtf8(QJsonDocument(points).toJson(QJsonDocument::Compact)))
      .arg(timeSlider_ ? timeSlider_->value() : 0);
  if (mapView_) mapView_->page()->runJavaScript(script);
  if (map2dView_) map2dView_->page()->runJavaScript(script);
}

void MainWindow::updateTrajectoryChart() {
  auto *chart = new QChart();
  styleChart(chart, "轨迹回放");

  auto addTrack = [&](const QString &name, const QVector<QPointF> &points,
                      const QColor &color, bool visible) {
    auto *series = new QLineSeries(chart);
    series->setName(name);
    series->setColor(color);
    series->setVisible(visible && !points.isEmpty());
    for (const auto &point : points) series->append(point);
    chart->addSeries(series);
    return series;
  };

  addTrack("Truth", truthPoints_, kAmber, showTruth_->isChecked());
  addTrack("GNSS", gnssPoints_, kBlue, showGnss_->isChecked());
  const int last = trajectoryPoints_.isEmpty() ? 0 : static_cast<int>(trajectoryPoints_.size() - 1);
  const int current = std::clamp(timeSlider_->value(), 0, last);
  QVector<QPointF> travelled = trajectoryPoints_.mid(0, current + 1);
  auto *track = addTrack(selectedImu() + " / " + selectedMode(), travelled, kCyan, true);
  Q_UNUSED(track);
  if (!trajectoryPoints_.isEmpty()) {
    auto *marker = new QScatterSeries(chart);
    marker->setName("Current position");
    marker->setColor(Qt::white);
    marker->setMarkerSize(11.0);
    marker->append(trajectoryPoints_[current]);
    chart->addSeries(marker);
  }

  auto *axisX = new QValueAxis(chart);
  auto *axisY = new QValueAxis(chart);
  axisX->setTitleText("经度");
  axisY->setTitleText("纬度");
  axisX->setLabelsColor(kMuted);
  axisY->setLabelsColor(kMuted);
  axisX->setGridLineColor(kGrid);
  axisY->setGridLineColor(kGrid);
  chart->addAxis(axisX, Qt::AlignBottom);
  chart->addAxis(axisY, Qt::AlignLeft);
  for (auto *series : chart->series()) {
    series->attachAxis(axisX);
    series->attachAxis(axisY);
  }
  trajectoryChart_->setChart(chart);

  const int seconds = current;
  const int total = trajectoryPoints_.isEmpty() ? 0 : static_cast<int>(trajectoryPoints_.size() - 1);
  timeLabel_->setText(QString("%1:%2 / %3:%4")
                          .arg(seconds / 60, 2, 10, QChar('0'))
                          .arg(seconds % 60, 2, 10, QChar('0'))
                          .arg(total / 60, 2, 10, QChar('0'))
                          .arg(total % 60, 2, 10, QChar('0')));
}

void MainWindow::timeChanged(int) {
  const int current = timeSlider_->value();
  const int total = timeSlider_->maximum();
  timeLabel_->setText(QString("%1:%2 / %3:%4")
                          .arg(current / 60, 2, 10, QChar('0'))
                          .arg(current % 60, 2, 10, QChar('0'))
                          .arg(total / 60, 2, 10, QChar('0'))
                          .arg(total % 60, 2, 10, QChar('0')));
  updateMapPlaybackPosition();
}

void MainWindow::togglePlayback() {
  if (playbackTimer_->isActive()) {
    playbackTimer_->stop();
    playButton_->setText("播放");
  } else if (timeSlider_->maximum() > 0) {
    if (timeSlider_->value() >= timeSlider_->maximum()) timeSlider_->setValue(0);
    playbackTimer_->start();
    playButton_->setText("暂停");
  }
}

void MainWindow::exportActiveChart() {
  if (!analysisTabs_) return;
  auto *view = qobject_cast<QChartView *>(analysisTabs_->currentWidget());
  if (!view || !view->chart()) return;

  const QString suggested = QDir::home().filePath(
      QString("navsim_%1.png").arg(analysisTabs_->tabText(analysisTabs_->currentIndex())));
  QString path = QFileDialog::getSaveFileName(this, "导出图表", suggested, "PNG 图片 (*.png)");
  if (path.isEmpty()) return;
  if (!path.endsWith(".png", Qt::CaseInsensitive)) path += ".png";
  if (!view->grab().save(path, "PNG")) {
    QMessageBox::warning(this, "导出失败", "无法写入图片：\n" + path);
    return;
  }
  setStatus("图表已导出：" + path);
}

void MainWindow::selectionChanged() {
  updateMetricCards(readCsv(QDir(resultsDirectory()).filePath("summary.csv")));
  updateCharts();
}

void MainWindow::datasetChanged(int) { loadDataset(); }

void MainWindow::runExperiment() {
  if (process_->state() != QProcess::NotRunning) return;
  const QString projectDir = projectDirectory();
  QString program = QDir(QCoreApplication::applicationDirPath()).filePath("navsim.exe");
  if (!QFileInfo::exists(program)) {
    program = QDir(projectDir).filePath("out/mingw-debug/bin/navsim.exe");
  }
  if (!QFileInfo::exists(program)) {
    program = QDir(projectDir).filePath("out/mingw-release/bin/navsim.exe");
  }
  const QString dataset = datasetCombo_->currentData().toString();
  const QString config = QDir(projectDir).filePath(dataset == "kf_data" ? "config/kf_data.json" : dataset == "chongqing_data" ? "config/chongqing_data.json" : "config/imus.json");
  if (!QFileInfo::exists(program)) {
    QMessageBox::critical(this, "Cannot start", "navsim.exe was not found. Build the core target first.");
    return;
  }
  logEdit_->clear();
  appendLog("开始运行：" + selectedImu() + " / " + modeCombo_->currentText() + "\n");
  process_->setWorkingDirectory(projectDir);
  process_->start(program, {"--config", config, "--imu", selectedImu(),
                            "--mode", selectedMode(), "--gnss-interval",
                            QString::number(gnssIntervalSpin_->value(), 'f', 3),
                            "--out", resultsDirectory()});
  setRunning(true);
}

void MainWindow::readProcessOutput() { appendLog(QString::fromLocal8Bit(process_->readAllStandardOutput())); }

void MainWindow::processFinished(int exitCode, QProcess::ExitStatus status) {
  readProcessOutput();
  setRunning(false);
  if (status == QProcess::NormalExit && exitCode == 0) {
    setStatus("实验完成");
    // "both" produces separate INS/EKF files, not a "both" CSV.
    if (selectedMode() == "both") {
      const int ekfIndex = modeCombo_->findData("ekf");
      if (ekfIndex >= 0) modeCombo_->setCurrentIndex(ekfIndex);
    }
    mapDataset_.clear();
    QTimer::singleShot(0, this, [this]() { loadDataset(); });
  } else {
    setStatus("实验失败", true);
  }
}

void MainWindow::processError(QProcess::ProcessError) {
  appendLog(process_->errorString() + "\n");
  setRunning(false);
  setStatus("实验启动失败", true);
}

void MainWindow::appendLog(const QString &text) {
  logEdit_->moveCursor(QTextCursor::End);
  logEdit_->insertPlainText(text);
  logEdit_->ensureCursorVisible();
}

void MainWindow::setRunning(bool running) {
  runButton_->setEnabled(!running);
  datasetCombo_->setEnabled(!running);
  imuCombo_->setEnabled(!running);
  modeCombo_->setEnabled(!running);
  setStatus(running ? "正在运行实验..." : "就绪");
}

void MainWindow::setStatus(const QString &text, bool error) {
  statusLabel_->setText(text);
  statusLabel_->setStyleSheet(error ? "color:#fb7185" : "color:#94a3b8");
}

void MainWindow::closeEvent(QCloseEvent *event) {
  if (process_->state() != QProcess::NotRunning) {
    process_->terminate();
    if (!process_->waitForFinished(2000)) process_->kill();
  }
  event->accept();
}
