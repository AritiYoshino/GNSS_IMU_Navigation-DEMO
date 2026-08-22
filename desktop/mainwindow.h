#pragma once

#include <QMainWindow>
#include <QMap>
#include <QProcess>
#include <QPointF>
#include <QFutureWatcher>
#include <QVector>

class QChartView;
class QCheckBox;
class QCloseEvent;
class QComboBox;
class QDoubleSpinBox;
class QLabel;
class QPlainTextEdit;
class QPushButton;
class QSlider;
class QTableWidget;
class QTimer;
class QTabWidget;
class QWebEngineView;

class MainWindow final : public QMainWindow {
  Q_OBJECT

 public:
  explicit MainWindow(QWidget *parent = nullptr);
  ~MainWindow() override;

 protected:
  void closeEvent(QCloseEvent *event) override;

 private slots:
  void runExperiment();
  void readProcessOutput();
  void processFinished(int exitCode, QProcess::ExitStatus exitStatus);
  void processError(QProcess::ProcessError error);
  void datasetChanged(int index);
  void selectionChanged();
  void timeChanged(int value);
  void togglePlayback();
  void exportActiveChart();

 private:
  struct CsvData {
    QMap<QString, QVector<double>> columns;
    QMap<QString, QVector<QString>> strings;
  };

  struct ReferenceTracks {
    QVector<QPointF> truth;
    QVector<QPointF> gnss;
  };

  struct AllanData {
    QVector<QPointF> series[6];
    double dt = 0.005;
    double minimum = 1e-5;
    double maximum = 1e6;
  };

  QString projectDirectory() const;
  QString resultsDirectory() const;
  QString selectedImu() const;
  QString selectedMode() const;
  QString resultFile(const QString &suffix) const;
  CsvData readCsv(const QString &path) const;
  QVector<double> numericColumn(const CsvData &data, const QString &name) const;
  QVector<QPointF> readSpaceTrack(const QString &path, bool truth) const;
  QVector<QPointF> readCachedSpaceTrack(const QString &path, bool truth) const;
  QString imuDataPath() const;

  void loadDataset();
  void updateSummaryTable(const CsvData &summary);
  void updateMetricCards(const CsvData &summary);
  void updateCharts();
  void requestAllanChart();
  void updateAllanChart(const AllanData &data);
  void updateTrajectoryChart();
  void updateEmbeddedMap();
  void updateOpenLayersMap();
  void updateMapPlaybackPosition();
  void updateMapTrack();
  void startReferenceTrackLoad();
  void referenceTracksReady();
  void appendLog(const QString &text);
  void setRunning(bool running);
  void setStatus(const QString &text, bool error = false);

  QComboBox *datasetCombo_ = nullptr;
  QComboBox *imuCombo_ = nullptr;
  QComboBox *modeCombo_ = nullptr;
  QDoubleSpinBox *gnssIntervalSpin_ = nullptr;
  QPushButton *runButton_ = nullptr;
  QPlainTextEdit *logEdit_ = nullptr;
  QTableWidget *summaryTable_ = nullptr;
  QLabel *statusLabel_ = nullptr;
  QLabel *horValue_ = nullptr;
  QLabel *pos3dValue_ = nullptr;
  QLabel *velValue_ = nullptr;
  QLabel *yawValue_ = nullptr;
  QLabel *timeLabel_ = nullptr;
  QCheckBox *showTruth_ = nullptr;
  QCheckBox *showGnss_ = nullptr;
  QPushButton *playButton_ = nullptr;
  QSlider *timeSlider_ = nullptr;
  QChartView *trajectoryChart_ = nullptr;
  QWebEngineView *mapView_ = nullptr;
  QWebEngineView *map2dView_ = nullptr;
  QChartView *positionChart_ = nullptr;
  QChartView *velocityChart_ = nullptr;
  QChartView *attitudeChart_ = nullptr;
  QChartView *allanChart_ = nullptr;
  QTabWidget *analysisTabs_ = nullptr;
  QProcess *process_ = nullptr;
  QTimer *playbackTimer_ = nullptr;
  QVector<QPointF> trajectoryPoints_;
  QVector<QPointF> ekfPoints_;
  QVector<QPointF> truthPoints_;
  QVector<QPointF> gnssPoints_;
  QString mapDataset_;
  QFutureWatcher<ReferenceTracks> *referenceWatcher_ = nullptr;
  QFutureWatcher<AllanData> *allanWatcher_ = nullptr;
  QMap<QString, AllanData> allanCache_;
  QString requestedAllanPath_;
  QString computingAllanPath_;
  bool mapsInitialized_ = false;
};
