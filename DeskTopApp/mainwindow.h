#pragma once
#include <QtWidgets>
#include <QtSerialPort/QSerialPort>

class MainWindow final : public QMainWindow
{
public:
    explicit MainWindow(QWidget *parent = nullptr);
    ~MainWindow() override;

private:
    static constexpr int UnavailableReading = -32768;
    static constexpr int FreshnessMs = 500;
    static constexpr int CommandIntervalMs = 75;

    // Serial connection and timing
    QSerialPort serial;
    QTimer pulse;
    QElapsedTimer clock;

    QByteArray input;
    bool discard = false;

    // Application state
    bool latched = false;
    bool fault = false;
    bool resetPending = false;
    qint64 resetDeadline = 0;

    qint64 lastAck = -10000;
    qint64 lastTelem = -10000;

    // Receiver telemetry
    quint32 telemetrySequence = 0;
    int receiverStatus = -1;
    int position = UnavailableReading;
    int temperature = UnavailableReading;

    int currentMa = -1;
    int driveFlags = 0;
    int frequencyX10 = 0;
    int loadCentiKg = -32768, loadFlags = 0;
    QLabel *loadValue, *brakeValue;
    QLabel *currentValue, *frequencyValue, *pwmValue, *itripValue,
           *tripValue, *faultValue, *overloadValue;

    quint64 ackOk = 0;
    quint64 ackFail = 0;

    QString lastRadio;
    QVector<QPair<qint64, int>> history;

    // Held movement controls
    QString direction;
    QSet<int> heldArrows;
    int keyboardOwner = 0;

    // Dashboard widgets
    QComboBox *ports = nullptr;
    QPushButton *connectButton = nullptr;

    QLabel *linkLabel = nullptr;
    QLabel *radioLabel = nullptr;
    QLabel *positionLabel = nullptr;
    QLabel *temperatureLabel = nullptr;
    QLabel *ackLabel = nullptr;
    QLabel *sequenceValue = nullptr;
    QLabel *stateValue = nullptr;
    QLabel *requestLabel = nullptr;
    QLabel *speedLabel = nullptr;

    QSlider *speed = nullptr;
    QPlainTextEdit *events = nullptr;
    QList<QPushButton *> moves;

    QPushButton *scan, *stopButton, *estop, *exportButton, *resetFaultButton, *itripTestButton;
    void setupUi();
    void log(const QString &message);
    bool telemetryFresh() const;
    bool ackFresh() const;
    bool eligible() const;
    bool directionEligible(const QString &command) const;
    void resetTelemetry();
    void clearMovement();
    void send(const QString &command);
    void sendMovement();
    void stop();
    void emergency();
    bool resetEligible() const;
    void refreshPorts();
    void disconnectPort();
    void toggleConnection();
    static bool integer(const QString &text, qint64 minimum, qint64 maximum, qint64 &result);
    void parse(const QByteArray &line);
    void receive();
    void refresh();
    void tick();
    void exportHistory();
    bool eventFilter(QObject *object, QEvent *event) override;
    void closeEvent(QCloseEvent *event) override;
};
