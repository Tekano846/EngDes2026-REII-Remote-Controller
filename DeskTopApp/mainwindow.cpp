#include "mainwindow.h"
#include <QtSerialPort/QSerialPortInfo>

namespace {
// Bit assignments published by the ESP32 receiver.
enum { DRIVE_PWM=1, DRIVE_ENABLE=2, DRIVE_TRIP=4, DRIVE_ITRIP=8,
       DRIVE_FAULT=16, DRIVE_FAULT_LATCH=32, DRIVE_OVERLOAD=64,
       DRIVE_UPPER_OPEN=128, DRIVE_LOWER_OPEN=256, DRIVE_INPUTS_VALID=512,
       DRIVE_INITIALIZED=1024, DRIVE_LATERAL_MODE=2048, DRIVE_LATERAL_PWM=4096, DRIVE_LATERAL_FAULT=8192, DRIVE_LATERAL_READY=16384, DRIVE_DECEL=32768 };
enum { LOAD_CONFIGURED=1, LOAD_CALIBRATED=2, LOAD_VALID=4, LOAD_OVERLOAD=8,
       LOAD_SENSOR_FAULT=16, LOAD_SNATCH=32, BRAKE_CONFIGURED=64,
       BRAKE_RELEASE_COMMAND=128, LOAD_WARNING=256, HOIST_SCOPE_ONLY=512, LOAD_SCOPE_BYPASS=1024, HOIST_MOTOR_TEST=2048, HOIST_BRAKE_TEST=4096, ITRIP_DIAGNOSTIC=32768 };
}

void MainWindow::setupUi()
{
    setWindowTitle("Crane Console");
    resize(1140, 880);
    auto *scroll = new QScrollArea(this);
    scroll->setWidgetResizable(true);
    scroll->setFrameShape(QFrame::NoFrame);
    auto *root = new QWidget;
    root->setObjectName("canvas");
    scroll->setWidget(root);
    setCentralWidget(scroll);
    auto *page = new QVBoxLayout(root);
    page->setContentsMargins(26, 20, 26, 18);
    page->setSpacing(12);

    auto *mast = new QHBoxLayout;
    auto *title = new QLabel("Crane console");
    title->setObjectName("title");
    mast->addWidget(title);
    mast->addStretch();
    linkLabel = new QLabel;
    radioLabel = new QLabel;
    for (auto *label : {linkLabel, radioLabel}) {
        label->setObjectName("badge");
        mast->addWidget(label);
    }
    page->addLayout(mast);

    auto *connection = new QHBoxLayout;
    connection->addWidget(new QLabel("Dongle port"));
    ports = new QComboBox;
    ports->setMinimumWidth(130);
    connection->addWidget(ports, 1);
    scan = new QPushButton("Refresh ports");
    connectButton = new QPushButton("Connect dongle");
    connectButton->setObjectName("primary");
    connection->addWidget(scan);
    connection->addWidget(connectButton);
    page->addLayout(connection);

    auto *columns = new QHBoxLayout;
    columns->setSpacing(14);
    auto *motion = new QGroupBox("Motion control");
    auto *controls = new QVBoxLayout(motion);
    controls->setSpacing(12);
    auto *pad = new QGridLayout;
    auto movement = [&](QString command, QString caption, int row, int col) {
        auto *button = new QPushButton(caption);
        button->setProperty("command", command);
        button->setMinimumHeight(44);
        moves.append(button);
        pad->addWidget(button, row, col);
    };
    movement("UP", "Raise", 0, 1);
    movement("LEFT", "Left", 1, 0);
    movement("RIGHT", "Right", 1, 2);
    movement("DOWN", "Lower", 2, 1);
    stopButton = new QPushButton("STOP");
    stopButton->setObjectName("stop");
    stopButton->setMinimumHeight(44);
    pad->addWidget(stopButton, 1, 1);
    auto *hint = new QLabel("Hold a direction or arrow key to move. Release to stop.");
    hint->setWordWrap(true);
    controls->addWidget(hint);
    controls->addLayout(pad);
    auto *speedRow = new QHBoxLayout;
    speedRow->addWidget(new QLabel("Hoist speed request (0–40 Hz)"));
    speedRow->addStretch();
    speedLabel = new QLabel;
    speedRow->addWidget(speedLabel);
    controls->addLayout(speedRow);
    speed = new QSlider(Qt::Horizontal);
    speed->setRange(0, 1000);
    speed->setValue(300);
    controls->addWidget(speed);
    requestLabel = new QLabel;
    requestLabel->setWordWrap(true);
    controls->addWidget(requestLabel);
    controls->addStretch();
    estop = new QPushButton("EMERGENCY STOP");
    estop->setObjectName("emergency");
    controls->addWidget(estop);
    resetFaultButton = new QPushButton("RESET FAULT");
    controls->addWidget(resetFaultButton);
    itripTestButton = new QPushButton("ITRIP LOW (enable driver)");
    itripTestButton->setToolTip("Request persistent driver enable. ITRIP stays LOW after normal STOP; faults inhibit the driver. Requires verified hardware protection.");
    controls->addWidget(itripTestButton);
    columns->addWidget(motion, 5);

    auto *telemetry = new QGroupBox("Receiver telemetry");
    auto *metrics = new QGridLayout(telemetry);
    metrics->setSpacing(8);
    auto metric = [&](const QString &name, int row, int col) {
        auto *box = new QFrame;
        box->setObjectName("metric");
        auto *stack = new QVBoxLayout(box);
        stack->setContentsMargins(10, 5, 10, 6);
        stack->setSpacing(1);
        auto *caption = new QLabel(name);
        caption->setObjectName("caption");
        auto *value = new QLabel;
        value->setObjectName("reading");
        stack->addWidget(caption);
        stack->addWidget(value);
        metrics->addWidget(box, row, col);
        return value;
    };
    currentValue = metric("Hoist motor current · RMS", 0, 0);
    frequencyValue = metric("Hoist electrical frequency", 0, 1);
    temperatureLabel = metric("Temperature", 1, 0);
    positionLabel = metric("Position", 1, 1);
    pwmValue = metric("PWM output (selected axis)", 2, 0);
    itripValue = metric("ITRIP level", 2, 1);
    tripValue = metric("Software trip", 3, 0);
    faultValue = metric("Driver fault", 3, 1);
    overloadValue = metric("Motor current overload", 4, 0);
    stateValue = metric("Receiver request state", 4, 1);
    sequenceValue = metric("Telemetry sequence", 5, 0);
    brakeValue = metric("Brake command", 5, 1);
    loadValue = metric("Hook load (kg)", 6, 0);
    // Span the last card across both columns.
    auto *loadCard = loadValue->parentWidget();
    metrics->removeWidget(loadCard);
    metrics->addWidget(loadCard, 6, 0, 1, 2);
    columns->addWidget(telemetry, 6);
    page->addLayout(columns);

    auto *logRow = new QHBoxLayout;
    auto *logTitle = new QLabel("Event log");
    logTitle->setObjectName("section");
    logRow->addWidget(logTitle);
    logRow->addStretch();
    ackLabel = new QLabel;
    logRow->addWidget(ackLabel);
    exportButton = new QPushButton("Export position CSV");
    logRow->addWidget(exportButton);
    page->addLayout(logRow);
    events = new QPlainTextEdit;
    events->setReadOnly(true);
    events->setMaximumBlockCount(300);
    events->setMinimumHeight(70);
    page->addWidget(events, 1);

    setStyleSheet(QStringLiteral(R"(
        QMainWindow, QWidget#canvas { background: #f0f4f4; }
        QWidget { color: #203839; font-size: 13px; }
        QLabel#title { font-size: 32px; font-weight: bold; color: #093f43; }
        QLabel#section, QGroupBox { font-weight: bold; font-size: 16px; }
        QGroupBox { background: #ffffff; border: 1px solid #bacdcb;
                    border-radius: 10px; margin-top: 10px; padding: 15px 10px 8px; }
        QGroupBox::title { subcontrol-origin: margin; left: 12px; padding: 0 6px; }
        QFrame#metric, QLabel#badge { background: #e6efed; border-radius: 5px; }
        QLabel#badge { padding: 5px 10px; }
        QLabel#caption { color: #485f60; font-size: 12px; }
        QLabel#reading { font-size: 19px; font-weight: bold; }
        QPushButton, QComboBox { background: #ffffff; border: 1px solid #a0b5b5;
                                 border-radius: 5px; padding: 7px 12px; }
        QPushButton:hover { background: #d9ebe8; }
        QPushButton:pressed { background: #a8d5cf; }
        QPushButton#primary { background: #136661; color: white; }
        QPushButton#stop { background: #ffdb95; color: #382900; font-weight: bold; }
        QPushButton#emergency { background: #a82639; color: white; font-weight: bold; padding: 12px; }
        QPushButton:disabled, QPushButton#stop:disabled, QPushButton#emergency:disabled {
            background: #e9eeee; color: #667b7b; border-color: #d4dddd; }
        QPlainTextEdit { background: #163235; color: #e1efed; padding: 8px;
                         border: 0; border-radius: 6px; font-family: Consolas, monospace; }
        QSlider::groove:horizontal { background: #c3d5d1; height: 5px; }
        QSlider::handle:horizontal { background: #136661; width: 15px; margin: -5px 0; border-radius: 6px; }
    )"));
}

MainWindow::MainWindow(QWidget *parent) : QMainWindow(parent)
{
    clock.start();
    setupUi();
    // Mouse movement controls.
    for (auto *button : moves) {
        button->setAutoRepeat(false);

        const QString command = button->property("command").toString();

        connect(
            button,
            &QPushButton::pressed,
            this,
            [this, command] {
                const bool canStart =
                        directionEligible(command) &&
                        heldArrows.isEmpty() &&
                        direction.isEmpty();

                if (!canStart) {
                    return;
                }

                keyboardOwner = 0;
                direction = command;

                sendMovement();
                refresh();
            }
        );

        connect(
            button,
            &QPushButton::released,
            this,
            [this] {
                stop();
            }
        );
    }

    // Connection controls.
    connect(scan, &QPushButton::clicked, this, [this] {
        refreshPorts();
    });

    connect(
        connectButton,
        &QPushButton::clicked,
        this,
        [this] {
            toggleConnection();
        }
    );

    // STOP and ESTOP.
    connect(stopButton, &QPushButton::clicked, this, [this] {
        stop();
    });

    connect(estop, &QPushButton::clicked, this, [this] {
        emergency();
    });

    connect(itripTestButton, &QPushButton::clicked, this, [this] {
        if (!itripTestButton->isEnabled()) return;
        if (QMessageBox::question(this, "Enable driver", "Confirm the detached motor is stationary, the driver supports enabled idle with all six PWM inputs LOW, and independent hardware protection is verified. Request driver enable?", QMessageBox::Yes | QMessageBox::No, QMessageBox::No) != QMessageBox::Yes) return;
        if (!itripTestButton->isEnabled() || !telemetryFresh() || !ackFresh() || !(loadFlags & HOIST_MOTOR_TEST) || latched) return;
        clearMovement(); send("ITRIP_TEST"); log("Driver enable requested; check ITRIP and driver FAULT status");
    });
    connect(resetFaultButton, &QPushButton::clicked, this, [this] {
        if (!resetEligible()) return;
        if (QMessageBox::question(this, "Fault recovery", "Confirm the fault cause is resolved, the motor shaft is stationary and independent hardware enable is OFF. Reset fault?", QMessageBox::Yes | QMessageBox::No, QMessageBox::No) != QMessageBox::Yes) return;
        if (!resetEligible()) return;
        clearMovement(); resetPending=true; resetDeadline=clock.elapsed()+1500;
        send("RESET_FAULT"); log("Fault reset requested; waiting for receiver result"); refresh();
    });

    connect(speed, &QSlider::valueChanged, this, [this] {
        if (!direction.isEmpty()) {
            if (speed->value() == 0 || !directionEligible(direction) || !isActiveWindow()) stop();
            else sendMovement();
        }
        refresh();
    });

    // Serial input.
    connect(&serial, &QSerialPort::readyRead, this, [this] {
        receive();
    });

    connect(
        &serial,
        &QSerialPort::errorOccurred,
        this,
        [this](QSerialPort::SerialPortError error) {
            if (
                error == QSerialPort::ResourceError &&
                serial.isOpen()
            ) {
                log("USB lost: " + serial.errorString());
                disconnectPort();
            }
        }
    );

    // Export valid position samples.
    connect(exportButton, &QPushButton::clicked, this, [this] {
        exportHistory();
    });

    // Keyboard handling and movement refresh.
    qApp->installEventFilter(this);

    pulse.setInterval(CommandIntervalMs);

    connect(&pulse, &QTimer::timeout, this, [this] {
        tick();
    });

    pulse.start();

    refreshPorts();

    log(
        "Ready. Select the Blackpill dongle's port. "
        "Close other serial connections to that port before connecting."
    );

    refresh();
}


MainWindow::~MainWindow()
{
    qApp->removeEventFilter(this);
}

void MainWindow::log(const QString &message)
{
    const QString timestamp =
        QTime::currentTime().toString("HH:mm:ss");

    events->appendPlainText(timestamp + "  " + message);
}

bool MainWindow::telemetryFresh() const
{
    return serial.isOpen() &&
           receiverStatus >= 0 &&
           clock.elapsed() - lastTelem < FreshnessMs;
}

bool MainWindow::ackFresh() const
{
    return serial.isOpen() &&
           clock.elapsed() - lastAck < FreshnessMs;
}

bool MainWindow::eligible() const
{
    const bool normalReceiverState =
            receiverStatus == 0 || receiverStatus == 1;

    return !resetPending && !latched &&
           !fault &&
           normalReceiverState &&
           telemetryFresh() &&
           ackFresh();
}

bool MainWindow::directionEligible(const QString &command) const
{
    if (!eligible() || speed->value() == 0) return false;
    if (driveFlags & DRIVE_DECEL) return false;
    if (driveFlags & DRIVE_LATERAL_MODE) return false;
    if (loadFlags & HOIST_BRAKE_TEST) return false;
    if (command == "LEFT" || command == "RIGHT") {
        return (driveFlags & DRIVE_LATERAL_READY) && !(driveFlags & (DRIVE_PWM|DRIVE_TRIP|DRIVE_FAULT|DRIVE_FAULT_LATCH|DRIVE_OVERLOAD|DRIVE_LATERAL_FAULT));
    }
    if (command != "UP" && command != "DOWN") return false;
    if (driveFlags & DRIVE_LATERAL_PWM) return false;
    // Detached motor profile: no load sensor or brake connected. Do not use for hoisting.
    if ((loadFlags & (HOIST_MOTOR_TEST|LOAD_SCOPE_BYPASS)) == (HOIST_MOTOR_TEST|LOAD_SCOPE_BYPASS)) {
        const int required = DRIVE_INITIALIZED|DRIVE_INPUTS_VALID|DRIVE_ENABLE;
        return currentMa >= 0 && (driveFlags & required)==required && !(driveFlags & (DRIVE_TRIP|DRIVE_FAULT|DRIVE_FAULT_LATCH|DRIVE_OVERLOAD|DRIVE_ITRIP));
    }
    return false; // This dashboard build is dedicated to the detached motor test.

}

bool MainWindow::resetEligible() const
{
    return !resetPending && !latched && !fault && telemetryFresh() && ackFresh() &&
        receiverStatus==0 && direction.isEmpty() && heldArrows.isEmpty() &&
        currentMa>=0 && frequencyX10==0 &&
        (driveFlags & (DRIVE_INITIALIZED|DRIVE_INPUTS_VALID|DRIVE_ITRIP))==(DRIVE_INITIALIZED|DRIVE_INPUTS_VALID|DRIVE_ITRIP) &&
        !(driveFlags & (DRIVE_PWM|DRIVE_DECEL|DRIVE_FAULT)) &&
        (driveFlags & (DRIVE_TRIP|DRIVE_FAULT_LATCH|DRIVE_OVERLOAD));
}

void MainWindow::resetTelemetry()
{
    resetPending=false;
    lastAck = -10000;
    lastTelem = -10000;

    receiverStatus = -1;
    position = UnavailableReading;
    temperature = UnavailableReading;

    currentMa = -1;
    driveFlags = 0;
    frequencyX10 = 0;
    loadCentiKg = -32768; loadFlags = 0;
    lastRadio.clear();
}

// Sending commands

void MainWindow::clearMovement()
{
    keyboardOwner = 0;
    direction.clear();

    for (auto *button : moves) {
        button->setDown(false);
    }

    // Keep heldArrows until physical key release. This prevents
    // an already-held key from restarting motion after a stop.
}

void MainWindow::send(const QString &command)
{
    if (!serial.isOpen()) {
        return;
    }

    const QByteArray bytes = (command + "\n").toLatin1();

    if (serial.write(bytes) != bytes.size()) {
        fault = true;
        clearMovement();
        log("USB write failed");
    }
}

void MainWindow::sendMovement()
{
    if (direction.isEmpty()) {
        return;
    }

    send(
        direction + " " +
        QString::number(speed->value())
    );
}

void MainWindow::stop()
{
    clearMovement();
    send("STOP");
    refresh();
}

void MainWindow::emergency()
{
    const bool newlyLatched = !latched;

    clearMovement();
    latched = true;

    send("ESTOP");

    if (newlyLatched) {
        log(
            "ESTOP latched. Close this app, remove power from BOTH "
            "the dongle and ESP32, reconnect both, then reopen the app."
        );
    }

    refresh();
}

// Serial connection management

void MainWindow::refreshPorts()
{
    const QString selected = ports->currentText();

    ports->clear();

    for (const auto &port : QSerialPortInfo::availablePorts()) {
        ports->addItem(port.portName());
    }

    if (ports->findText(selected) >= 0) {
        ports->setCurrentText(selected);
    } else if (ports->findText("COM11") >= 0) {
        ports->setCurrentText("COM11");
    }
}

void MainWindow::disconnectPort()
{
    clearMovement();

    if (serial.isOpen()) {
        // Avoid re-entering disconnectPort if closing the port
        // triggers another serial error signal.
        const QSignalBlocker blocker(&serial);

        send("STOP");
        serial.flush();

        if (serial.bytesToWrite() > 0) {
            serial.waitForBytesWritten(40);
        }

        serial.close();
    }

    input.clear();
    discard = false;
    resetTelemetry();

    connectButton->setText("Connect dongle");

    log("USB disconnected");
    refresh();
}

void MainWindow::toggleConnection()
{
    if (serial.isOpen()) {
        disconnectPort();
        return;
    }

    if (ports->currentText().isEmpty()) {
        log("No serial port selected. Connect the dongle and scan.");
        return;
    }

    serial.setPortName(ports->currentText());
    serial.setBaudRate(115200);
    serial.setDataBits(QSerialPort::Data8);
    serial.setParity(QSerialPort::NoParity);
    serial.setStopBits(QSerialPort::OneStop);
    serial.setFlowControl(QSerialPort::NoFlowControl);

    if (!serial.open(QIODevice::ReadWrite)) {
        log("Cannot open port: " + serial.errorString());
        return;
    }

    fault = false;

    input.clear();
    discard = false;
    resetTelemetry();
    clearMovement();

    // Start a new recording for this USB connection.
    history.clear();
    ackOk = 0;
    ackFail = 0;

    // Connecting does not clear an emergency latch.
    connectButton->setText("Disconnect");

    send(latched ? "ESTOP" : "STOP");
    log("USB connected on " + serial.portName());
    refresh();
}

// Protocol parsing

bool MainWindow::integer(const QString &text, qint64 minimum, qint64 maximum, qint64 &result)
{
    static const QRegularExpression expression("^-?[0-9]+$");

    bool valid = false;
    result = text.toLongLong(&valid);

    return expression.match(text).hasMatch() &&
           valid &&
           result >= minimum &&
           result <= maximum;
}

void MainWindow::parse(const QByteArray &line)
{
    const QString text = QString::fromLatin1(line);
    const QStringList fields = text.split(',');

    qint64 sequence = 0;
    qint64 status = 0;
    qint64 receivedPosition = 0;
    qint64 receivedTemperature = 0;

    const bool validAck =
            fields.size() == 3 &&
            fields[0] == "ACK" &&
            integer(fields[1], 0, 4294967295LL, sequence) &&
            (
                fields[2] == "ok" ||
                fields[2] == "fail" ||
                fields[2] == "spi_error"
            );

    qint64 ma = -1, flags = 0, hz10 = 0;
    qint64 kg100 = -32768, loadBits = 0;
    const bool extended = (fields.size() == 8 || fields.size() == 10) &&
            integer(fields[5], -1, 32767, ma) &&
            integer(fields[6], 0, 65535, flags) &&
            integer(fields[7], 0, 500, hz10) &&
            (fields.size() == 8 || (integer(fields[8], -32768, 11000, kg100) &&
            integer(fields[9], 0, 65535, loadBits) &&
            (((loadBits & LOAD_VALID) != 0) == (kg100 != -32768))));
    const bool validTelemetry =
            (fields.size() == 5 || extended) &&
            fields[0] == "TELEM" &&
            integer(fields[1], 0, 4294967295LL, sequence) &&
            integer(fields[2], 0, 2, status) &&
            integer(fields[3], -32768, 32767, receivedPosition) &&
            integer(fields[4], -32768, 32767, receivedTemperature);

    if (validAck) {
        if (fields[2] == "ok") {
            ++ackOk;
            lastAck = clock.elapsed();
        } else {
            ++ackFail;
            lastAck = -10000;

            if (!direction.isEmpty()) {
                stop();
            }
        }

        // Log ACK state changes rather than every packet.
        if (lastRadio != fields[2]) {
            lastRadio = fields[2];
            log("Radio ACK: " + fields[2]);
        }
    } else if (validTelemetry) {
        telemetrySequence = quint32(sequence);
        receiverStatus = int(status);
        currentMa = int(ma);
        driveFlags = int(flags);
        frequencyX10 = int(hz10);
        const int previousLoadFlags = loadFlags;
        loadCentiKg = int(kg100); loadFlags = int(loadBits);
        if ((previousLoadFlags ^ loadFlags) & (LOAD_OVERLOAD|LOAD_SENSOR_FAULT|LOAD_SNATCH))
            log(QString("Hook load fault flags: %1").arg(loadFlags & (LOAD_OVERLOAD|LOAD_SENSOR_FAULT|LOAD_SNATCH)));
        position = int(receivedPosition);
        temperature = int(receivedTemperature);
        lastTelem = clock.elapsed();
        if (!direction.isEmpty() && !directionEligible(direction)) stop();

        // Never export the unavailable marker as a measurement.
        if (position != UnavailableReading) {
            history.append({clock.elapsed(), position});

            if (history.size() > 10000) {
                history.remove(0, 1000);
            }
        }

        // Status 1 is normal while movement is requested.
        // Status 2 is an emergency-stop latch.
        if (status == 2 && !latched) {
            emergency();
        }
    } else if (
        fields == QStringList{"READY", "2"} ||
        fields == QStringList{"RADIO", "ok"}
    ) {
        log(text);
    } else if (fields.size() == 2 && fields[0] == "STATE") {
        if (fields[1] == "RESET_ACCEPTED" || fields[1] == "RESET_REJECTED" || fields[1] == "RESET_UNCONFIRMED") {
            if (resetPending) { resetPending=false; clearMovement(); }
        } else if (fields[1] == "ESTOP_LATCHED") {
            resetPending=false;
            latched = true;
            clearMovement();
        } else if (
            fields[1] == "PC_TIMEOUT_STOP" ||
            fields[1] == "RADIO_FAIL_STOP"
        ) {
            clearMovement();
        }

        log(text);
    } else if (fields.size() == 2 && fields[0] == "ERR") {
        fault = true;
        if (!direction.isEmpty()) {
            stop();
        }
        log(text);
    } else if (
        fields.size() == 3 &&
        fields[0] == "WARN" &&
        fields[1] == "usb_tx_dropped" &&
        integer(fields[2], 0, 4294967295LL, sequence)
    ) {
        log("Dongle dropped " + fields[2] + " USB reply lines");
    } else {
        log("Ignored malformed response");
    }

    refresh();
}

void MainWindow::receive()
{
    if (!direction.isEmpty() && !directionEligible(direction)) {
        stop();
    }
    const QByteArray bytes = serial.readAll();

    for (char character : bytes) {
        const unsigned char value =
                static_cast<unsigned char>(character);

        if (character == '\r' || character == '\n') {
            if (!discard && !input.isEmpty()) {
                parse(input);
            }

            input.clear();
            discard = false;
        } else if (!discard) {
            if (value < 32 || value > 126 || input.size() >= 255) {
                input.clear();
                discard = true;
            } else {
                input.append(character);
            }
        }
    }
}

// Updating the dashboard

void MainWindow::refresh()
{
    const bool fresh = telemetryFresh();
    const bool connected = fresh && ackFresh();

    for (auto *button : moves) {
        button->setEnabled(directionEligible(button->property("command").toString()));
    }

    ports->setEnabled(!serial.isOpen());
    scan->setEnabled(!serial.isOpen());
    stopButton->setEnabled(serial.isOpen());
    estop->setEnabled(serial.isOpen());
    resetFaultButton->setEnabled(!(loadFlags & ITRIP_DIAGNOSTIC) && resetEligible());
    itripTestButton->setEnabled(connected && !latched && !fault && (loadFlags & HOIST_MOTOR_TEST) && receiverStatus==0 && direction.isEmpty() && heldArrows.isEmpty() && currentMa>=0 && frequencyX10==0 && (driveFlags & (DRIVE_INITIALIZED|DRIVE_ITRIP|DRIVE_INPUTS_VALID))==(DRIVE_INITIALIZED|DRIVE_ITRIP|DRIVE_INPUTS_VALID) && !(driveFlags & (DRIVE_PWM|DRIVE_DECEL|DRIVE_TRIP|DRIVE_FAULT|DRIVE_FAULT_LATCH|DRIVE_OVERLOAD)));
    resetFaultButton->setText(resetPending ? "RESET PENDING" : "RESET FAULT");
    resetFaultButton->setToolTip("Stop the shaft, resolve the fault and switch independent hardware enable OFF before reset.");
    exportButton->setEnabled(!history.isEmpty());

    linkLabel->setText(
        serial.isOpen()
            ? "USB connected"
            : "USB disconnected"
    );

    if (fault && serial.isOpen()) {
        radioLabel->setText("USB / firmware fault");
    } else if (!serial.isOpen()) {
        radioLabel->setText("Receiver disconnected");
    } else if (connected) {
        radioLabel->setText("Receiver connected");
    } else {
        radioLabel->setText("Receiver unavailable");
    }

    radioLabel->setToolTip(
        "Receiver connection requires valid telemetry and "
        "a successful radio ACK within the last 500 ms."
    );

    const bool positionAvailable =
            fresh && position != UnavailableReading;

    const bool temperatureAvailable =
            fresh && temperature != UnavailableReading;

    positionLabel->setText(
        positionAvailable
            ? QString::number(position)
            : QStringLiteral("—")
    );

    temperatureLabel->setText(
        temperatureAvailable
            ? QString::number(temperature / 10.0, 'f', 1) + " °C"
            : QStringLiteral("—")
    );

    positionLabel->setToolTip(
        positionAvailable
            ? "Receiver position reading"
            : "No recent valid position reading is available."
    );

    temperatureLabel->setToolTip(
        temperatureAvailable
            ? "AHT20 temperature"
            : "No recent valid temperature reading is available."
    );

    const QString unknown = QStringLiteral("—");
    sequenceValue->setText(fresh ? QString::number(telemetrySequence) : unknown);
    stateValue->setText(!fresh ? unknown : receiverStatus == 2 ? "ESTOP" :
                        (driveFlags & DRIVE_DECEL) ? "Decelerating" : receiverStatus == 1 ? "Motion requested" : "Idle");
    const bool drive = connected && (driveFlags & DRIVE_INITIALIZED);
    const bool inputs = drive && (driveFlags & DRIVE_INPUTS_VALID);
    auto stateText = [&](bool valid, int bit, QString on, QString off) {
        return valid ? ((driveFlags & bit) ? on : off) : unknown;
    };
    currentValue->setText(connected && currentMa >= 0
            ? QString::number(currentMa / 1000.0, 'f', 3) + " A" : unknown);
    frequencyValue->setText(drive ? QString::number(frequencyX10 / 10.0, 'f', 1) + " Hz" : unknown);
    pwmValue->setText((driveFlags & (DRIVE_LATERAL_MODE|DRIVE_LATERAL_PWM)) ? stateText(fresh, DRIVE_LATERAL_PWM, "Lateral on", "Lateral off") : stateText(drive, DRIVE_PWM, "On", "Off"));
    itripValue->setText(stateText(drive, DRIVE_ITRIP, "HIGH", "LOW"));
    tripValue->setText(stateText(drive, DRIVE_TRIP, "Latched", "Clear"));
    faultValue->setText((driveFlags & DRIVE_LATERAL_MODE) ? stateText(fresh, DRIVE_LATERAL_FAULT, "Lateral fault", "Lateral clear") : !inputs ? unknown :
            (driveFlags & DRIVE_FAULT) ? "Active" :
            (driveFlags & DRIVE_FAULT_LATCH) ? "Latched" : (driveFlags & DRIVE_ITRIP) ? "Inhibited (expected)" : !(driveFlags & DRIVE_ENABLE) ? "Waiting for ready" : "Clear");
    overloadValue->setText(stateText(inputs && currentMa >= 0, DRIVE_OVERLOAD, "Latched", "Clear"));
    const bool loadValid = fresh && (loadFlags & LOAD_VALID) &&
        (loadFlags & LOAD_CALIBRATED) && loadCentiKg != UnavailableReading;
    loadValue->setText(loadValid ? QString::number(loadCentiKg / 100.0, 'f', 2) + " kg" : unknown);
    loadValue->setToolTip(!fresh ? "No recent telemetry" :
        !(loadFlags & LOAD_CALIBRATED) ? "Calibrated mass unavailable" :
        !loadValid ? "No valid load-cell reading" : "Calibrated mass · display only");
    brakeValue->setText(connected && (loadFlags & BRAKE_CONFIGURED) ?
        ((loadFlags & BRAKE_RELEASE_COMMAND) ? "Release requested" : "SET requested") : unknown);
    ackLabel->setText(
        QString("%1 OK   /   %2 failed")
            .arg(ackOk)
            .arg(ackFail)
    );

    if (latched) {
        requestLabel->setText("Emergency stop latched");
    } else if (fault) {
        requestLabel->setText("Control unavailable");
    } else if (!fresh) {
        requestLabel->setText("Receiver state unavailable");
    } else if (!direction.isEmpty()) {
        requestLabel->setText(
            QString("Movement requested: %1 · %2 / 1000")
                .arg(direction)
                .arg(speed->value())
        );
    } else if (driveFlags & DRIVE_DECEL) {
        requestLabel->setText("STOP ramp active — wait for standstill");
    } else if (receiverStatus == 1) {
        // ACK telemetry may describe the previous command.
        requestLabel->setText(
            "STOP requested · awaiting confirmation"
        );
    } else {
        requestLabel->setText("Receiver reports idle");
    }

    speedLabel->setText(
        QString("%1% · %2 Hz target").arg(speed->value()/10.0, 0, 'f', 1)
            .arg(speed->value() == 0 ? 0.0 : qMax(2.0, speed->value()*0.04), 0, 'f', 1)
    );

    if (latched) {
        statusBar()->showMessage(
            "ESTOP recovery: close this app, remove power from BOTH "
            "boards, reconnect both, then reopen the app."
        );
    } else {
        statusBar()->clearMessage();
    }
}

void MainWindow::tick()
{
    if (resetPending && clock.elapsed()>=resetDeadline) { resetPending=false; log("Fault reset unconfirmed; check telemetry before retrying"); }
    if (!direction.isEmpty()) {
        if (!directionEligible(direction) || !isActiveWindow()) {
            stop();
        } else {
            sendMovement();
        }
    }

    // Refresh also blanks readings when telemetry becomes stale.
    refresh();
}

// Exporting valid position readings

void MainWindow::exportHistory()
{
    if (history.isEmpty()) {
        log("No valid position readings are available to export.");
        return;
    }

    const QString filename = QFileDialog::getSaveFileName(
        this,
        "Export position history",
        "crane_position.csv",
        "CSV (*.csv)"
    );

    if (filename.isEmpty()) {
        return;
    }

    QSaveFile file(filename);

    if (!file.open(QIODevice::WriteOnly)) {
        log("Export failed: " + file.errorString());
        return;
    }

    QByteArray csv = "elapsed_ms,position_raw\n";

    for (const auto &sample : history) {
        csv += QByteArray::number(sample.first);
        csv += ",";
        csv += QByteArray::number(sample.second);
        csv += "\n";
    }

    if (file.write(csv) != csv.size() || !file.commit()) {
        log("Export failed: " + file.errorString());
    } else {
        log("Position history exported");
    }
}

// Keyboard controls

bool MainWindow::eventFilter(QObject *object, QEvent *event)
{
    if (
        event->type() == QEvent::ApplicationDeactivate ||
        event->type() == QEvent::WindowDeactivate
    ) {
        // Do not clear heldArrows here: a held key must be released
        // before it can initiate another movement request.
        stop();
    }

    auto *widget = qobject_cast<QWidget *>(object);

    if (!widget || widget->window() != this) {
        return QMainWindow::eventFilter(object, event);
    }

    if (
        event->type() != QEvent::KeyPress &&
        event->type() != QEvent::KeyRelease &&
        event->type() != QEvent::ShortcutOverride
    ) {
        return QMainWindow::eventFilter(object, event);
    }

    auto *key = static_cast<QKeyEvent *>(event);
    QString command;

    switch (key->key()) {
    case Qt::Key_Up:
        command = "UP";
        break;

    case Qt::Key_Down:
        command = "DOWN";
        break;

    case Qt::Key_Left:
        command = "LEFT";
        break;

    case Qt::Key_Right:
        command = "RIGHT";
        break;

    case Qt::Key_Space:
        break;

    default:
        return QMainWindow::eventFilter(object, event);
    }

    if (event->type() == QEvent::ShortcutOverride) {
        if (!isActiveWindow()) {
            return QMainWindow::eventFilter(object, event);
        }

        key->accept();
        return true;
    }

    // Movement repeats through our timer, not keyboard auto-repeat.
    if (key->isAutoRepeat()) {
        return true;
    }

    if (event->type() == QEvent::KeyRelease) {
        heldArrows.remove(key->key());

        if (keyboardOwner == key->key()) {
            stop();
        }

        return true;
    }

    if (!isActiveWindow()) {
        return QMainWindow::eventFilter(object, event);
    }

    if (key->key() == Qt::Key_Space) {
        stop();
        return true;
    }

    if (heldArrows.contains(key->key())) {
        return true;
    }

    heldArrows.insert(key->key());

    const bool canStart =
            heldArrows.size() == 1 &&
            direction.isEmpty() &&
            directionEligible(command) &&
            key->modifiers() == Qt::NoModifier;

    if (canStart) {
        keyboardOwner = key->key();
        direction = command;

        for (auto *button : moves) {
            button->setDown(button->property("command").toString() == command);
        }

        sendMovement();
        refresh();
    }

    return true;
}

void MainWindow::closeEvent(QCloseEvent *event)
{
    if (serial.isOpen()) {
        disconnectPort();
    }

    QMainWindow::closeEvent(event);
}

