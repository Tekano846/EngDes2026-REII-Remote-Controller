QT += core gui widgets serialport

TARGET = GroundStationDashboard
TEMPLATE = app
CONFIG += c++17

SOURCES += \
    main.cpp \
    mainwindow.cpp

HEADERS += \
    mainwindow.h

win32-msvc*: QMAKE_CXXFLAGS += /utf-8
