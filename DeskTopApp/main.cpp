#include <QApplication>
#include "mainwindow.h"

int main(int argc, char *argv[])
{
    QApplication app(argc, argv);
    app.setApplicationName("Ground Station Dashboard");

    MainWindow window;
    window.show();

    return app.exec();
}
