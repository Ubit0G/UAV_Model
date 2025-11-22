QT       += core gui
QT += charts
RESOURCES += resources.qrc

greaterThan(QT_MAJOR_VERSION, 4): QT += widgets

CONFIG += c++17

# You can make your code fail to compile if it uses deprecated APIs.
# In order to do so, uncomment the following line.
#DEFINES += QT_DISABLE_DEPRECATED_BEFORE=0x060000    # disables all the APIs deprecated before Qt 6.0.0

SOURCES += \
    AirObject.cpp \
    D3.cpp \
    MFR.cpp \
    OpticUAV.cpp \
    Target.cpp \
    Test.cpp \
    UAV.cpp \
    main.cpp \
    MainWindow.cpp

HEADERS += \
    AirObject.h \
    D3.h \
    MFR.h \
    MainWindow.h \
    OpticUAV.h \
    Target.h \
    Test.h \
    UAV.h

FORMS += \
    MainWindow.ui

# Default rules for deployment.
qnx: target.path = /tmp/$${TARGET}/bin
else: unix:!android: target.path = /opt/$${TARGET}/bin
!isEmpty(target.path): INSTALLS += target
