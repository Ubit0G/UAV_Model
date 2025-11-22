#ifndef MAINWINDOW_H
#define MAINWINDOW_H
//----------------------------------------------------------------------------------------------------
#include "AirObject.h"
#include "UAV.h"
#include "Target.h"
#include "MFR.h"
#include "OpticUAV.h"
#include "Test.h"

#include "D3.h"

#include <QMainWindow>
#include <QtCharts/QChartView>
#include <QtCharts/QLineSeries>
#include <QtCharts/QValueAxis>
#include <QBarSet>
#include <QBarSeries>
#include <QBarCategoryAxis>
#include <QFile>
#include <QTextStream>
//----------------------------------------------------------------------------------------------------
QT_BEGIN_NAMESPACE
namespace Ui {
class MainWindow;
}
QT_END_NAMESPACE
//----------------------------------------------------------------------------------------------------
class MainWindow : public QMainWindow
{
    Q_OBJECT

public:

    /** Конструктор */
    MainWindow(QWidget *parent = nullptr);

    /** Деструктор */
    ~MainWindow();

private slots:

    /** Слот кнопки начала моделирования */
    void on_pPB_Start_clicked();

    void on_pPB_Test_clicked();

    void on_pPB_Save_clicked();

private:

    /** Работа */
    void vOperate();

    /** Установка стартовых состояний */
    void vSetStartState(TrajPointUAV oTrajPointUAV);

    /** Установка метода наведения БПЛА */
    void vSetGuidanceMethod();

    /** Установка типа движения цели */
    void vSetTargetMoveType();

    /** Сохраняет иформацию моделирования */
    void vSaveModelInfo(D3 vecRUAV, D3 vecRTarg, D3 vecRTargMFR, double dT);

    /** Инициализация графиков */
    void vInitCharts();

    /** Настройки графика */
    void vChartSet();

    /** Отображение графика */
    void vSetChart();

    /** Вывод иформации по итогам моделирования */
    void vSetModelInfo();

    /** Удаляет указатели серий */
    void vDelSeriesPtr();

    /** Расчет точности попадания */
    void vCalcAccuracy();

    /** Расчет точки встречи */
    void vCalcMeetPoint();

    /** Создает диаграмму по вектору промаха */
    void vSetHistogram();

    /** Точность попадания */
    double _dAccuracy;

    /** Время моделирования */
    double _dModelTime;

    /** Время активации оптики */
    double _dOpticTime;

    /** ТВ БПЛА */
    D3 _vecMP_UAV;

    /** ТВ Цель */
    D3 _vecMP_Target;

    /** Контейнер указателей на объекты */
    QVector<AirObject*> _vecObjects;

    /** Контейнер точек БПЛА */
    QVector<D3> _vecPointsUAV;

    /** Контейнер точек Цели */
    QVector<D3> _vecPointsTarg;

    /** Контейнер промахов по результатам теста */
    QVector<double> _vecAccuracyTest;

    /** Указатели на серии */
    QLineSeries* _pUAVSeriesXY;
    QLineSeries* _pTargSeriesXY;
    QLineSeries* _pUAVSeriesXZ;
    QLineSeries* _pTargSeriesXZ;
    QLineSeries* _pTargSeriesXZ_MFR;
    QLineSeries* _pTargSeriesXY_MFR;
    QLineSeries* _pUAVSeriesXZ_MFR;
    QLineSeries* _pUAVSeriesXY_MFR;
    QLineSeries* _pOpticSeriesCatch;
    QLineSeries* _pMFRSeriesCatch;

    /** Указатели на графики */
    QChart* _pChartXY;
    QChartView* _pChartViewXY;
    QChart* _pChartXZ;
    QChartView* _pChartViewXZ;
    QChart* _pChartXZ_MFR;
    QChartView* _pChartViewXZ_MFR;
    QChart* _pChartXY_MFR;
    QChartView* _pChartViewXY_MFR;
    QChart* _pChartOpticCatch;
    QChartView* _pChartViewOpticCatch;
    QChart* _pChartMFRCatch;
    QChartView* _pChartViewMFRCatch;
    QChartView* _pChartViewHistgram;

    /** Указатели на оси */
    QValueAxis *_pAxisX1;
    QValueAxis *_pAxisY;
    QValueAxis *_pAxisX2;
    QValueAxis *_pAxisZ;
    QValueAxis *_pAxisMFRX1;
    QValueAxis *_pAxisMFRY;
    QValueAxis *_pAxisMFRX2;
    QValueAxis *_pAxisMFRZ;
    QValueAxis *_pAxisMFRT;
    QValueAxis *_pAxisMFRFlag;
    QValueAxis *_pAxisOpticT;
    QValueAxis *_pAxisOpticFlag;

    /** Указатель на класс БПЛА */
    UAV* _pUAV;

    /** Указатель на класс Цели */
    Target* _pTarget;

    /** Указатель на класс МФР */
    MFR* _pMFR;

    /** Указатель на класс Оптики */
    OpticUAV* _pOpticUAV;

    /** Указатель на класс Теста */
    Test* _pTest;

    /** Указатель на класс формы */
    Ui::MainWindow *ui;
};
//----------------------------------------------------------------------------------------------------
#endif // MAINWINDOW_H
