#include "MainWindow.h"
#include "ui_MainWindow.h"
//----------------------------------------------------------------------------------------------------
MainWindow::MainWindow(QWidget *parent)
    : QMainWindow(parent)
    , ui(new Ui::MainWindow)
{
    ui->setupUi(this);

    vInitCharts();
}
//----------------------------------------------------------------------------------------------------
MainWindow::~MainWindow()
{
    delete ui;
}
//----------------------------------------------------------------------------------------------------
void MainWindow::on_pPB_Start_clicked()
{
    _pUAV = new UAV();
    _pTarget = new Target();
    _pMFR = new MFR(_pUAV, _pTarget);
    _pOpticUAV = new OpticUAV(_pUAV, _pTarget);

    _vecObjects = {_pTarget, _pUAV};

    _vecPointsUAV.clear();
    _vecPointsTarg.clear();

    vDelSeriesPtr();
    vChartSet();
    vSetGuidanceMethod();
    vSetTargetMoveType();

    vOperate();
}
//----------------------------------------------------------------------------------------------------
void MainWindow::vOperate()
{
    double dt = 0.01;
    double t_max = 1500.;

    _pUAV->vSetDeltaT(dt);

    bool bOpticCatch = false;

    D3 vecRUAV;
    D3 vecRTarg;
    D3 vecRTargMFR;

    TrajPointUAV oStartStateUAV;

    vSetStartState(oStartStateUAV);

    for (double t = 0.; t <= t_max; t += dt) {

        _pMFR->vOperate();
        _pOpticUAV->vOperate();

        for (AirObject* pAirObject : _vecObjects){
            pAirObject->vControl();
            pAirObject->vIntegr(dt);
        }
        _pOpticUAV->vSetStartFlag(true);

        vSaveModelInfo(vecRUAV, vecRTarg, vecRTargMFR, t);

        if (_pUAV->bGetOpticCatchFlag() && !bOpticCatch){
            _dOpticTime = t;
            bOpticCatch = true;
        }

        if (_pUAV->bGetHitFlag()){
            _dModelTime = t;
            vCalcAccuracy();
            vCalcMeetPoint();
            vSetChart();
            vSetModelInfo();
            break;
        }
    }
}
//----------------------------------------------------------------------------------------------------
void MainWindow::vSetStartState(TrajPointUAV oStartStateUAV)
{
    oStartStateUAV._vecR.rdX() = 0.;
    oStartStateUAV._vecR.rdY() = 10.;
    oStartStateUAV._vecR.rdZ() = 0.;
    oStartStateUAV.V = 50.;
    oStartStateUAV.theta = 0.1;
    oStartStateUAV.psi = 0.;
    oStartStateUAV.nxa = 0.;
    oStartStateUAV.nya = 0.;
    oStartStateUAV.dnya = 0.;
    oStartStateUAV.nza = 0.;
    oStartStateUAV.gamma = 0.;

    _pUAV->vSetStartState(oStartStateUAV);
}
//----------------------------------------------------------------------------------------------------
void MainWindow::vSetGuidanceMethod()
{
    if (ui->pRB_Chase->isChecked()){
        _pUAV->vSetGuidanceMethod(Chase);
    }
    else if (ui->pRB_Parallel->isChecked()){
        _pUAV->vSetGuidanceMethod(ParallelApproach);
    }
    else if (ui->pRB_Proportional->isChecked()){
        _pUAV->vSetGuidanceMethod(ProportionalApproach);
    }
}
//----------------------------------------------------------------------------------------------------
void MainWindow::vSetTargetMoveType()
{
    TrajPointTarget oStartStateTarg;

    if (ui->pRB_Linear->isChecked()){

        _pTarget->vSetTargetMoveType(Linear);

        oStartStateTarg._vecR.rdX() = ui->pDSB_X->value();
        oStartStateTarg._vecR.rdY() = ui->pDSB_Y->value();
        oStartStateTarg._vecR.rdZ() = ui->pDSB_Z->value();
        oStartStateTarg._vecV.rdX() = ui->pDSB_Vx->value();
        oStartStateTarg._vecV.rdY() = ui->pDSB_Vy->value();
        oStartStateTarg._vecV.rdZ() = ui->pDSB_Vz->value();
        _pTarget->vSetStartState(oStartStateTarg);
    }
    else if (ui->pRB_Static->isChecked()){

        _pTarget->vSetTargetMoveType(Static);

        oStartStateTarg._vecR.rdX() = ui->pDSB_X->value();
        oStartStateTarg._vecR.rdY() = ui->pDSB_Y->value();
        oStartStateTarg._vecR.rdZ() = ui->pDSB_Z->value();
        oStartStateTarg._vecV.setVect();
        _pTarget->vSetStartState(oStartStateTarg);
    }
    else if (ui->pRB_Snake->isChecked()){
        _pTarget->vSetTargetMoveType(Snake);

        oStartStateTarg._vecR.rdX() = ui->pDSB_X->value();
        oStartStateTarg._vecR.rdY() = ui->pDSB_Y->value();
        oStartStateTarg._vecR.rdZ() = ui->pDSB_Z->value();
        oStartStateTarg._vecV.setVect(0., 0. ,-50.);

        _pTarget->vSetStartState(oStartStateTarg);
    }
    else if (ui->pRB_Turn->isChecked()){
        _pTarget->vSetTargetMoveType(Turn);

        oStartStateTarg._vecR.rdX() = ui->pDSB_X->value();
        oStartStateTarg._vecR.rdY() = ui->pDSB_Y->value();
        oStartStateTarg._vecR.rdZ() = ui->pDSB_Z->value();
        oStartStateTarg._vecV.setVect(0., 0. ,-50.);

        _pTarget->vSetStartState(oStartStateTarg);
    }
}
//----------------------------------------------------------------------------------------------------
void MainWindow::vCalcAccuracy()
{
    double dUAVX = _pUAV->dGetUAVX();
    double dUAVY = _pUAV->dGetUAVY();
    double dUAVZ = _pUAV->dGetUAVZ();

    double dTargX = _pTarget->dGetTargX();
    double dTargY = _pTarget->dGetTargY();
    double dTargZ = _pTarget->dGetTargZ();

    _dAccuracy = sqrt(pow(dUAVX - dTargX, 2) + pow(dUAVY - dTargY, 2) + pow(dUAVZ - dTargZ, 2));
}
//----------------------------------------------------------------------------------------------------
void MainWindow::vCalcMeetPoint()
{
    _vecMP_UAV.setVect(_pUAV->dGetUAVX(), _pUAV->dGetUAVY(), _pUAV->dGetUAVZ());
    _vecMP_Target.setVect(_pTarget->dGetTargX(), _pTarget->dGetTargY(), _pTarget->dGetTargZ());
}
//----------------------------------------------------------------------------------------------------
void MainWindow::vSaveModelInfo(D3 vecRUAV, D3 vecRTarg, D3 vecRTargMFR, double dT)
{
    vecRUAV.rdX() = _pUAV->dGetUAVX();
    vecRUAV.rdY() = _pUAV->dGetUAVY();
    vecRUAV.rdZ() = _pUAV->dGetUAVZ();

    vecRTarg.rdX() = _pTarget->dGetTargX();
    vecRTarg.rdY() = _pTarget->dGetTargY();
    vecRTarg.rdZ() = _pTarget->dGetTargZ();

    vecRTargMFR.rdX() = _pMFR->dGetTargX();
    vecRTargMFR.rdY() = _pMFR->dGetTargY();
    vecRTargMFR.rdZ() = _pMFR->dGetTargZ();

    _vecPointsUAV.push_back(vecRUAV);
    _vecPointsTarg.push_back(vecRTarg);

    _pUAVSeriesXY->append(vecRUAV.dX(), vecRUAV.dY());
    _pUAVSeriesXZ->append(vecRUAV.dX(), vecRUAV.dZ());
    _pTargSeriesXY->append(vecRTarg.dX(), vecRTarg.dY());
    _pTargSeriesXZ->append(vecRTarg.dX(), vecRTarg.dZ());

    _pOpticSeriesCatch->append(dT, _pOpticUAV->bGetCatchFlag());
    _pMFRSeriesCatch->append(dT, _pMFR->bGetVisibleFlag());

    if (_pMFR->bGetVisibleFlag()){
        _pTargSeriesXZ_MFR->append(vecRTargMFR.dX(), vecRTargMFR.dZ());
        _pTargSeriesXY_MFR->append(vecRTargMFR.dX(), vecRTargMFR.dY());
        _pUAVSeriesXY_MFR->append(vecRUAV.dX(), vecRUAV.dY());
        _pUAVSeriesXZ_MFR->append(vecRUAV.dX(), vecRUAV.dZ());
    }
}
//----------------------------------------------------------------------------------------------------
void MainWindow::on_pPB_Test_clicked()
{
    _pTest = new Test();

    if (ui->pRB_Chase->isChecked()){
        _pTest->vSetGuidanceMethod(Chase);
    }
    else if (ui->pRB_Parallel->isChecked()){
        _pTest->vSetGuidanceMethod(ParallelApproach);
    }
    else if (ui->pRB_Proportional->isChecked()){
        _pTest->vSetGuidanceMethod(ProportionalApproach);
    }

    if (ui->pRB_Linear->isChecked()){
        _pTest->vSetTargetMoveType(Linear);
    }
    else if (ui->pRB_Static->isChecked()){
        _pTest->vSetTargetMoveType(Static);
    }
    else if (ui->pRB_Snake->isChecked()){
        _pTest->vSetTargetMoveType(Snake);
    }
    else if (ui->pRB_Turn->isChecked()){
        _pTest->vSetTargetMoveType(Turn);
    }

    _pTest->vOperate();
    _vecAccuracyTest = _pTest->vecGetAccuracy();

    double dMO = _pTest->dCalcMO(_vecAccuracyTest);
    double dSCO = _pTest->dCalcSKO(dMO, _vecAccuracyTest);
    int iOpticCounter = _pTest->iGetOpticCounter();

    ui->pLE_MO->setText(QString::number(dMO));
    ui->pLE_SCO->setText(QString::number(dSCO));
    ui->pLE_Optic->setText(QString::number(iOpticCounter));

    vSetHistogram();
}
//----------------------------------------------------------------------------------------------------
void MainWindow::on_pPB_Save_clicked()
{
    QFile file("traj.csv");
    if (!file.open(QIODevice::WriteOnly | QIODevice::Text)) {
        qWarning("Не удалось открыть файл для записи");
        return;
    }

    QTextStream stream(&file);
    stream.setEncoding(QStringConverter::Utf8);

    const int maxSize = qMax(_vecPointsUAV.size(), _vecPointsTarg.size());

    for (int i = 0; i < maxSize; ++i) {
        QStringList row;

        // Добавляем данные из первого вектора
        if (i < _vecPointsUAV.size()) {
            row << QString::number(_vecPointsUAV[i].dX(), 'f', 3)
                << QString::number(_vecPointsUAV[i].dY(), 'f', 3)
                << QString::number(_vecPointsUAV[i].dZ(), 'f', 3);
        } else {
            row << "" << "" << "";
        }

        // Добавляем данные из второго вектора
        if (i < _vecPointsTarg.size()) {
            row << QString::number(_vecPointsTarg[i].dX(), 'f', 3)
                << QString::number(_vecPointsTarg[i].dY(), 'f', 3)
                << QString::number(_vecPointsTarg[i].dZ(), 'f', 3);
        } else {
            row << "" << "" << "";
        }

        stream << row.join(',') << "\n";
    }
    file.close();
}
//----------------------------------------------------------------------------------------------------
void MainWindow::vInitCharts()
{
    _pChartXY = new QChart();
    _pChartViewXY = new QChartView(_pChartXY);
    _pChartXZ = new QChart();
    _pChartViewXZ = new QChartView(_pChartXZ);
    _pChartXY_MFR = new QChart();
    _pChartViewXY_MFR = new QChartView(_pChartXY_MFR);
    _pChartXZ_MFR = new QChart();
    _pChartViewXZ_MFR = new QChartView(_pChartXZ_MFR);
    _pChartMFRCatch = new QChart();
    _pChartViewMFRCatch = new QChartView(_pChartMFRCatch);
    _pChartOpticCatch = new QChart();
    _pChartViewOpticCatch = new QChartView(_pChartOpticCatch);

    _pUAVSeriesXY = nullptr;
    _pTargSeriesXY = nullptr;
    _pUAVSeriesXZ = nullptr;
    _pTargSeriesXZ = nullptr;
    _pTargSeriesXY_MFR = nullptr;
    _pTargSeriesXZ_MFR = nullptr;
    _pUAVSeriesXZ_MFR = nullptr;
    _pUAVSeriesXY_MFR = nullptr;
    _pMFRSeriesCatch = nullptr;
    _pOpticSeriesCatch = nullptr;

    _pChartViewHistgram = nullptr;
}
//----------------------------------------------------------------------------------------------------
void MainWindow::vChartSet()
{
    _pUAVSeriesXY = new QLineSeries();
    _pTargSeriesXY = new QLineSeries();
    _pUAVSeriesXZ = new QLineSeries();
    _pTargSeriesXZ = new QLineSeries();
    _pTargSeriesXY_MFR = new QLineSeries();
    _pTargSeriesXZ_MFR = new QLineSeries();
    _pUAVSeriesXY_MFR = new QLineSeries();
    _pUAVSeriesXZ_MFR = new QLineSeries();
    _pOpticSeriesCatch = new QLineSeries();
    _pMFRSeriesCatch = new QLineSeries();

    QPen oPenUAV;
    oPenUAV.setColor(Qt::blue);
    oPenUAV.setWidth(3);
    oPenUAV.setStyle(Qt::SolidLine);

    QPen oPenTarg;
    oPenTarg.setColor(Qt::red);
    oPenTarg.setWidth(3);
    oPenTarg.setStyle(Qt::SolidLine);

    _pUAVSeriesXY->setName("БПЛА");
    _pTargSeriesXY->setName("Цель");
    _pUAVSeriesXZ->setName("БПЛА");
    _pTargSeriesXZ->setName("Цель");
    _pTargSeriesXY_MFR->setName("Цель");
    _pTargSeriesXZ_MFR->setName("Цель");
    _pUAVSeriesXY_MFR->setName("БПЛА");
    _pUAVSeriesXZ_MFR->setName("БПЛА");
    _pUAVSeriesXY->setPen(oPenUAV);
    _pTargSeriesXY->setPen(oPenTarg);
    _pUAVSeriesXZ->setPen(oPenUAV);
    _pTargSeriesXZ->setPen(oPenTarg);
    _pTargSeriesXY_MFR->setPen(oPenTarg);
    _pTargSeriesXZ_MFR->setPen(oPenTarg);
    _pUAVSeriesXZ_MFR->setPen(oPenUAV);
    _pUAVSeriesXY_MFR->setPen(oPenUAV);

    _pChartXY->removeAxis(_pAxisX1);
    _pChartXZ->removeAxis(_pAxisX2);
    _pChartXY->removeAxis(_pAxisY);
    _pChartXZ->removeAxis(_pAxisZ);
    _pChartXY_MFR->removeAxis(_pAxisMFRX1);
    _pChartXZ_MFR->removeAxis(_pAxisMFRX2);
    _pChartXY_MFR->removeAxis(_pAxisMFRY);
    _pChartXZ_MFR->removeAxis(_pAxisMFRZ);
    _pChartMFRCatch->removeAxis(_pAxisMFRT);
    _pChartMFRCatch->removeAxis(_pAxisMFRFlag);
    _pChartOpticCatch->removeAxis(_pAxisOpticT);
    _pChartOpticCatch->removeAxis(_pAxisOpticFlag);

    // Настраиваем оси X, Y, Z
    _pAxisX1 = new QValueAxis;
    _pAxisX1->setRange(0, 100000);  // Диапазон по оси X
    _pAxisX1->setTitleText("X, м");

    _pAxisY = new QValueAxis;
    _pAxisY->setRange(0, 5000);   // Диапазон по оси Y
    _pAxisY->setTitleText("Y, м");

    _pAxisX2 = new QValueAxis;
    _pAxisX2->setRange(0, 100000);  // Диапазон по оси X
    _pAxisX2->setTitleText("X, м");

    _pAxisZ = new QValueAxis;
    _pAxisZ->setRange(-15000, 15000);   // Диапазон по оси Z
    _pAxisZ->setTitleText("Z, м");

    _pAxisMFRX1 = new QValueAxis;
    _pAxisMFRX1->setRange(0, 100000);  // Диапазон по оси X
    _pAxisMFRX1->setTitleText("X, м");

    _pAxisMFRY = new QValueAxis;
    _pAxisMFRY->setRange(0, 5000);   // Диапазон по оси Y
    _pAxisMFRY->setTitleText("Y, м");

    _pAxisMFRX2 = new QValueAxis;
    _pAxisMFRX2->setRange(0, 100000);  // Диапазон по оси X
    _pAxisMFRX2->setTitleText("X, м");

    _pAxisMFRZ = new QValueAxis;
    _pAxisMFRZ->setRange(-15000, 15000);   // Диапазон по оси Z
    _pAxisMFRZ->setTitleText("Z, м");

    _pAxisMFRT = new QValueAxis;
    _pAxisMFRT->setTitleText("T, c");
    _pAxisMFRFlag = new QValueAxis;
    _pAxisMFRFlag->setTitleText("Признак");
    _pAxisOpticT = new QValueAxis;
    _pAxisOpticT->setTitleText("T, c");
    _pAxisOpticFlag = new QValueAxis;
    _pAxisOpticFlag->setTitleText("Признак");

    // Добавляем оси на график
    _pChartXY->addAxis(_pAxisX1, Qt::AlignBottom);
    _pChartXY->addAxis(_pAxisY, Qt::AlignLeft);
    _pChartXZ->addAxis(_pAxisX2, Qt::AlignBottom);
    _pChartXZ->addAxis(_pAxisZ, Qt::AlignLeft);
    _pChartXY_MFR->addAxis(_pAxisMFRX1, Qt::AlignBottom);
    _pChartXY_MFR->addAxis(_pAxisMFRY, Qt::AlignLeft);
    _pChartXZ_MFR->addAxis(_pAxisMFRX2, Qt::AlignBottom);
    _pChartXZ_MFR->addAxis(_pAxisMFRZ, Qt::AlignLeft);
    _pChartMFRCatch->addAxis(_pAxisMFRT, Qt::AlignBottom);
    _pChartMFRCatch->addAxis(_pAxisMFRFlag, Qt::AlignLeft);
    _pChartOpticCatch->addAxis(_pAxisOpticT, Qt::AlignBottom);
    _pChartOpticCatch->addAxis(_pAxisOpticFlag, Qt::AlignLeft);

    ui->pVL_XY->addWidget(_pChartViewXY);
    ui->pVL_XZ->addWidget(_pChartViewXZ);
    ui->pVL_MFRXY->addWidget(_pChartViewXY_MFR);
    ui->pVL_MFRXZ->addWidget(_pChartViewXZ_MFR);
    ui->pVL_Optic->addWidget(_pChartViewOpticCatch);
    ui->pVL_MFR->addWidget(_pChartViewMFRCatch);
}
//----------------------------------------------------------------------------------------------------
void MainWindow::vSetChart()
{
    // Добавляем серии на график
    _pChartXY->addSeries(_pUAVSeriesXY);
    _pChartXY->addSeries(_pTargSeriesXY);
    _pChartXZ->addSeries(_pUAVSeriesXZ);
    _pChartXZ->addSeries(_pTargSeriesXZ);
    _pChartXZ_MFR->addSeries(_pTargSeriesXZ_MFR);
    _pChartXZ_MFR->addSeries(_pUAVSeriesXZ_MFR);
    _pChartXY_MFR->addSeries(_pTargSeriesXY_MFR);
    _pChartXY_MFR->addSeries(_pUAVSeriesXY_MFR);
    _pChartOpticCatch->addSeries(_pOpticSeriesCatch);
    _pChartMFRCatch->addSeries(_pMFRSeriesCatch);

    // Привязываем серии к осям
    _pUAVSeriesXY->attachAxis(_pAxisX1);
    _pUAVSeriesXY->attachAxis(_pAxisY);
    _pTargSeriesXY->attachAxis(_pAxisX1);
    _pTargSeriesXY->attachAxis(_pAxisY);
    _pUAVSeriesXZ->attachAxis(_pAxisX2);
    _pUAVSeriesXZ->attachAxis(_pAxisZ);
    _pTargSeriesXZ->attachAxis(_pAxisX2);
    _pTargSeriesXZ->attachAxis(_pAxisZ);
    _pTargSeriesXY_MFR->attachAxis(_pAxisMFRX1);
    _pTargSeriesXY_MFR->attachAxis(_pAxisMFRY);
    _pTargSeriesXZ_MFR->attachAxis(_pAxisMFRX2);
    _pTargSeriesXZ_MFR->attachAxis(_pAxisMFRZ);
    _pUAVSeriesXY_MFR->attachAxis(_pAxisMFRX1);
    _pUAVSeriesXY_MFR->attachAxis(_pAxisMFRY);
    _pUAVSeriesXZ_MFR->attachAxis(_pAxisMFRX2);
    _pUAVSeriesXZ_MFR->attachAxis(_pAxisMFRZ);
    _pMFRSeriesCatch->attachAxis(_pAxisMFRT);
    _pMFRSeriesCatch->attachAxis(_pAxisMFRFlag);
    _pOpticSeriesCatch->attachAxis(_pAxisOpticT);
    _pOpticSeriesCatch->attachAxis(_pAxisOpticFlag);

}
//----------------------------------------------------------------------------------------------
void MainWindow::vSetHistogram()
{
    double dMinVal = *std::min_element(_vecAccuracyTest.begin(), _vecAccuracyTest.end());
    double dMaxVal = *std::max_element(_vecAccuracyTest.begin(), _vecAccuracyTest.end());
    double dRange = dMaxVal - dMinVal;
    int iBinCount = 5;
    double dBinWidth = dRange/ iBinCount;

    // Создаем бинны и подсчитываем частоты
    QBarSet *barSet = new QBarSet("Частота");
    QVector<int> frequencies(iBinCount, 0);

    for (double value : _vecAccuracyTest) {
        int binIndex = std::min(static_cast<int>((value - dMinVal) / dBinWidth), iBinCount - 1);
        frequencies[binIndex]++;
    }

    // Добавляем данные в столбцы
    for (int freq : frequencies) {
        *barSet << freq;
    }

    // Создаем серию и добавляем в график
    QBarSeries *series = new QBarSeries();
    series->append(barSet);

    QChart *chart = new QChart();
    chart->addSeries(series);
    chart->setAnimationOptions(QChart::SeriesAnimations);
    chart->legend();

    // Настраиваем оси X (бинны)
    QStringList categories;
    for (int i = 0; i < iBinCount; ++i) {
        double binStart = dMinVal + i * dBinWidth;
        double binEnd = binStart + dBinWidth;
        categories << QString("%1-%2").arg(binStart, 0, 'f', 1).arg(binEnd, 0, 'f', 1);
    }

    QBarCategoryAxis *axisX = new QBarCategoryAxis();
    axisX->append(categories);
    axisX->setTitleText("Точность, м");
    chart->addAxis(axisX, Qt::AlignBottom);
    series->attachAxis(axisX);

    // Настраиваем ось Y (частота)
    QValueAxis *axisY = new QValueAxis();
    axisY->setTitleText("Частота");
    chart->addAxis(axisY, Qt::AlignLeft);
    series->attachAxis(axisY);

    if (_pChartViewHistgram != nullptr){
        ui->pVL_Test->removeWidget(_pChartViewHistgram);
        delete _pChartViewHistgram;
    }

    _pChartViewHistgram = new QChartView(chart);
    ui->pVL_Test->addWidget(_pChartViewHistgram);

    _vecAccuracyTest.clear();
}
//----------------------------------------------------------------------------------------------
void MainWindow::vDelSeriesPtr()
{
    if (_pUAVSeriesXY) {
        delete _pUAVSeriesXY;
        _pUAVSeriesXY = nullptr;
    }
    if (_pTargSeriesXY) {
        delete _pTargSeriesXY;
        _pTargSeriesXY = nullptr;
    }
    if (_pUAVSeriesXZ) {
        delete _pUAVSeriesXZ;
        _pUAVSeriesXZ = nullptr;
    }
    if (_pTargSeriesXZ) {
        delete _pTargSeriesXZ;
        _pTargSeriesXZ = nullptr;
    }
    if (_pTargSeriesXZ_MFR) {
        delete _pTargSeriesXZ_MFR;
        _pTargSeriesXZ_MFR = nullptr;
    }
    if (_pTargSeriesXY_MFR) {
        delete _pTargSeriesXY_MFR;
        _pTargSeriesXY_MFR = nullptr;
    }
    if (_pUAVSeriesXY_MFR) {
        delete _pUAVSeriesXY_MFR;
        _pUAVSeriesXY_MFR = nullptr;
    }
    if (_pUAVSeriesXZ_MFR) {
        delete _pUAVSeriesXZ_MFR;
        _pUAVSeriesXZ_MFR = nullptr;
    }
    if (_pOpticSeriesCatch) {
        delete _pOpticSeriesCatch;
        _pOpticSeriesCatch = nullptr;
    }
    if (_pMFRSeriesCatch) {
        delete _pMFRSeriesCatch;
        _pMFRSeriesCatch = nullptr;
    }
}
//----------------------------------------------------------------------------------------------
void MainWindow::vSetModelInfo()
{
    ui->pLE_D->setText(QString::number(_dAccuracy));
    ui->pLE_Tm->setText(QString::number(_dModelTime));
    ui->pLE_To->setText(QString::number(_dOpticTime));
    ui->pLE_MPUAV->setText(QString::number(static_cast<int>(_vecMP_UAV.dX()))+", "
                           +QString::number(static_cast<int>(_vecMP_UAV.dY()))+", "
                           +QString::number(static_cast<int>(_vecMP_UAV.dZ())));
    ui->pLE_MPTarg->setText(QString::number(static_cast<int>(_vecMP_Target.dX()))+", "
                            +QString::number(static_cast<int>(_vecMP_Target.dY()))+", "
                            +QString::number(static_cast<int>(_vecMP_Target.dZ())));
}
//----------------------------------------------------------------------------------------------
