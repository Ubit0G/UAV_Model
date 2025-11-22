#ifndef UAV_H
#define UAV_H
//----------------------------------------------------------------------------------------------------
#include "AirObject.h"
#include "D3.h"

#include <QtMath>
//----------------------------------------------------------------------------------------------------
// const double Kv = 0.6;
// const double Ktheta = 0.3;
// const double Kpsi = 0.22;
// const double KH = 0.45;
// const double Kgamma = 0.35;
// const double Kvy = 0.1;

// const double Tnxa = 10.0;
// const double Tnya = 0.05;
// const double Tnza = 1.0;
// const double Tgamma = 2.0;
// const double E = 0.7;

const double Kv = 0.6;
const double Ktheta = 0.3;
const double Kpsi = 5;
const double KH = 0.3; // 0.5 хорошая точность
const double Kgamma = 2.0;
const double Kvy = 0.1;

const double Tnxa = 1.0;
const double Tnya = 0.05;
const double Tnza = 1.0;
const double Tgamma = 0.01;
const double E = 1.0;

const double g = 9.81;
const double V_target = 150.;

const double Nprop =  5.; // Коэффициент метода пропорционального сближения
const double Nparal = 0.1; // Коэффициент метода параллельного сближения
//----------------------------------------------------------------------------------------------------
struct TrajPointUAV {
    D3 _vecR;
    double V;
    double theta;
    double psi;
    double nxa, nya, dnya, nza;
    double gamma;
};
//----------------------------------------------------------------------------------------------------
struct ControlState {
    double _dUnxa;
    double _dUnya;
    double _dUnza;
    double _dUgamma;
};
//----------------------------------------------------------------------------------------------------
enum GuidanceMethods {

    /** Метод погони */
    Chase,

    /** Метод параллельного сближения */
    ParallelApproach,

    /** Метод пропорционального сближения */
    ProportionalApproach

};
//----------------------------------------------------------------------------------------------------
class UAV : public AirObject
{
public:

    /** Конструктор */
    UAV();

    /** Интегрирование */
    virtual void vIntegr(double dt) override;

    /** Работа */
    virtual void vOperate() override;

    /** Управление */
    virtual void vControl() override;

    /** Устанавливает координаты цели c Локатора */
    void vSetTargetCoordMFR(double dX, double dY, double dZ);

    /** Устанавливает координаты цели c Оптики */
    void vSetTargetCoordOptic(double dX, double dY, double dZ);

    /** Устанавливает проекции скорости цели */
    void vSetTargetV(double dVx, double dVy, double dVz);

    /** Устанавливает стартовое состояние */
    void vSetStartState(TrajPointUAV);

    /** Устанавливает флаг захвата цели локатором */
    void vSetMFRCatchFlag(bool bIsMFRCatch);

    /** Устанавливает флаг захвата цели оптикой */
    void vSetOpticCatchFlag(bool bIsOpticCatch);

    /** Устанавливает метод наведения БПЛА */
    void vSetGuidanceMethod(GuidanceMethods enMethod);

    /** Устанавливает шаг интегрирования */
    void vSetDeltaT(double dDeltaT);

    /** Возвращает координаты БПЛА */
    TrajPointUAV oGetTrajPoint(){return _oTrajPoint;}

    /** Возвращает флаг поражения цели */
    bool bGetHitFlag(){return _bHitFlag;}

    /** Возвращает флаг захвата цели оптикой */
    bool bGetOpticCatchFlag(){return _bIsOpticCatch;}

    /** Возвращает дистанцию */
    double dGetDistance(){return _dDistance;}

    /** Возвращает X БПЛА */
    double dGetUAVX(){return _oTrajPoint._vecR.dX();}

    /** Возвращает Y БПЛА */
    double dGetUAVY(){return _oTrajPoint._vecR.dY();}

    /** Возвращает Z БПЛА */
    double dGetUAVZ(){return _oTrajPoint._vecR.dZ();}

    /** Возвращает радиус вектор БПЛА */
    D3 vecGetR(){return _oTrajPoint._vecR;}

    /** Возвращает матрицу перехода из МСК в Скоростную СК */
    std::array<D3,3> oGetM_C(){return _mM_C;}

    /** Возвращает матрицу перехода из Скоростной СК в МСК */
    std::array<D3,3> oGetC_M(){return _mC_M;}

private:

    /** Система уравнений движения */
    void vEquations(TrajPointUAV& roTrajPoint, ControlState& roControlState, TrajPointUAV& roDifTrajPoint);

    /** Расчет матрицы перехода из ССК в МСК и из МСК в ССК */
    void vCalcMatrix();

    /** Методы наведения */
    void vGuidanceMethod(double dX, double dY, double dZ, double dVx, double dVy, double dVz, D3 vecVTrag);

    /** Целевое значение угла курса */
    double _dPsiTarg;

    /** Предыдущее значние угла линии визирования */
    double _dPhiPrev;

    /** Дальность до цели */
    double _dDistance;

    /** Шаг интегрирования */
    double _dDeltaT;

    /** Флаг захвата цели локатором */
    bool _bIsMFRCatch;

    /** Флаг захвата цели оптикой */
    bool _bIsOpticCatch;

    /** Флаг старта */
    bool _bIsStart;

    /** Флаг поражения цели */
    bool _bHitFlag;

    /** Радиус вектор цели с Локатора */
    D3 _vecRTarg_MFR;

    /** Радиус вектор цели с Оптики */
    D3 _vecRTarg_Optic;

    /** Вектор скорости цели */
    D3 _vecVTarg;

    /** Вектор скороти БПЛА */
    D3 _vecV;

    /** Матрица перехода из Скоростную СК в МСК */
    std::array<D3,3> _mC_M;

    /** Матрица перехода из МСК в Скоростную СК */
    std::array<D3,3> _mM_C;

    /** Метод наведния БПЛА */
    GuidanceMethods _enGuidanceMethod;

    /** Актуальное состояние объекта */
    TrajPointUAV _oTrajPoint;

    /** Актуальное состояние управления */
    ControlState _oControlState;
};
//----------------------------------------------------------------------------------------------------
#endif // UAV_H
