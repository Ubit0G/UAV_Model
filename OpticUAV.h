#ifndef OPTICUAV_H
#define OPTICUAV_H
//----------------------------------------------------------------------------------------------------
#include "Target.h"
#include "UAV.h"
#include "D3.h"
//----------------------------------------------------------------------------------------------------
const double cdVerticalAngle = 56.;
const double cdHorisontalAngle = 69.;
const double cdFocusWidth = 0.024;
const double cdTargetWidthSize = 3.;// метры
const double cdTargetHightSize = 1.;// метры
const double cdPixelWidthSize = 13e-6;
const double cdPixelHightSize = 13e-6;
const double cdMinTargetSize = 4.; // пиксели
//----------------------------------------------------------------------------------------------------
class OpticUAV
{
public:

    /** Конструктор */
    OpticUAV(UAV* pUAV, Target* pTarget);

    /** Работа */
    void vOperate();

    /** Устанавливает флаг старта */
    void vSetStartFlag(bool bStartFlag);

    /** Возвращает флаг захвата */
    bool bGetCatchFlag(){return _bIsCatch;}

private:

    /** Пересчет координат цели из МСК в Скоростную СК */
    void vCalcTargInCCK();

    /** Пересчет координат цели из Скоростной СК в МСК */
    void vCalcTargInMCK(D3 vecRTarg_CCK);

    /** Определяет расстояние до цели */
    void vCalcDistance();

    /** Добавление угловых ошибок */
    void vAddErrors();

    /** Проверка видиомти цели */
    bool bCheckVisibility();

    /** Расчет размера цели в пикселях */
    double dCalcTargInPixel();

    /** Расстояние до цели */
    double _dDistance;

    /** Флаг старта */
    bool _bIsStart;

    /** Флаг захвата */
    bool _bIsCatch;

    /** Ширина цели в пикселях */
    int _iTargetWidth;

    /** Высота цели в пикселях */
    int _iTargetHight;

    /** Матрица перехода из Скоростную СК в МСК */
    std::array<D3,3> _mC_M;

    /** Матрица перехода из МСК в Скоростную СК */
    std::array<D3,3> _mM_C;

    /** Радиус вектор БПЛА в МСК */
    D3 _vecRUAV_MCK;

    /** Радиус вектор цели в МСК */
    D3 _vecRTarg_MCK;

    /** Радиус вектор цели в Скоростной СК */
    D3 _vecRTarg_CCK;

    /** Актуальное состояние цели */
    TrajPointTarget _oTrajPointTarget;

    /** Указатель на класс цели */
    Target* _pTarget;

    /** Указатель на класс БПЛА */
    UAV* _pUAV;
};
//----------------------------------------------------------------------------------------------------
#endif // OPTICUAV_H
