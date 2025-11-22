#ifndef MFR_H
#define MFR_H
//----------------------------------------------------------------------------------------------------
#include "UAV.h"
#include "Target.h"

#include <QRandomGenerator>
#include <cmath>
//----------------------------------------------------------------------------------------------------
class MFR
{
public:

    /** Конструктор */
    MFR(UAV* pUAV, Target* pTarget);

    /** Работа */
    void vOperate();

    /** Возвращает зашумленный X */
    double dGetTargX(){return _vecR_TargetNoise.dX();}

    /** Возвращает зашумленный Y */
    double dGetTargY(){return _vecR_TargetNoise.dY();}

    /** Возвращает зашумленный Z */
    double dGetTargZ(){return _vecR_TargetNoise.dZ();}

    /** Возвращает флаг захвата */
    bool bGetVisibleFlag(){return _bIsVisible;}

private:

    /** Расчет зашумленных координат */
    void vCalcNoisyCoord(D3 vecTrueCoord);

    /** Рассчет отношения сигнал-шум (ОСШ) */
    void vCalculateSNR(double dDistance);

    /** Расчет СКО по ОСШ */
    void vSNRToSCO();

    /** Проверка видиомти цели */
    void vCheckVisibility(double dDistance);

    double generateStandardNormal();

    /** Мощность принятого сигнала [Вт] */
    double _dPr;

    /**  Мощность передатчика [Вт] */
    double _dPt;

    /** Коэффициент усиления антенны */
    double _dG;

    /** Длина волны [м] */
    double _dLambda;

    /** Эффективная площадь рассеяния (ЭПР) цели [м²] */
    double _dSigma;

    /** Системные потери */
    double _dL;

    /** Минимальная обнаруживаемая мощность [Вт] */
    double _dPr_min;

    /** Отношение сигнал-шум */
    double _dSNR;

    double _dSNR0;

    /** СКО */
    double _dSCO;

    /** СКО 0*/
    double _dSCO0;

    /** Флаг видимости цели */
    bool _bIsVisible;

    /** Зашумленный радиус вектор цели */
    D3 _vecR_TargetNoise;

    /** Радиус вектор МФР */
    D3 _vecR_MFR;

    /** Актуальное состояние цели */
    TrajPointTarget _oTrajPointTarget;

    /** Указатель на класс БПЛА */
    UAV* _pUAV;

    /** Указатель на класс Цели*/
    Target* _pTarget;
};
//----------------------------------------------------------------------------------------------------
#endif // MFR_H
