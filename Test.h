#ifndef TEST_H
#define TEST_H
//----------------------------------------------------------------------------------------------------
#include "AirObject.h"
#include "UAV.h"
#include "Target.h"
#include "MFR.h"
#include "OpticUAV.h"

#include <QVector>
#include <QRandomGenerator>
//----------------------------------------------------------------------------------------------------
class Test
{
public:

    /** Конструктор */
    Test();

    /** Работа */
    void vOperate();

    /** Возвращает вектор точностей для Линейной цели с пропорциональм сближением*/
    QVector<double> vecGetAccuracy(){return _vecAccuracy;}

    /** Устанавливает метод наведенния БПЛА */
    void vSetGuidanceMethod(GuidanceMethods enMethod);

    /** Устанавливает тип движения цели */
    void vSetTargetMoveType(MoveType enMoveType);

    /** Вычисление мат ожидания по вектору*/
    double dCalcMO(QVector<double> vecAccuracy);

    /** Вычисление СКО по МО и вектору */
    double dCalcSKO(double dMO, QVector<double> vecAccuracy);

    /** Возвращает кол-во захватов оптикой*/
    int iGetOpticCounter(){return _iOpticCounter;}

private:

    /** Начальное состояние БПЛА */
    void vSetStartState(TrajPointUAV oStartStateUAV);

    /** Расчет промаха */
    void vCalcAccuracy();

    /** Устанавоивает метод наведения на БПЛА*/
    void vSetGuidanceMethodToUAV();

    /** Устанавливает тип движения цели на цель*/
    void vSetTargetMoveTypeToTarget();

    /** Промах */
    double _dAccuracy;

    /** Кол-во захватов оптикой */
    int _iOpticCounter;

    bool _bOptic;

    /** Вектор точностей */
    QVector<double> _vecAccuracy;

    /** Контейнер указателей на объекты */
    QVector<AirObject*> _vecObjects;

    /** Метод наведенния БПЛА*/
    GuidanceMethods _enGuidanceMethod;

    /** Тип движения цели */
    MoveType _enMoveType;

    /** Указатель на класс БПЛА */
    UAV* _pUAV;

    /** Указатель на класс Цели */
    Target* _pTarget;

    /** Указатель на класс МФР */
    MFR* _pMFR;

    /** Указатель на класс Оптики */
    OpticUAV* _pOpticUAV;

};
//----------------------------------------------------------------------------------------------------
#endif // TEST_H
