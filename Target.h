#ifndef TARGET_H
#define TARGET_H
//----------------------------------------------------------------------------------------------------
#include "AirObject.h"
#include "D3.h"
//----------------------------------------------------------------------------------------------------
struct TrajPointTarget {
    D3 _vecR;
    D3 _vecV;
    D3 _vecW;
};
//----------------------------------------------------------------------------------------------------
enum MoveType {

    /** Неподвижная */
    Static,

    /** Линейное движение */
    Linear,

    /** Змейка */
    Snake,

    /** Поворот */
    Turn
};
//----------------------------------------------------------------------------------------------------
class Target : public AirObject
{
public:

    /** Конструктор */
    Target();

    /** Интегрирование */
    virtual void vIntegr(double dDeltaT) override;

    /** Работа */
    virtual void vOperate() override;

    /** Управление */
    virtual void vControl() override;

    /** Устанавливает стартовое состояние цели */
    void vSetStartState(TrajPointTarget);

    /** Устанавливает тип движения цели */
    void vSetTargetMoveType(MoveType enMoveType);

    /** Возвращает X цели*/
    double dGetTargX(){return _oTrajPoint._vecR.dX();}

    /** Возвращает Y цели */
    double dGetTargY(){return _oTrajPoint._vecR.dY();}

    /** Возвращает Z цели */
    double dGetTargZ(){return _oTrajPoint._vecR.dZ();}

    /** Возвращает состояние цели */
    TrajPointTarget oGetTrajPoint(){return _oTrajPoint;}

private:

    /** Актуальное состояние */
    TrajPointTarget _oTrajPoint;

    /** Тип движения цели */
    MoveType _enMoveType;

    double _dWSnake;

    double _dWTurn;

    double _dTCounter;
};
//----------------------------------------------------------------------------------------------------
#endif // TARGET_H
