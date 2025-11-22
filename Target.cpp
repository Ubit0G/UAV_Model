#include "Target.h"
//----------------------------------------------------------------------------------------------------
Target::Target()
{
    _oTrajPoint._vecR.setVect();
    _oTrajPoint._vecV.setVect();
    _oTrajPoint._vecW.setVect();

    _dWSnake = -2.;
    _dWTurn = -0.1;
    _dTCounter = 0.;
}
//----------------------------------------------------------------------------------------------------
void Target::vControl()
{
    if (_enMoveType == Snake ){

        // Радиус 1250м

        D3 vecN;
        vecN.rdX() = - _oTrajPoint._vecV.dZ()/_oTrajPoint._vecV.mod();
        vecN.rdY() = 0.;
        vecN.rdZ() = _oTrajPoint._vecV.dX()/_oTrajPoint._vecV.mod();

        _oTrajPoint._vecW.rdX() = vecN.dX()*_dWSnake;
        _oTrajPoint._vecW.rdY() = vecN.dY()*_dWSnake;
        _oTrajPoint._vecW.rdZ() = vecN.dZ()*_dWSnake;

        if (_dTCounter >= 78.5){
            _dWSnake = -_dWSnake;
            _dTCounter = 0.;
        }

    }
    else if(_enMoveType == Turn){

        D3 vecN;
        vecN.rdX() = - _oTrajPoint._vecV.dZ()/_oTrajPoint._vecV.mod();
        vecN.rdY() = 0.;
        vecN.rdZ() = _oTrajPoint._vecV.dX()/_oTrajPoint._vecV.mod();

        _oTrajPoint._vecW.rdX() = vecN.dX()*_dWTurn;
        _oTrajPoint._vecW.rdY() = vecN.dY()*_dWTurn;
        _oTrajPoint._vecW.rdZ() = vecN.dZ()*_dWTurn;
    }
}
//----------------------------------------------------------------------------------------------------
void Target::vIntegr(double dDeltaT)
{
    if (_enMoveType == Snake || _enMoveType == Turn){
        _oTrajPoint._vecV.rdX() += _oTrajPoint._vecW.dX() * dDeltaT;
        _oTrajPoint._vecV.rdY() += _oTrajPoint._vecW.dY() * dDeltaT;
        _oTrajPoint._vecV.rdZ() += _oTrajPoint._vecW.dZ() * dDeltaT;
    }
    _oTrajPoint._vecR.rdX() += _oTrajPoint._vecV.dX() * dDeltaT;
    _oTrajPoint._vecR.rdY() += _oTrajPoint._vecV.dY() * dDeltaT;
    _oTrajPoint._vecR.rdZ() += _oTrajPoint._vecV.dZ() * dDeltaT;

    _dTCounter += dDeltaT;
}
//----------------------------------------------------------------------------------------------------
void Target::vOperate()
{

}
//----------------------------------------------------------------------------------------------------
void Target::vSetStartState(TrajPointTarget oTrajPointTarget)
{
    _oTrajPoint._vecR.rdX() = oTrajPointTarget._vecR.dX();
    _oTrajPoint._vecR.rdY() = oTrajPointTarget._vecR.dY();
    _oTrajPoint._vecR.rdZ() = oTrajPointTarget._vecR.dZ();
    _oTrajPoint._vecV.rdX() = oTrajPointTarget._vecV.dX();
    _oTrajPoint._vecV.rdY() = oTrajPointTarget._vecV.dY();
    _oTrajPoint._vecV.rdZ() = oTrajPointTarget._vecV.dZ();
}
//----------------------------------------------------------------------------------------------------
void Target::vSetTargetMoveType(MoveType enMoveType)
{
    _enMoveType = enMoveType;
}
//----------------------------------------------------------------------------------------------------
