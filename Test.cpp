#include "Test.h"
//----------------------------------------------------------------------------------------------------
Test::Test()
{
    _iOpticCounter = 0;
    _bOptic = false;
}
//----------------------------------------------------------------------------------------------------
void Test::vOperate()
{
    for (int iIndex=0; iIndex < 100; ++iIndex){

        _pUAV = new UAV();
        _pTarget = new Target();
        _pMFR = new MFR(_pUAV, _pTarget);
        _pOpticUAV = new OpticUAV(_pUAV, _pTarget);
        _vecObjects = {_pTarget, _pUAV};

        vSetGuidanceMethodToUAV();
        vSetTargetMoveTypeToTarget();

        double dt = 0.01;
        double t_max = 1500.;

        _pUAV->vSetDeltaT(dt);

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

            if (_pOpticUAV->bGetCatchFlag() && !_bOptic){
                _iOpticCounter+=1;
                _bOptic = true;
            }

            if (_pUAV->bGetHitFlag()){
                vCalcAccuracy();
                _vecAccuracy.push_back(_dAccuracy);
                _bOptic = false;
                break;
            }
        }
    }
}
//----------------------------------------------------------------------------------------------------
void Test::vSetStartState(TrajPointUAV oStartStateUAV)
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
void Test::vCalcAccuracy()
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
void Test::vSetGuidanceMethodToUAV()
{
    if (_enGuidanceMethod == Chase){
        _pUAV->vSetGuidanceMethod(Chase);
    }
    else if (_enGuidanceMethod == ParallelApproach){
        _pUAV->vSetGuidanceMethod(ParallelApproach);
    }
    else if (_enGuidanceMethod == ProportionalApproach){
        _pUAV->vSetGuidanceMethod(ProportionalApproach);
    }
}
//----------------------------------------------------------------------------------------------------
void Test::vSetTargetMoveTypeToTarget()
{
    TrajPointTarget oStartStateTarg;

    if (_enMoveType == Linear){

        _pTarget->vSetTargetMoveType(Linear);

        oStartStateTarg._vecR.rdX() = QRandomGenerator::global()->generateDouble() * 10000. + 100000.;
        oStartStateTarg._vecR.rdY() = QRandomGenerator::global()->generateDouble() * 1000. + 500.;
        oStartStateTarg._vecR.rdZ() = QRandomGenerator::global()->generateDouble() * 500.;
        oStartStateTarg._vecV.rdX() = QRandomGenerator::global()->generateDouble() * -30. - 20.;
        oStartStateTarg._vecV.rdY() = QRandomGenerator::global()->generateDouble() * 2.;
        oStartStateTarg._vecV.rdZ() = QRandomGenerator::global()->generateDouble() * 2.;
        _pTarget->vSetStartState(oStartStateTarg);
    }
    else if (_enMoveType == Static){

        _pTarget->vSetTargetMoveType(Static);

        oStartStateTarg._vecR.rdX() = QRandomGenerator::global()->generateDouble() * 20000. + 30000.;
        oStartStateTarg._vecR.rdY() = QRandomGenerator::global()->generateDouble() * 1000. + 500.;
        oStartStateTarg._vecR.rdZ() = QRandomGenerator::global()->generateDouble() * 500.;
        oStartStateTarg._vecV.setVect();
        _pTarget->vSetStartState(oStartStateTarg);
    }
    else if (_enMoveType == Snake){
        _pTarget->vSetTargetMoveType(Snake);

        oStartStateTarg._vecR.rdX() = QRandomGenerator::global()->generateDouble() * 1000. + 100000.;
        oStartStateTarg._vecR.rdY() = QRandomGenerator::global()->generateDouble() * 1000. + 500.;
        oStartStateTarg._vecR.rdZ() = QRandomGenerator::global()->generateDouble() * 500.;
        oStartStateTarg._vecV.setVect(0., 0. ,-50.);

        _pTarget->vSetStartState(oStartStateTarg);
    }
    else if (_enMoveType == Turn){
        _pTarget->vSetTargetMoveType(Turn);

        oStartStateTarg._vecR.rdX() = QRandomGenerator::global()->generateDouble() * 10000. + 100000.;
        oStartStateTarg._vecR.rdY() = QRandomGenerator::global()->generateDouble() * 1000. + 500.;
        oStartStateTarg._vecR.rdZ() = QRandomGenerator::global()->generateDouble() * 500.;
        oStartStateTarg._vecV.setVect(0., 0. ,-50.);

        _pTarget->vSetStartState(oStartStateTarg);
    }
}
//----------------------------------------------------------------------------------------------------
double Test::dCalcMO(QVector<double> vecAccuracy)
{
    double dSum = 0.;
    for (double dVal : vecAccuracy){
        dSum += dVal;
    }
    double dMO =  dSum/vecAccuracy.size();

    return dMO;
}
//----------------------------------------------------------------------------------------------------
double Test::dCalcSKO(double dMO, QVector<double> vecAccuracy)
{
    double dSquareSum = 0.;
    for (double dVal : vecAccuracy){
        dSquareSum += pow(dVal - dMO, 2);
    }
    double dSCO = sqrt(dSquareSum/vecAccuracy.size());

    return dSCO;
}
//----------------------------------------------------------------------------------------------------
void Test::vSetGuidanceMethod(GuidanceMethods enMethod)
{
    _enGuidanceMethod = enMethod;
}
//----------------------------------------------------------------------------------------------------
void Test::vSetTargetMoveType(MoveType enMoveType)
{
    _enMoveType = enMoveType;
}
//----------------------------------------------------------------------------------------------------
