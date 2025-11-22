#include "MFR.h"
//----------------------------------------------------------------------------------------------------
MFR::MFR(UAV* pUAV, Target* pTarget):
    _pUAV(pUAV),
    _pTarget(pTarget)
{
    _vecR_MFR.setVect();
    // _vecR_MFR.rdX() = 0.;
    // _vecR_MFR.rdY() = 0.;
    // _vecR_MFR.rdZ() = 0.;

    _dPt = 2000.;
    _dG = 1000.;
    _dLambda = 0.03;
    _dSigma = 5.0;
    _dL = 2.;
    _dPr_min = 1e-16;
    _dSNR = 0.;
    _dSCO = 0.;
    _dSCO0 = 5.;
    _dSNR0 = 1.;

    _bIsVisible = false;

}
//----------------------------------------------------------------------------------------------------
void MFR::vOperate()
{
    _oTrajPointTarget = _pTarget->oGetTrajPoint();
    vCalcNoisyCoord(_oTrajPointTarget._vecR);

    if (_bIsVisible){
        _pUAV->vSetMFRCatchFlag(true);
        _pUAV->vSetTargetCoordMFR(_vecR_TargetNoise.dX(),_vecR_TargetNoise.dY(), _vecR_TargetNoise.dZ());
        _pUAV->vSetTargetV(_oTrajPointTarget._vecV.dX(), _oTrajPointTarget._vecV.dY(), _oTrajPointTarget._vecV.dZ());
    }
    else{
        _pUAV->vSetMFRCatchFlag(false);
    }
}
//----------------------------------------------------------------------------------------------------
void MFR::vCalcNoisyCoord(D3 vecTrueCoord)
{
    double dDistance;
    double dX = vecTrueCoord.dX() - _vecR_MFR.dX();
    double dY = vecTrueCoord.dY() - _vecR_MFR.dY();
    double dZ = vecTrueCoord.dZ() - _vecR_MFR.dZ();
    dDistance = sqrt(pow(dX, 2) + pow(dY, 2) + pow(dZ, 2));

    vCheckVisibility(dDistance);

    if (_dPr > _dPr_min){

        _bIsVisible = true;

        vCalculateSNR(dDistance);
        vSNRToSCO();

        double dNoiseX = generateStandardNormal() * _dSCO;
        double dNoiseY = generateStandardNormal() * _dSCO;
        double dNoiseZ = generateStandardNormal() * _dSCO;

        _vecR_TargetNoise.rdX() = vecTrueCoord.dX() + dNoiseX;
        _vecR_TargetNoise.rdY() = vecTrueCoord.dY() + dNoiseY;
        _vecR_TargetNoise.rdZ() = vecTrueCoord.dZ() + dNoiseZ;
    }
    else{
        _bIsVisible = false;
   }
}
//----------------------------------------------------------------------------------------------------
void MFR::vCalculateSNR(double dDistance)
{
    double numerator = _dPt * pow(_dG, 2) * pow(_dLambda, 2) * _dSigma;
    double denominator = pow(4 * M_PI, 3) * pow(dDistance, 4) * _dL * _dPr_min;
    _dSNR = numerator / denominator;
}
//----------------------------------------------------------------------------------------------------
void MFR::vSNRToSCO()
{
    _dSCO = _dSCO0 + (sqrt(_dSNR0)/sqrt(_dSNR))*25;
}
//----------------------------------------------------------------------------------------------------
void MFR::vCheckVisibility(double dDistance)
{
    double numerator = _dPt * pow(_dG, 2) * pow(_dLambda, 2) * _dSigma;
    double denominator =  pow(4 * M_PI, 3) * pow(dDistance, 4) * _dL;
    _dPr = numerator/denominator;
}
//----------------------------------------------------------------------------------------------------
double MFR::generateStandardNormal()
{
    static const double two_pi = 2.0 * M_PI;

    double u1, u2;
    do {
        u1 = QRandomGenerator::global()->generateDouble(); // [0, 1)
        u2 = QRandomGenerator::global()->generateDouble();
    } while (u1 <= std::numeric_limits<double>::epsilon());

    return sqrt(-2.0 * log(u1)) * cos(two_pi * u2);
}
//----------------------------------------------------------------------------------------------------
