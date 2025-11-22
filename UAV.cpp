#include "UAV.h"
//----------------------------------------------------------------------------------------------------
UAV::UAV()
{
    _oControlState._dUnxa = 0.;
    _oControlState._dUnya = 0.;
    _oControlState._dUnza = 0.;
    _oControlState._dUgamma = 0.;

    _oTrajPoint._vecR.setVect();
    _vecRTarg_MFR.setVect();
    _vecRTarg_Optic.setVect();
    _vecVTarg.setVect();

    _oTrajPoint.V = 0.;
    _oTrajPoint.theta = 0.;
    _oTrajPoint.psi = 0.;
    _oTrajPoint.nxa = 0.;
    _oTrajPoint.nya = 0.;
    _oTrajPoint.dnya = 0.;
    _oTrajPoint.nza = 0.;
    _oTrajPoint.gamma = 0.;

    _dPhiPrev = 0.;
    _dPsiTarg = 0.;

    _bHitFlag = false;
    _bIsMFRCatch = false;
    _bIsOpticCatch = false;
    _bIsStart = false;
}
//----------------------------------------------------------------------------------------------------
void UAV::vEquations(TrajPointUAV &roTrajPoint, ControlState &roControlState, TrajPointUAV &roDifTrajPoint)
{
    roDifTrajPoint._vecR.rdX() = roTrajPoint.V * cos(roTrajPoint.psi) * cos(roTrajPoint.theta);
    roDifTrajPoint._vecR.rdY() = roTrajPoint.V * sin(roTrajPoint.theta);
    roDifTrajPoint._vecR.rdZ() = -roTrajPoint.V * sin(roTrajPoint.psi) * cos(roTrajPoint.theta);
    roDifTrajPoint.V = g * (roTrajPoint.nxa - sin(roTrajPoint.theta));
    roDifTrajPoint.theta = g / roTrajPoint.V * (roTrajPoint.nya * cos(roTrajPoint.gamma) - roTrajPoint.nza * sin(roTrajPoint.gamma) - cos(roTrajPoint.theta));
    roDifTrajPoint.psi = -g / (roTrajPoint.V * cos(roTrajPoint.theta)) * (roTrajPoint.nya * sin(roTrajPoint.gamma) + roTrajPoint.nza * cos(roTrajPoint.gamma));
    roDifTrajPoint.nxa = (roControlState._dUnxa - roTrajPoint.nxa) / Tnxa;
    roDifTrajPoint.nya = roTrajPoint.dnya;
    roDifTrajPoint.nza = (roControlState._dUnza - roTrajPoint.nza) / Tnza;
    roDifTrajPoint.gamma = (roControlState._dUgamma - roTrajPoint.gamma) / Tgamma;
    roDifTrajPoint.dnya = (roControlState._dUnya - roTrajPoint.nya - 2 * E*Tnya * roTrajPoint.dnya) / (Tnya * Tnya);
}
//----------------------------------------------------------------------------------------------------
void UAV::vControl()
{
    vCalcMatrix();

    if (_bIsMFRCatch || _bIsOpticCatch){

        D3 vecRTarg;
        D3 vecVTarg;

        if(_bIsOpticCatch){
            vecRTarg = _vecRTarg_Optic;
            vecVTarg = _vecVTarg;
        }
        else{
            vecRTarg = _vecRTarg_MFR;
            vecVTarg = _vecVTarg;
        }

        // Радиус вектор относительного положения
        D3 vecRelR;
        vecRelR.rdX() = vecRTarg.dX() - _oTrajPoint._vecR.dX();
        vecRelR.rdY() = vecRTarg.dY() - _oTrajPoint._vecR.dY();
        vecRelR.rdZ() = vecRTarg.dZ() - _oTrajPoint._vecR.dZ();
        // double dx = vecRTarg.dX() - _oTrajPoint._vecR.dX();
        // double dy = vecRTarg.dY() - _oTrajPoint._vecR.dY();
        // double dz = vecRTarg.dZ() - _oTrajPoint._vecR.dZ();

        // Вектор относительной скорости
        D3 vecRelV;
        vecRelV.rdX() = _vecV.dX() - vecVTarg.dX();
        vecRelV.rdY() = _vecV.dY() - vecVTarg.dY();
        vecRelV.rdZ() = _vecV.dZ() - vecVTarg.dZ();

        // _dDistance = sqrt(dx * dx + dy * dy + dz * dz);
        _dDistance = vecRelR.mod();

        if (_dDistance < 3.) {
            _bHitFlag = true;
        }
        if (_oTrajPoint._vecR.dY() < 0){
            _bHitFlag = true;
        }
        if (_oTrajPoint._vecR.dX() - vecRTarg.dX() > 0.){
            _bHitFlag = true;
        }

        vGuidanceMethod(vecRelR.dX(), vecRelR.dY(), vecRelR.dZ(), vecRelV.dX(), vecRelV.dY(), vecRelV.dZ(), vecVTarg);
        double H_target = vecRTarg.dY();

        _oControlState._dUnxa = Kv * (V_target - _oTrajPoint.V);
        _oControlState._dUnya = Kvy*(KH * (H_target - _oTrajPoint._vecR.dY()) - _oTrajPoint.V * sin(_oTrajPoint.theta)) + 1.;
        _oControlState._dUnza = 0;
        _oControlState._dUgamma = Kgamma* (Kpsi * (_oTrajPoint.psi- _dPsiTarg ) - _oTrajPoint.gamma);

        if (abs(_oControlState._dUnya) > 1.5){
            _oControlState._dUnya = _oControlState._dUnya/abs(_oControlState._dUnya)*1.5;
        }

        if (abs(_oControlState._dUnxa) > 5.){
            _oControlState._dUnxa = _oControlState._dUnxa/abs(_oControlState._dUnxa)*5.;
        }

        _bIsStart = true;
    }
}
//----------------------------------------------------------------------------------------------------
void UAV::vIntegr(double dDeltaT)
{
    if (_bIsStart){

        TrajPointUAV k1, k2, k3, k4, temp;

        vEquations(_oTrajPoint, _oControlState, k1);
        temp = _oTrajPoint;
        temp._vecR.rdX() += dDeltaT * k1._vecR.dX() / 2;
        temp._vecR.rdY() += dDeltaT * k1._vecR.dY() / 2;
        temp._vecR.rdZ() += dDeltaT * k1._vecR.dZ() / 2;
        temp.V += dDeltaT * k1.V / 2;
        temp.theta += dDeltaT * k1.theta / 2;
        temp.psi += dDeltaT * k1.psi / 2;
        temp.nxa += dDeltaT * k1.nxa / 2;
        temp.nya += dDeltaT * k1.nya / 2;
        temp.nza += dDeltaT * k1.nza / 2;
        temp.gamma += dDeltaT * k1.gamma / 2;
        temp.dnya += dDeltaT * k1.dnya / 2;

        vEquations(temp, _oControlState, k2);
        temp = _oTrajPoint;
        temp._vecR.rdX() += dDeltaT * k2._vecR.dX() / 2;
        temp._vecR.rdY() += dDeltaT * k2._vecR.dY() / 2;
        temp._vecR.rdZ() += dDeltaT * k2._vecR.dZ() / 2;
        temp.V += dDeltaT * k2.V / 2;
        temp.theta += dDeltaT * k2.theta / 2;
        temp.psi += dDeltaT * k2.psi / 2;
        temp.nxa += dDeltaT * k2.nxa / 2;
        temp.nya += dDeltaT * k2.nya / 2;
        temp.nza += dDeltaT * k2.nza / 2;
        temp.gamma += dDeltaT * k2.gamma / 2;
        temp.dnya += dDeltaT * k2.dnya / 2;

        vEquations(temp, _oControlState, k3);
        temp = _oTrajPoint;
        temp._vecR.rdX() += dDeltaT * k3._vecR.dX();
        temp._vecR.rdY() += dDeltaT * k3._vecR.dY();
        temp._vecR.rdZ() += dDeltaT * k3._vecR.dZ();
        temp.V += dDeltaT * k3.V;
        temp.theta += dDeltaT * k3.theta;
        temp.psi += dDeltaT * k3.psi;
        temp.nxa += dDeltaT * k3.nxa;
        temp.nya += dDeltaT * k3.nya;
        temp.nza += dDeltaT * k3.nza;
        temp.gamma += dDeltaT * k3.gamma;
        temp.dnya += dDeltaT * k3.dnya;

        vEquations(temp, _oControlState, k4);

        _oTrajPoint._vecR.rdX() += dDeltaT / 6 * (k1._vecR.dX() + 2 * k2._vecR.dX() + 2 * k3._vecR.dX() + k4._vecR.dX());
        _oTrajPoint._vecR.rdY() += dDeltaT / 6 * (k1._vecR.dY() + 2 * k2._vecR.dY() + 2 * k3._vecR.dY() + k4._vecR.dY());
        _oTrajPoint._vecR.rdZ() += dDeltaT / 6 * (k1._vecR.dZ() + 2 * k2._vecR.dZ() + 2 * k3._vecR.dZ() + k4._vecR.dZ());
        _oTrajPoint.V += dDeltaT / 6 * (k1.V + 2 * k2.V + 2 * k3.V + k4.V);
        _oTrajPoint.theta += dDeltaT / 6 * (k1.theta + 2 * k2.theta + 2 * k3.theta + k4.theta);
        _oTrajPoint.psi += dDeltaT / 6 * (k1.psi + 2 * k2.psi + 2 * k3.psi + k4.psi);
        _oTrajPoint.nxa += dDeltaT / 6 * (k1.nxa + 2 * k2.nxa + 2 * k3.nxa + k4.nxa);
        _oTrajPoint.nya += dDeltaT / 6 * (k1.nya + 2 * k2.nya + 2 * k3.nya + k4.nya);
        _oTrajPoint.nza += dDeltaT / 6 * (k1.nza + 2 * k2.nza + 2 * k3.nza + k4.nza);
        _oTrajPoint.gamma += dDeltaT / 6 * (k1.gamma + 2 * k2.gamma + 2 * k3.gamma + k4.gamma);
        _oTrajPoint.dnya += dDeltaT / 6 * (k1.dnya + 2 * k2.dnya + 2 * k3.dnya + k4.dnya);

        // Вектор скорости БПЛА в ССК
        _vecV.rdX() = _mC_M[0].dX()* _oTrajPoint.V;
        _vecV.rdY() = _mC_M[0].dY()* _oTrajPoint.V;
        _vecV.rdZ() = _mC_M[0].dZ()* _oTrajPoint.V;


    }
}
//----------------------------------------------------------------------------------------------------
void UAV::vGuidanceMethod(double dX, double dY, double dZ, double dVx, double dVy, double dVz, D3 vecVTrag)
{
    if (_enGuidanceMethod == Chase){
        _dPsiTarg = atan2(-dZ, dX);
    }
    else if (_enGuidanceMethod == ProportionalApproach){

        // Вычисление текущего угла линии визирования (Phi)
        double dPhiCurrent = atan2(-dZ, dX);

        // Угловая скорость линии визирования
        double dOmega = 0.;
        if (_bIsStart){
            dOmega = (dPhiCurrent - _dPhiPrev)/_dDeltaT;
        }
        _dPhiPrev = dPhiCurrent;
        _dPsiTarg += Nprop*dOmega*_dDeltaT;
    }
    else if (_enGuidanceMethod == ParallelApproach){

        if (_bIsStart){
        // Определение скорости цели
        D3 vecVTarget;
        vecVTarget.rdX() = vecVTrag.dX();
        vecVTarget.rdY() = 0.;
        vecVTarget.rdZ() = vecVTrag.dZ();

        // Определение скорости БПЛА
        D3 vecVUAV;
        vecVUAV.rdX() = _vecV.dX();
        vecVUAV.rdY() = 0.;
        vecVUAV.rdZ() = _vecV.dZ();

        // Определение вектора линии визирования
        D3 vecRelR;
        vecRelR.rdX() = dX;
        vecRelR.rdY() = 0;
        vecRelR.rdZ() = dZ;

        // Определение вектора относительной скорости
        D3 vecRelV;
        vecRelV.rdX() = dVx;
        vecRelV.rdY() = 0.;
        vecRelV.rdZ() = dVz;

        // Определение единичного вектор ЛВ
        D3 vecOrtRelR;
        vecOrtRelR.rdX() = vecRelR.dX()/vecRelR.mod();
        vecOrtRelR.rdY() = vecRelR.dY()/vecRelR.mod();
        vecOrtRelR.rdZ() = vecRelR.dZ()/vecRelR.mod();

        // Определение угла между вектором скорости цели и вектором относительного положения
        double dCosAlfa = (vecVTrag.dX()*vecRelR.dX() + vecVTrag.dZ()*vecRelR.dZ())/(vecVTarget.mod()*vecRelR.mod());
        double dAlfa = M_PI - acos(dCosAlfa);

        // Определение необходимого вектора относительной скорости
        double dNewRelV = vecVTarget.mod()*cos(dAlfa) + sqrt(pow(vecVUAV.mod(), 2) - pow(vecVTarget.mod(), 2)*pow(sin(dAlfa), 2));
        D3 vecNewRelV;
        vecNewRelV.rdX() = dNewRelV*vecOrtRelR.dX();
        vecNewRelV.rdY() = 0.;
        vecNewRelV.rdZ() = dNewRelV*vecOrtRelR.dZ();

        // Определение необходимого вектора скорости БПЛА
        D3 vecNewV;
        vecNewV.rdX() = vecNewRelV.dX() + vecVTarget.dX();
        vecNewV.rdY() = 0.;
        vecNewV.rdZ() = vecNewRelV.dZ() + vecVTarget.dZ();

        // Определение необходимого Psi
        _dPsiTarg = atan2(-vecNewV.dZ(), vecNewV.dX());
        }
    }
}
//----------------------------------------------------------------------------------------------------
void UAV::vCalcMatrix()
{
    double dTheta = _oTrajPoint.theta;
    double dPsi = _oTrajPoint.psi;
    double dGamma = _oTrajPoint.gamma;

    // Матрица перехода из Местной СК в Скоростную СК
    _mM_C[0].rdX() = cos(dTheta)*cos(dPsi);
    _mM_C[0].rdY() = -cos(dGamma)*sin(dTheta)*cos(dPsi) + sin(dGamma)*sin(dPsi);
    _mM_C[0].rdZ() = sin(dGamma)*sin(dTheta)*cos(dPsi) + cos(dGamma)*sin(dPsi);
    _mM_C[1].rdX() = sin(dTheta);
    _mM_C[1].rdY() = cos(dGamma)*cos(dTheta);
    _mM_C[1].rdZ() = -sin(dGamma)*cos(dTheta);
    _mM_C[2].rdX() = -cos(dTheta)*sin(dPsi);
    _mM_C[2].rdY() = cos(dGamma)*sin(dTheta)*sin(dPsi) + sin(dGamma)*cos(dPsi);
    _mM_C[2].rdZ() = -sin(dPsi)*sin(dTheta)*sin(dGamma) + cos(dPsi)*cos(dGamma);

    // Матрица перехода из Скоростной СК в Местную СК (транспонируем) _mM_C
    _mC_M[0].rdX() = _mM_C[0].dX();
    _mC_M[0].rdY() = _mM_C[1].dX();
    _mC_M[0].rdZ() = _mM_C[2].dX();
    _mC_M[1].rdX() = _mM_C[0].dY();
    _mC_M[1].rdY() = _mM_C[1].dY();
    _mC_M[1].rdZ() = _mM_C[2].dY();
    _mC_M[2].rdX() = _mM_C[0].dZ();
    _mC_M[2].rdY() = _mM_C[1].dZ();
    _mC_M[2].rdZ() = _mM_C[2].dZ();
}
//----------------------------------------------------------------------------------------------------
void UAV::vSetStartState(TrajPointUAV oTrajPoint)
{
    _oTrajPoint._vecR.rdX() = oTrajPoint._vecR.dX();
    _oTrajPoint._vecR.rdY() = oTrajPoint._vecR.dY();
    _oTrajPoint._vecR.rdZ() = oTrajPoint._vecR.dZ();
    _oTrajPoint.V = oTrajPoint.V;
    _oTrajPoint.theta = oTrajPoint.theta;
    _oTrajPoint.psi = oTrajPoint.psi;
    _oTrajPoint.nxa = oTrajPoint.nxa;
    _oTrajPoint.nya = oTrajPoint.nya;
    _oTrajPoint.dnya = oTrajPoint.dnya;
    _oTrajPoint.nza = oTrajPoint.nza;
    _oTrajPoint.gamma = oTrajPoint.gamma;
}
//----------------------------------------------------------------------------------------------------
void UAV::vSetTargetCoordMFR(double dX, double dY, double dZ)
{
    _vecRTarg_MFR.rdX() = dX;
    _vecRTarg_MFR.rdY() = dY;
    _vecRTarg_MFR.rdZ() = dZ;
}
//----------------------------------------------------------------------------------------------------
void UAV::vSetTargetCoordOptic(double dX, double dY, double dZ)
{
    _vecRTarg_Optic.rdX() = dX;
    _vecRTarg_Optic.rdY() = dY;
    _vecRTarg_Optic.rdZ() = dZ;
}
//----------------------------------------------------------------------------------------------------
void UAV::vSetTargetV(double dVx, double dVy, double dVz)
{
    _vecVTarg.rdX() = dVx;
    _vecVTarg.rdY() = dVy;
    _vecVTarg.rdZ() = dVz;
}
//----------------------------------------------------------------------------------------------------
void UAV::vSetMFRCatchFlag(bool bIsMFRCatch)
{
    _bIsMFRCatch = bIsMFRCatch;
}
//----------------------------------------------------------------------------------------------------
void UAV::vSetOpticCatchFlag(bool bIsOpticCatch)
{
    _bIsOpticCatch = bIsOpticCatch;
}
//----------------------------------------------------------------------------------------------------
void UAV::vSetGuidanceMethod(GuidanceMethods enMethod)
{
    _enGuidanceMethod = enMethod;
}
//----------------------------------------------------------------------------------------------------
void UAV::vSetDeltaT(double dDeltaT)
{
    _dDeltaT = dDeltaT;
}
//----------------------------------------------------------------------------------------------------
void UAV::vOperate()
{

}
//----------------------------------------------------------------------------------------------------
