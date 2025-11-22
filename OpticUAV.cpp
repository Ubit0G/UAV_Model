#include "OpticUAV.h"

#include <QRandomGenerator>
//----------------------------------------------------------------------------------------------------
OpticUAV::OpticUAV(UAV* pUAV, Target* pTarget):
    _pUAV(pUAV),
    _pTarget(pTarget)
{
    _vecRTarg_CCK.setVect();
    _vecRTarg_MCK.setVect();

    _bIsStart = false;
    _bIsCatch = false;
}
//----------------------------------------------------------------------------------------------------
void OpticUAV::vOperate()
{
    if (_bIsStart){
        _oTrajPointTarget = _pTarget->oGetTrajPoint();
        _vecRTarg_MCK = _oTrajPointTarget._vecR;
        _vecRUAV_MCK = _pUAV->vecGetR();
        _mM_C = _pUAV->oGetM_C();
        _mC_M = _pUAV->oGetC_M();

        vCalcTargInCCK();

        if (bCheckVisibility()){
            vAddErrors();
            _pUAV->vSetTargetCoordOptic(_oTrajPointTarget._vecR.dX(), _oTrajPointTarget._vecR.dY(), _oTrajPointTarget._vecR.dZ());
            _pUAV->vSetTargetV(_oTrajPointTarget._vecV.dX(), _oTrajPointTarget._vecV.dY(), _oTrajPointTarget._vecV.dZ());
            _pUAV->vSetOpticCatchFlag(true);
            _bIsCatch = true;
        }
        else{
            _pUAV->vSetOpticCatchFlag(false);
            _bIsCatch = false;
        }
    }
}
//----------------------------------------------------------------------------------------------------
void OpticUAV::vCalcTargInCCK()
{
    D3 vecRTarg;
    vecRTarg.rdX() = _vecRTarg_MCK.dX() - _vecRUAV_MCK.dX();
    vecRTarg.rdY() = _vecRTarg_MCK.dY() - _vecRUAV_MCK.dY();
    vecRTarg.rdZ() = _vecRTarg_MCK.dZ() - _vecRUAV_MCK.dZ();

    _vecRTarg_CCK.rdX() = _mM_C[0].dX()*vecRTarg.dX() + _mM_C[1].dX()*vecRTarg.dY() + _mM_C[2].dX()*vecRTarg.dZ();
    _vecRTarg_CCK.rdY() = _mM_C[0].dY()*vecRTarg.dX() + _mM_C[1].dY()*vecRTarg.dY() + _mM_C[2].dY()*vecRTarg.dZ();
    _vecRTarg_CCK.rdZ() = _mM_C[0].dZ()*vecRTarg.dX() + _mM_C[1].dZ()*vecRTarg.dY() + _mM_C[2].dZ()*vecRTarg.dZ();
}
//----------------------------------------------------------------------------------------------------
bool OpticUAV::bCheckVisibility()
{
    if (_vecRTarg_CCK.dX() > 0){

        double dVerticalAngle_rad = qDegreesToRadians(cdVerticalAngle);
        double dHorisontalAngle_rad = qDegreesToRadians(cdHorisontalAngle);

        double dTheta = atan2(_vecRTarg_CCK.dY(), _vecRTarg_CCK.dX());
        double dPsi = atan2(_vecRTarg_CCK.dZ(), _vecRTarg_CCK.dX());

        if (dVerticalAngle_rad >= abs(dTheta) && dHorisontalAngle_rad >= abs(dPsi)){

            // vCalcDistance();
            _dDistance = _vecRTarg_CCK.mod();

            if (dCalcTargInPixel() >= cdMinTargetSize){
                return true;
            }
        }
    }
    return false;
}
//----------------------------------------------------------------------------------------------------
double OpticUAV::dCalcTargInPixel()
{
    // Размеры в пикселях
    double dTargetWidth = (cdTargetWidthSize*cdFocusWidth)/(_dDistance*cdPixelWidthSize);
    double dTargetHight = (cdTargetHightSize*cdFocusWidth)/(_dDistance*cdPixelHightSize);

    _iTargetWidth = static_cast<int>(dTargetWidth);
    _iTargetHight = static_cast<int>(dTargetHight);

    // Общее число пикселей
    double dTargetSize = _iTargetWidth*_iTargetHight;

    return dTargetSize;
}
//----------------------------------------------------------------------------------------------------
void OpticUAV::vAddErrors()
{
    double dPixelWidthInMetrs = cdTargetWidthSize/static_cast<double>(_iTargetWidth);
    double dPixeHightInMetrs = cdTargetHightSize/static_cast<double>(_iTargetHight);

    const double dValues[] = {-2., -1., 1., 2.};
    int iWidthIndex = QRandomGenerator::global()->bounded(4); // Генерация числа от 0 до 3
    int iHightIndex = QRandomGenerator::global()->bounded(4);
    double dWidthError = dValues[iWidthIndex];
    double dHightError = dValues[iHightIndex];

    // Изменение координат цели
    _oTrajPointTarget._vecR.rdZ() += dWidthError*dPixelWidthInMetrs;
    _oTrajPointTarget._vecR.rdY() += dHightError*dPixeHightInMetrs;
}
//----------------------------------------------------------------------------------------------------
void OpticUAV::vCalcDistance()
{
    _dDistance = sqrt(pow(_vecRTarg_CCK.dX(), 2) + pow(_vecRTarg_CCK.dY(), 2) + pow(_vecRTarg_CCK.dZ(), 2));
}
//----------------------------------------------------------------------------------------------------
void OpticUAV::vSetStartFlag(bool bStartFlag)
{
    _bIsStart = bStartFlag;
}
//----------------------------------------------------------------------------------------------------
