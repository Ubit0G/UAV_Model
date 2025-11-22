#ifndef D3_H
#define D3_H
//----------------------------------------------------------------------------------------------------
#include <QtMath>
//----------------------------------------------------------------------------------------------------
class D3
{
public:

    D3();

    double dX(){return _dX;}
    double dY(){return _dY;}
    double dZ(){return _dZ;}

    double& rdX(){return _dX;}
    double& rdY(){return _dY;}
    double& rdZ(){return _dZ;}

    void setVect();
    void setVect(double dX, double dY, double dZ);
    double mod();

private:

    double _dX;
    double _dY;
    double _dZ;
};
//----------------------------------------------------------------------------------------------------
#endif // D3_H
