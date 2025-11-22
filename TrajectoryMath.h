// #ifndef TRAJECTORYMATH_H
// #define TRAJECTORYMATH_H
// //----------------------------------------------------------------------------------------------------
// #include <QtCore>
// //----------------------------------------------------------------------------------------------------
// // struct TrajPoint {
// //     double xg, yg, zg;
// //     double V;
// //     double theta;
// //     double psi;
// //     double nxa, nya, dnya, nza;
// //     double gamma;
// // };
// //----------------------------------------------------------------------------------------------------
// // struct Point {
// //     double xg, yg, zg;
// // };
// //----------------------------------------------------------------------------------------------------
// class TrajectoryMath
// {
// public:

//     /** Конструктор */
//     TrajectoryMath();

//     /** Упрваление */
//     void control(double x_target, double y_target, double z_target, const TrajPoint& state, double& unxa, double& unya, double& unza, double& ugamma);

//     /** Уравнения движения */
//     void equations(const TrajPoint& state, const std::vector<double>& control_inputs, TrajPoint& dstate);

//     /** Метод Рунге-Кутта 4-го порядка */
//     void runge_kutta(TrajPoint& state, double dt, double x_target, double y_target, double z_target);

//     /** */
//     void vOperate();

//     QVector<Point> _vecPoints;
// };
// //----------------------------------------------------------------------------------------------------
// #endif // TRAJECTORYMATH_H
