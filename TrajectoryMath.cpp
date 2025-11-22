// #include "TrajectoryMath.h"
// //----------------------------------------------------------------------------------------------------
// const double Kv = 0.6;
// const double Ktheta = 0.3;
// const double Kpsi = 0.99;
// const double KH = 0.1;
// const double Kgamma = 0.99;
// const double Kvy = 0.1;

// const double g = 9.81;

// const double Tnxa = 1.0;
// const double Tnya = 1.0;
// const double Tnza = 1.0;
// const double Tgamma = 1.0;
// const double E = 1.0;
// //----------------------------------------------------------------------------------------------------
// TrajectoryMath::TrajectoryMath()
// {

// }
// //----------------------------------------------------------------------------------------------------
// void TrajectoryMath::control(double x_target, double y_target, double z_target, const TrajPoint& state, double& unxa, double& unya, double& unza, double& ugamma) {

//     double dx = x_target - state.xg;
//     double dy = y_target - state.yg;
//     double dz = z_target - state.zg;
//     double distance = sqrt(dx * dx + dy * dy + dz * dz);

//     double V_target = 150 ;
//     double psi_target = atan2(-dz, dx);
//     double H_target = y_target;

//     unxa = Kv * (V_target - state.V);
//     unya = Ktheta * (Kvy*(KH * (H_target - state.yg) - state.V * sin(state.theta)) - state.theta) + cos(state.theta);
//     unza = 0;
//     ugamma = Kgamma* (Kpsi * (state.psi- psi_target )- state.gamma);
// }
// //----------------------------------------------------------------------------------------------------
// void TrajectoryMath::equations(const TrajPoint& state, const std::vector<double>& control_inputs, TrajPoint& dstate) {
//     double unxa = control_inputs[0], unya = control_inputs[1], unza = control_inputs[2], ugamma = control_inputs[3];

//     dstate.xg = state.V * cos(state.psi) * cos(state.theta);
//     dstate.yg = state.V * sin(state.theta);
//     dstate.zg = -state.V * sin(state.psi) * cos(state.theta);
//     dstate.V = g * (state.nxa - sin(state.theta));
//     dstate.theta = g / state.V * (state.nya * cos(state.gamma) - state.nza * sin(state.gamma) - cos(state.theta));
//     dstate.psi = -g / (state.V * cos(state.theta)) * (state.nya * sin(state.gamma) + state.nza * cos(state.gamma));
//     dstate.nxa = (unxa - state.nxa) / Tnxa;
//     dstate.nya = state.dnya;
//     dstate.nza = (unza - state.nza) / Tnza;
//     dstate.gamma = (ugamma - state.gamma) / Tgamma;
//     dstate.dnya = (unya - state.nya - 2 * E*Tnya * state.dnya) / (Tnya * Tnya);
// }
// //----------------------------------------------------------------------------------------------------
// void TrajectoryMath::runge_kutta(TrajPoint& state, double dt, double x_target, double y_target, double z_target) {
//     std::vector<double> control_inputs(4);
//     control(x_target, y_target, z_target, state, control_inputs[0], control_inputs[1], control_inputs[2], control_inputs[3]);

//     TrajPoint k1, k2, k3, k4, temp;
//     equations(state, control_inputs, k1);
//     temp = state;
//     temp.xg += dt * k1.xg / 2; temp.yg += dt * k1.yg / 2; temp.zg += dt * k1.zg / 2;
//     temp.V += dt * k1.V / 2; temp.theta += dt * k1.theta / 2; temp.psi += dt * k1.psi / 2;
//     temp.nxa += dt * k1.nxa / 2; temp.nya += dt * k1.nya / 2; temp.nza += dt * k1.nza / 2; temp.gamma += dt * k1.gamma / 2;
//     temp.dnya += dt * k1.dnya / 2;

//     equations(temp, control_inputs, k2);
//     temp = state;
//     temp.xg += dt * k2.xg / 2; temp.yg += dt * k2.yg / 2; temp.zg += dt * k2.zg / 2;
//     temp.V += dt * k2.V / 2; temp.theta += dt * k2.theta / 2; temp.psi += dt * k2.psi / 2;
//     temp.nxa += dt * k2.nxa / 2; temp.nya += dt * k2.nya / 2; temp.nza += dt * k2.nza / 2; temp.gamma += dt * k2.gamma / 2;
//     temp.dnya += dt * k2.dnya / 2;

//     equations(temp, control_inputs, k3);
//     temp = state;
//     temp.xg += dt * k3.xg;temp.yg += dt * k3.yg; temp.zg += dt * k3.zg;
//     temp.V += dt * k3.V; temp.theta += dt * k3.theta; temp.psi += dt * k3.psi;
//     temp.nxa += dt * k3.nxa; temp.nya += dt * k3.nya; temp.nza += dt * k3.nza; temp.gamma += dt * k3.gamma;
//     temp.dnya += dt * k3.dnya;

//     equations(temp, control_inputs, k4);

//     state.xg += dt / 6 * (k1.xg + 2 * k2.xg + 2 * k3.xg + k4.xg);
//     state.yg += dt / 6 * (k1.yg + 2 * k2.yg + 2 * k3.yg + k4.yg);
//     state.zg += dt / 6 * (k1.zg + 2 * k2.zg + 2 * k3.zg + k4.zg);
//     state.V += dt / 6 * (k1.V + 2 * k2.V + 2 * k3.V + k4.V);
//     state.theta += dt / 6 * (k1.theta + 2 * k2.theta + 2 * k3.theta + k4.theta);
//     state.psi += dt / 6 * (k1.psi + 2 * k2.psi + 2 * k3.psi + k4.psi);
//     state.nxa += dt / 6 * (k1.nxa + 2 * k2.nxa + 2 * k3.nxa + k4.nxa);
//     state.nya += dt / 6 * (k1.nya + 2 * k2.nya + 2 * k3.nya + k4.nya);
//     state.nza += dt / 6 * (k1.nza + 2 * k2.nza + 2 * k3.nza + k4.nza);
//     state.gamma += dt / 6 * (k1.gamma + 2 * k2.gamma + 2 * k3.gamma + k4.gamma);
//     state.dnya += dt / 6 * (k1.dnya + 2 * k2.dnya + 2 * k3.dnya + k4.dnya);
// }
// //----------------------------------------------------------------------------------------------------
// void TrajectoryMath::vOperate()
// {
//     double x_target, y_target, z_target;
//     Point oPoint;

//     x_target = 5000.;
//     y_target = 100.;
//     z_target = 0.;

//     // Начальное состояние
//     TrajPoint state = {0, 10, 0, 150, 0.1, 0, 0, 0, 0, 0, 0};

//     double dt = 0.01; // Шаг интегрирования
//     double t_max = 100; // Максимальное время моделирования

//     for (double t = 0.; t <= t_max; t += dt) {

//         oPoint.xg = state.xg;
//         oPoint.yg = state.yg;
//         oPoint.zg = state.zg;

//         _vecPoints.push_back(oPoint);

//         runge_kutta(state, dt, x_target, y_target, z_target);

//         // Проверяем, достигнута ли цель
//         double dx = x_target - state.xg;
//         double dy = y_target - state.yg;
//         double dz = z_target - state.zg;
//         if (sqrt(dx * dx + dy * dy + dz * dz) < 3) {
//             break;
//         }
//         if (state.yg<0){
//             break;
//         }
//         if (state.xg-x_target>5){
//             break;
//         }
//     }
// }
// //----------------------------------------------------------------------------------------------------
