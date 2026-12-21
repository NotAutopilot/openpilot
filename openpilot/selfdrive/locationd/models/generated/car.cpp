#include "car.h"

namespace {
#define DIM 9
#define EDIM 9
#define MEDIM 9
typedef void (*Hfun)(double *, double *, double *);

double rotational_inertia;

void set_rotational_inertia(double x){ rotational_inertia = x;}

double center_to_front;

void set_center_to_front(double x){ center_to_front = x;}

double center_to_rear;

void set_center_to_rear(double x){ center_to_rear = x;}

double stiffness_front;

void set_stiffness_front(double x){ stiffness_front = x;}

double stiffness_rear;

void set_stiffness_rear(double x){ stiffness_rear = x;}
const static double MAHA_THRESH_25 = 3.8414588206941227;
const static double MAHA_THRESH_24 = 5.991464547107981;
const static double MAHA_THRESH_30 = 3.8414588206941227;
const static double MAHA_THRESH_26 = 3.8414588206941227;
const static double MAHA_THRESH_27 = 3.8414588206941227;
const static double MAHA_THRESH_29 = 3.8414588206941227;
const static double MAHA_THRESH_28 = 3.8414588206941227;
const static double MAHA_THRESH_31 = 3.8414588206941227;

/******************************************************************************
 *                      Code generated with SymPy 1.14.0                      *
 *                                                                            *
 *              See http://www.sympy.org/ for more information.               *
 *                                                                            *
 *                         This file is part of 'ekf'                         *
 ******************************************************************************/
void err_fun(double *nom_x, double *delta_x, double *out_2273751079572030785) {
   out_2273751079572030785[0] = delta_x[0] + nom_x[0];
   out_2273751079572030785[1] = delta_x[1] + nom_x[1];
   out_2273751079572030785[2] = delta_x[2] + nom_x[2];
   out_2273751079572030785[3] = delta_x[3] + nom_x[3];
   out_2273751079572030785[4] = delta_x[4] + nom_x[4];
   out_2273751079572030785[5] = delta_x[5] + nom_x[5];
   out_2273751079572030785[6] = delta_x[6] + nom_x[6];
   out_2273751079572030785[7] = delta_x[7] + nom_x[7];
   out_2273751079572030785[8] = delta_x[8] + nom_x[8];
}
void inv_err_fun(double *nom_x, double *true_x, double *out_8056071612157400475) {
   out_8056071612157400475[0] = -nom_x[0] + true_x[0];
   out_8056071612157400475[1] = -nom_x[1] + true_x[1];
   out_8056071612157400475[2] = -nom_x[2] + true_x[2];
   out_8056071612157400475[3] = -nom_x[3] + true_x[3];
   out_8056071612157400475[4] = -nom_x[4] + true_x[4];
   out_8056071612157400475[5] = -nom_x[5] + true_x[5];
   out_8056071612157400475[6] = -nom_x[6] + true_x[6];
   out_8056071612157400475[7] = -nom_x[7] + true_x[7];
   out_8056071612157400475[8] = -nom_x[8] + true_x[8];
}
void H_mod_fun(double *state, double *out_5814370353759350744) {
   out_5814370353759350744[0] = 1.0;
   out_5814370353759350744[1] = 0.0;
   out_5814370353759350744[2] = 0.0;
   out_5814370353759350744[3] = 0.0;
   out_5814370353759350744[4] = 0.0;
   out_5814370353759350744[5] = 0.0;
   out_5814370353759350744[6] = 0.0;
   out_5814370353759350744[7] = 0.0;
   out_5814370353759350744[8] = 0.0;
   out_5814370353759350744[9] = 0.0;
   out_5814370353759350744[10] = 1.0;
   out_5814370353759350744[11] = 0.0;
   out_5814370353759350744[12] = 0.0;
   out_5814370353759350744[13] = 0.0;
   out_5814370353759350744[14] = 0.0;
   out_5814370353759350744[15] = 0.0;
   out_5814370353759350744[16] = 0.0;
   out_5814370353759350744[17] = 0.0;
   out_5814370353759350744[18] = 0.0;
   out_5814370353759350744[19] = 0.0;
   out_5814370353759350744[20] = 1.0;
   out_5814370353759350744[21] = 0.0;
   out_5814370353759350744[22] = 0.0;
   out_5814370353759350744[23] = 0.0;
   out_5814370353759350744[24] = 0.0;
   out_5814370353759350744[25] = 0.0;
   out_5814370353759350744[26] = 0.0;
   out_5814370353759350744[27] = 0.0;
   out_5814370353759350744[28] = 0.0;
   out_5814370353759350744[29] = 0.0;
   out_5814370353759350744[30] = 1.0;
   out_5814370353759350744[31] = 0.0;
   out_5814370353759350744[32] = 0.0;
   out_5814370353759350744[33] = 0.0;
   out_5814370353759350744[34] = 0.0;
   out_5814370353759350744[35] = 0.0;
   out_5814370353759350744[36] = 0.0;
   out_5814370353759350744[37] = 0.0;
   out_5814370353759350744[38] = 0.0;
   out_5814370353759350744[39] = 0.0;
   out_5814370353759350744[40] = 1.0;
   out_5814370353759350744[41] = 0.0;
   out_5814370353759350744[42] = 0.0;
   out_5814370353759350744[43] = 0.0;
   out_5814370353759350744[44] = 0.0;
   out_5814370353759350744[45] = 0.0;
   out_5814370353759350744[46] = 0.0;
   out_5814370353759350744[47] = 0.0;
   out_5814370353759350744[48] = 0.0;
   out_5814370353759350744[49] = 0.0;
   out_5814370353759350744[50] = 1.0;
   out_5814370353759350744[51] = 0.0;
   out_5814370353759350744[52] = 0.0;
   out_5814370353759350744[53] = 0.0;
   out_5814370353759350744[54] = 0.0;
   out_5814370353759350744[55] = 0.0;
   out_5814370353759350744[56] = 0.0;
   out_5814370353759350744[57] = 0.0;
   out_5814370353759350744[58] = 0.0;
   out_5814370353759350744[59] = 0.0;
   out_5814370353759350744[60] = 1.0;
   out_5814370353759350744[61] = 0.0;
   out_5814370353759350744[62] = 0.0;
   out_5814370353759350744[63] = 0.0;
   out_5814370353759350744[64] = 0.0;
   out_5814370353759350744[65] = 0.0;
   out_5814370353759350744[66] = 0.0;
   out_5814370353759350744[67] = 0.0;
   out_5814370353759350744[68] = 0.0;
   out_5814370353759350744[69] = 0.0;
   out_5814370353759350744[70] = 1.0;
   out_5814370353759350744[71] = 0.0;
   out_5814370353759350744[72] = 0.0;
   out_5814370353759350744[73] = 0.0;
   out_5814370353759350744[74] = 0.0;
   out_5814370353759350744[75] = 0.0;
   out_5814370353759350744[76] = 0.0;
   out_5814370353759350744[77] = 0.0;
   out_5814370353759350744[78] = 0.0;
   out_5814370353759350744[79] = 0.0;
   out_5814370353759350744[80] = 1.0;
}
void f_fun(double *state, double dt, double *out_2421809056173262006) {
   out_2421809056173262006[0] = state[0];
   out_2421809056173262006[1] = state[1];
   out_2421809056173262006[2] = state[2];
   out_2421809056173262006[3] = state[3];
   out_2421809056173262006[4] = state[4];
   out_2421809056173262006[5] = dt*(stiffness_front*(-state[2] - state[3] + state[7])*state[0]/state[1] + (-stiffness_front*state[0] - stiffness_rear*state[0])*state[5]/state[4] + ((-center_to_front*stiffness_front*state[0] + center_to_rear*stiffness_rear*state[0])/state[4] - state[4])*state[6] - 9.8100000000000005*state[8]) + state[5];
   out_2421809056173262006[6] = dt*(center_to_front*stiffness_front*(-state[2] - state[3] + state[7])*state[0]/(rotational_inertia*state[1]) + (-center_to_front*stiffness_front*state[0] + center_to_rear*stiffness_rear*state[0])*state[5]/(rotational_inertia*state[4]) + (-pow(center_to_front, 2)*stiffness_front*state[0] - pow(center_to_rear, 2)*stiffness_rear*state[0])*state[6]/(rotational_inertia*state[4])) + state[6];
   out_2421809056173262006[7] = state[7];
   out_2421809056173262006[8] = state[8];
}
void F_fun(double *state, double dt, double *out_2626441889491442036) {
   out_2626441889491442036[0] = 1;
   out_2626441889491442036[1] = 0;
   out_2626441889491442036[2] = 0;
   out_2626441889491442036[3] = 0;
   out_2626441889491442036[4] = 0;
   out_2626441889491442036[5] = 0;
   out_2626441889491442036[6] = 0;
   out_2626441889491442036[7] = 0;
   out_2626441889491442036[8] = 0;
   out_2626441889491442036[9] = 0;
   out_2626441889491442036[10] = 1;
   out_2626441889491442036[11] = 0;
   out_2626441889491442036[12] = 0;
   out_2626441889491442036[13] = 0;
   out_2626441889491442036[14] = 0;
   out_2626441889491442036[15] = 0;
   out_2626441889491442036[16] = 0;
   out_2626441889491442036[17] = 0;
   out_2626441889491442036[18] = 0;
   out_2626441889491442036[19] = 0;
   out_2626441889491442036[20] = 1;
   out_2626441889491442036[21] = 0;
   out_2626441889491442036[22] = 0;
   out_2626441889491442036[23] = 0;
   out_2626441889491442036[24] = 0;
   out_2626441889491442036[25] = 0;
   out_2626441889491442036[26] = 0;
   out_2626441889491442036[27] = 0;
   out_2626441889491442036[28] = 0;
   out_2626441889491442036[29] = 0;
   out_2626441889491442036[30] = 1;
   out_2626441889491442036[31] = 0;
   out_2626441889491442036[32] = 0;
   out_2626441889491442036[33] = 0;
   out_2626441889491442036[34] = 0;
   out_2626441889491442036[35] = 0;
   out_2626441889491442036[36] = 0;
   out_2626441889491442036[37] = 0;
   out_2626441889491442036[38] = 0;
   out_2626441889491442036[39] = 0;
   out_2626441889491442036[40] = 1;
   out_2626441889491442036[41] = 0;
   out_2626441889491442036[42] = 0;
   out_2626441889491442036[43] = 0;
   out_2626441889491442036[44] = 0;
   out_2626441889491442036[45] = dt*(stiffness_front*(-state[2] - state[3] + state[7])/state[1] + (-stiffness_front - stiffness_rear)*state[5]/state[4] + (-center_to_front*stiffness_front + center_to_rear*stiffness_rear)*state[6]/state[4]);
   out_2626441889491442036[46] = -dt*stiffness_front*(-state[2] - state[3] + state[7])*state[0]/pow(state[1], 2);
   out_2626441889491442036[47] = -dt*stiffness_front*state[0]/state[1];
   out_2626441889491442036[48] = -dt*stiffness_front*state[0]/state[1];
   out_2626441889491442036[49] = dt*(-(-stiffness_front*state[0] - stiffness_rear*state[0])*state[5]/pow(state[4], 2) + (-(-center_to_front*stiffness_front*state[0] + center_to_rear*stiffness_rear*state[0])/pow(state[4], 2) - 1)*state[6]);
   out_2626441889491442036[50] = dt*(-stiffness_front*state[0] - stiffness_rear*state[0])/state[4] + 1;
   out_2626441889491442036[51] = dt*((-center_to_front*stiffness_front*state[0] + center_to_rear*stiffness_rear*state[0])/state[4] - state[4]);
   out_2626441889491442036[52] = dt*stiffness_front*state[0]/state[1];
   out_2626441889491442036[53] = -9.8100000000000005*dt;
   out_2626441889491442036[54] = dt*(center_to_front*stiffness_front*(-state[2] - state[3] + state[7])/(rotational_inertia*state[1]) + (-center_to_front*stiffness_front + center_to_rear*stiffness_rear)*state[5]/(rotational_inertia*state[4]) + (-pow(center_to_front, 2)*stiffness_front - pow(center_to_rear, 2)*stiffness_rear)*state[6]/(rotational_inertia*state[4]));
   out_2626441889491442036[55] = -center_to_front*dt*stiffness_front*(-state[2] - state[3] + state[7])*state[0]/(rotational_inertia*pow(state[1], 2));
   out_2626441889491442036[56] = -center_to_front*dt*stiffness_front*state[0]/(rotational_inertia*state[1]);
   out_2626441889491442036[57] = -center_to_front*dt*stiffness_front*state[0]/(rotational_inertia*state[1]);
   out_2626441889491442036[58] = dt*(-(-center_to_front*stiffness_front*state[0] + center_to_rear*stiffness_rear*state[0])*state[5]/(rotational_inertia*pow(state[4], 2)) - (-pow(center_to_front, 2)*stiffness_front*state[0] - pow(center_to_rear, 2)*stiffness_rear*state[0])*state[6]/(rotational_inertia*pow(state[4], 2)));
   out_2626441889491442036[59] = dt*(-center_to_front*stiffness_front*state[0] + center_to_rear*stiffness_rear*state[0])/(rotational_inertia*state[4]);
   out_2626441889491442036[60] = dt*(-pow(center_to_front, 2)*stiffness_front*state[0] - pow(center_to_rear, 2)*stiffness_rear*state[0])/(rotational_inertia*state[4]) + 1;
   out_2626441889491442036[61] = center_to_front*dt*stiffness_front*state[0]/(rotational_inertia*state[1]);
   out_2626441889491442036[62] = 0;
   out_2626441889491442036[63] = 0;
   out_2626441889491442036[64] = 0;
   out_2626441889491442036[65] = 0;
   out_2626441889491442036[66] = 0;
   out_2626441889491442036[67] = 0;
   out_2626441889491442036[68] = 0;
   out_2626441889491442036[69] = 0;
   out_2626441889491442036[70] = 1;
   out_2626441889491442036[71] = 0;
   out_2626441889491442036[72] = 0;
   out_2626441889491442036[73] = 0;
   out_2626441889491442036[74] = 0;
   out_2626441889491442036[75] = 0;
   out_2626441889491442036[76] = 0;
   out_2626441889491442036[77] = 0;
   out_2626441889491442036[78] = 0;
   out_2626441889491442036[79] = 0;
   out_2626441889491442036[80] = 1;
}
void h_25(double *state, double *unused, double *out_2029959036412177168) {
   out_2029959036412177168[0] = state[6];
}
void H_25(double *state, double *unused, double *out_6319704795959647456) {
   out_6319704795959647456[0] = 0;
   out_6319704795959647456[1] = 0;
   out_6319704795959647456[2] = 0;
   out_6319704795959647456[3] = 0;
   out_6319704795959647456[4] = 0;
   out_6319704795959647456[5] = 0;
   out_6319704795959647456[6] = 1;
   out_6319704795959647456[7] = 0;
   out_6319704795959647456[8] = 0;
}
void h_24(double *state, double *unused, double *out_7512257906548473475) {
   out_7512257906548473475[0] = state[4];
   out_7512257906548473475[1] = state[5];
}
void H_24(double *state, double *unused, double *out_8125327199119395527) {
   out_8125327199119395527[0] = 0;
   out_8125327199119395527[1] = 0;
   out_8125327199119395527[2] = 0;
   out_8125327199119395527[3] = 0;
   out_8125327199119395527[4] = 1;
   out_8125327199119395527[5] = 0;
   out_8125327199119395527[6] = 0;
   out_8125327199119395527[7] = 0;
   out_8125327199119395527[8] = 0;
   out_8125327199119395527[9] = 0;
   out_8125327199119395527[10] = 0;
   out_8125327199119395527[11] = 0;
   out_8125327199119395527[12] = 0;
   out_8125327199119395527[13] = 0;
   out_8125327199119395527[14] = 1;
   out_8125327199119395527[15] = 0;
   out_8125327199119395527[16] = 0;
   out_8125327199119395527[17] = 0;
}
void h_30(double *state, double *unused, double *out_8800794262762528104) {
   out_8800794262762528104[0] = state[4];
}
void H_30(double *state, double *unused, double *out_5210348936258287405) {
   out_5210348936258287405[0] = 0;
   out_5210348936258287405[1] = 0;
   out_5210348936258287405[2] = 0;
   out_5210348936258287405[3] = 0;
   out_5210348936258287405[4] = 1;
   out_5210348936258287405[5] = 0;
   out_5210348936258287405[6] = 0;
   out_5210348936258287405[7] = 0;
   out_5210348936258287405[8] = 0;
}
void h_26(double *state, double *unused, double *out_5247997729665394500) {
   out_5247997729665394500[0] = state[7];
}
void H_26(double *state, double *unused, double *out_6976558860069959360) {
   out_6976558860069959360[0] = 0;
   out_6976558860069959360[1] = 0;
   out_6976558860069959360[2] = 0;
   out_6976558860069959360[3] = 0;
   out_6976558860069959360[4] = 0;
   out_6976558860069959360[5] = 0;
   out_6976558860069959360[6] = 0;
   out_6976558860069959360[7] = 1;
   out_6976558860069959360[8] = 0;
}
void h_27(double *state, double *unused, double *out_2971714231248668477) {
   out_2971714231248668477[0] = state[3];
}
void H_27(double *state, double *unused, double *out_7385112248058712316) {
   out_7385112248058712316[0] = 0;
   out_7385112248058712316[1] = 0;
   out_7385112248058712316[2] = 0;
   out_7385112248058712316[3] = 1;
   out_7385112248058712316[4] = 0;
   out_7385112248058712316[5] = 0;
   out_7385112248058712316[6] = 0;
   out_7385112248058712316[7] = 0;
   out_7385112248058712316[8] = 0;
}
void h_29(double *state, double *unused, double *out_2554343205302354636) {
   out_2554343205302354636[0] = state[1];
}
void H_29(double *state, double *unused, double *out_4700117591943895221) {
   out_4700117591943895221[0] = 0;
   out_4700117591943895221[1] = 1;
   out_4700117591943895221[2] = 0;
   out_4700117591943895221[3] = 0;
   out_4700117591943895221[4] = 0;
   out_4700117591943895221[5] = 0;
   out_4700117591943895221[6] = 0;
   out_4700117591943895221[7] = 0;
   out_4700117591943895221[8] = 0;
}
void h_28(double *state, double *unused, double *out_2028204378347006042) {
   out_2028204378347006042[0] = state[0];
}
void H_28(double *state, double *unused, double *out_8664227464696125821) {
   out_8664227464696125821[0] = 1;
   out_8664227464696125821[1] = 0;
   out_8664227464696125821[2] = 0;
   out_8664227464696125821[3] = 0;
   out_8664227464696125821[4] = 0;
   out_8664227464696125821[5] = 0;
   out_8664227464696125821[6] = 0;
   out_8664227464696125821[7] = 0;
   out_8664227464696125821[8] = 0;
}
void h_31(double *state, double *unused, double *out_5733306220408495273) {
   out_5733306220408495273[0] = state[8];
}
void H_31(double *state, double *unused, double *out_6350350757836607884) {
   out_6350350757836607884[0] = 0;
   out_6350350757836607884[1] = 0;
   out_6350350757836607884[2] = 0;
   out_6350350757836607884[3] = 0;
   out_6350350757836607884[4] = 0;
   out_6350350757836607884[5] = 0;
   out_6350350757836607884[6] = 0;
   out_6350350757836607884[7] = 0;
   out_6350350757836607884[8] = 1;
}
#include <eigen3/Eigen/Dense>
#include <iostream>

typedef Eigen::Matrix<double, DIM, DIM, Eigen::RowMajor> DDM;
typedef Eigen::Matrix<double, EDIM, EDIM, Eigen::RowMajor> EEM;
typedef Eigen::Matrix<double, DIM, EDIM, Eigen::RowMajor> DEM;

void predict(double *in_x, double *in_P, double *in_Q, double dt) {
  typedef Eigen::Matrix<double, MEDIM, MEDIM, Eigen::RowMajor> RRM;

  double nx[DIM] = {0};
  double in_F[EDIM*EDIM] = {0};

  // functions from sympy
  f_fun(in_x, dt, nx);
  F_fun(in_x, dt, in_F);


  EEM F(in_F);
  EEM P(in_P);
  EEM Q(in_Q);

  RRM F_main = F.topLeftCorner(MEDIM, MEDIM);
  P.topLeftCorner(MEDIM, MEDIM) = (F_main * P.topLeftCorner(MEDIM, MEDIM)) * F_main.transpose();
  P.topRightCorner(MEDIM, EDIM - MEDIM) = F_main * P.topRightCorner(MEDIM, EDIM - MEDIM);
  P.bottomLeftCorner(EDIM - MEDIM, MEDIM) = P.bottomLeftCorner(EDIM - MEDIM, MEDIM) * F_main.transpose();

  P = P + dt*Q;

  // copy out state
  memcpy(in_x, nx, DIM * sizeof(double));
  memcpy(in_P, P.data(), EDIM * EDIM * sizeof(double));
}

// note: extra_args dim only correct when null space projecting
// otherwise 1
template <int ZDIM, int EADIM, bool MAHA_TEST>
void update(double *in_x, double *in_P, Hfun h_fun, Hfun H_fun, Hfun Hea_fun, double *in_z, double *in_R, double *in_ea, double MAHA_THRESHOLD) {
  typedef Eigen::Matrix<double, ZDIM, ZDIM, Eigen::RowMajor> ZZM;
  typedef Eigen::Matrix<double, ZDIM, DIM, Eigen::RowMajor> ZDM;
  typedef Eigen::Matrix<double, Eigen::Dynamic, EDIM, Eigen::RowMajor> XEM;
  //typedef Eigen::Matrix<double, EDIM, ZDIM, Eigen::RowMajor> EZM;
  typedef Eigen::Matrix<double, Eigen::Dynamic, 1> X1M;
  typedef Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor> XXM;

  double in_hx[ZDIM] = {0};
  double in_H[ZDIM * DIM] = {0};
  double in_H_mod[EDIM * DIM] = {0};
  double delta_x[EDIM] = {0};
  double x_new[DIM] = {0};


  // state x, P
  Eigen::Matrix<double, ZDIM, 1> z(in_z);
  EEM P(in_P);
  ZZM pre_R(in_R);

  // functions from sympy
  h_fun(in_x, in_ea, in_hx);
  H_fun(in_x, in_ea, in_H);
  ZDM pre_H(in_H);

  // get y (y = z - hx)
  Eigen::Matrix<double, ZDIM, 1> pre_y(in_hx); pre_y = z - pre_y;
  X1M y; XXM H; XXM R;
  if (Hea_fun){
    typedef Eigen::Matrix<double, ZDIM, EADIM, Eigen::RowMajor> ZAM;
    double in_Hea[ZDIM * EADIM] = {0};
    Hea_fun(in_x, in_ea, in_Hea);
    ZAM Hea(in_Hea);
    XXM A = Hea.transpose().fullPivLu().kernel();


    y = A.transpose() * pre_y;
    H = A.transpose() * pre_H;
    R = A.transpose() * pre_R * A;
  } else {
    y = pre_y;
    H = pre_H;
    R = pre_R;
  }
  // get modified H
  H_mod_fun(in_x, in_H_mod);
  DEM H_mod(in_H_mod);
  XEM H_err = H * H_mod;

  // Do mahalobis distance test
  if (MAHA_TEST){
    XXM a = (H_err * P * H_err.transpose() + R).inverse();
    double maha_dist = y.transpose() * a * y;
    if (maha_dist > MAHA_THRESHOLD){
      R = 1.0e16 * R;
    }
  }

  // Outlier resilient weighting
  double weight = 1;//(1.5)/(1 + y.squaredNorm()/R.sum());

  // kalman gains and I_KH
  XXM S = ((H_err * P) * H_err.transpose()) + R/weight;
  XEM KT = S.fullPivLu().solve(H_err * P.transpose());
  //EZM K = KT.transpose(); TODO: WHY DOES THIS NOT COMPILE?
  //EZM K = S.fullPivLu().solve(H_err * P.transpose()).transpose();
  //std::cout << "Here is the matrix rot:\n" << K << std::endl;
  EEM I_KH = Eigen::Matrix<double, EDIM, EDIM>::Identity() - (KT.transpose() * H_err);

  // update state by injecting dx
  Eigen::Matrix<double, EDIM, 1> dx(delta_x);
  dx  = (KT.transpose() * y);
  memcpy(delta_x, dx.data(), EDIM * sizeof(double));
  err_fun(in_x, delta_x, x_new);
  Eigen::Matrix<double, DIM, 1> x(x_new);

  // update cov
  P = ((I_KH * P) * I_KH.transpose()) + ((KT.transpose() * R) * KT);

  // copy out state
  memcpy(in_x, x.data(), DIM * sizeof(double));
  memcpy(in_P, P.data(), EDIM * EDIM * sizeof(double));
  memcpy(in_z, y.data(), y.rows() * sizeof(double));
}




}
extern "C" {

void car_update_25(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea) {
  update<1, 3, 0>(in_x, in_P, h_25, H_25, NULL, in_z, in_R, in_ea, MAHA_THRESH_25);
}
void car_update_24(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea) {
  update<2, 3, 0>(in_x, in_P, h_24, H_24, NULL, in_z, in_R, in_ea, MAHA_THRESH_24);
}
void car_update_30(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea) {
  update<1, 3, 0>(in_x, in_P, h_30, H_30, NULL, in_z, in_R, in_ea, MAHA_THRESH_30);
}
void car_update_26(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea) {
  update<1, 3, 0>(in_x, in_P, h_26, H_26, NULL, in_z, in_R, in_ea, MAHA_THRESH_26);
}
void car_update_27(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea) {
  update<1, 3, 0>(in_x, in_P, h_27, H_27, NULL, in_z, in_R, in_ea, MAHA_THRESH_27);
}
void car_update_29(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea) {
  update<1, 3, 0>(in_x, in_P, h_29, H_29, NULL, in_z, in_R, in_ea, MAHA_THRESH_29);
}
void car_update_28(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea) {
  update<1, 3, 0>(in_x, in_P, h_28, H_28, NULL, in_z, in_R, in_ea, MAHA_THRESH_28);
}
void car_update_31(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea) {
  update<1, 3, 0>(in_x, in_P, h_31, H_31, NULL, in_z, in_R, in_ea, MAHA_THRESH_31);
}
void car_err_fun(double *nom_x, double *delta_x, double *out_2273751079572030785) {
  err_fun(nom_x, delta_x, out_2273751079572030785);
}
void car_inv_err_fun(double *nom_x, double *true_x, double *out_8056071612157400475) {
  inv_err_fun(nom_x, true_x, out_8056071612157400475);
}
void car_H_mod_fun(double *state, double *out_5814370353759350744) {
  H_mod_fun(state, out_5814370353759350744);
}
void car_f_fun(double *state, double dt, double *out_2421809056173262006) {
  f_fun(state,  dt, out_2421809056173262006);
}
void car_F_fun(double *state, double dt, double *out_2626441889491442036) {
  F_fun(state,  dt, out_2626441889491442036);
}
void car_h_25(double *state, double *unused, double *out_2029959036412177168) {
  h_25(state, unused, out_2029959036412177168);
}
void car_H_25(double *state, double *unused, double *out_6319704795959647456) {
  H_25(state, unused, out_6319704795959647456);
}
void car_h_24(double *state, double *unused, double *out_7512257906548473475) {
  h_24(state, unused, out_7512257906548473475);
}
void car_H_24(double *state, double *unused, double *out_8125327199119395527) {
  H_24(state, unused, out_8125327199119395527);
}
void car_h_30(double *state, double *unused, double *out_8800794262762528104) {
  h_30(state, unused, out_8800794262762528104);
}
void car_H_30(double *state, double *unused, double *out_5210348936258287405) {
  H_30(state, unused, out_5210348936258287405);
}
void car_h_26(double *state, double *unused, double *out_5247997729665394500) {
  h_26(state, unused, out_5247997729665394500);
}
void car_H_26(double *state, double *unused, double *out_6976558860069959360) {
  H_26(state, unused, out_6976558860069959360);
}
void car_h_27(double *state, double *unused, double *out_2971714231248668477) {
  h_27(state, unused, out_2971714231248668477);
}
void car_H_27(double *state, double *unused, double *out_7385112248058712316) {
  H_27(state, unused, out_7385112248058712316);
}
void car_h_29(double *state, double *unused, double *out_2554343205302354636) {
  h_29(state, unused, out_2554343205302354636);
}
void car_H_29(double *state, double *unused, double *out_4700117591943895221) {
  H_29(state, unused, out_4700117591943895221);
}
void car_h_28(double *state, double *unused, double *out_2028204378347006042) {
  h_28(state, unused, out_2028204378347006042);
}
void car_H_28(double *state, double *unused, double *out_8664227464696125821) {
  H_28(state, unused, out_8664227464696125821);
}
void car_h_31(double *state, double *unused, double *out_5733306220408495273) {
  h_31(state, unused, out_5733306220408495273);
}
void car_H_31(double *state, double *unused, double *out_6350350757836607884) {
  H_31(state, unused, out_6350350757836607884);
}
void car_predict(double *in_x, double *in_P, double *in_Q, double dt) {
  predict(in_x, in_P, in_Q, dt);
}
void car_set_rotational_inertia(double x) {
  set_rotational_inertia(x);
}
void car_set_center_to_front(double x) {
  set_center_to_front(x);
}
void car_set_center_to_rear(double x) {
  set_center_to_rear(x);
}
void car_set_stiffness_front(double x) {
  set_stiffness_front(x);
}
void car_set_stiffness_rear(double x) {
  set_stiffness_rear(x);
}
}

const EKF car = {
  .name = "car",
  .kinds = { 25, 24, 30, 26, 27, 29, 28, 31 },
  .feature_kinds = {  },
  .f_fun = car_f_fun,
  .F_fun = car_F_fun,
  .err_fun = car_err_fun,
  .inv_err_fun = car_inv_err_fun,
  .H_mod_fun = car_H_mod_fun,
  .predict = car_predict,
  .hs = {
    { 25, car_h_25 },
    { 24, car_h_24 },
    { 30, car_h_30 },
    { 26, car_h_26 },
    { 27, car_h_27 },
    { 29, car_h_29 },
    { 28, car_h_28 },
    { 31, car_h_31 },
  },
  .Hs = {
    { 25, car_H_25 },
    { 24, car_H_24 },
    { 30, car_H_30 },
    { 26, car_H_26 },
    { 27, car_H_27 },
    { 29, car_H_29 },
    { 28, car_H_28 },
    { 31, car_H_31 },
  },
  .updates = {
    { 25, car_update_25 },
    { 24, car_update_24 },
    { 30, car_update_30 },
    { 26, car_update_26 },
    { 27, car_update_27 },
    { 29, car_update_29 },
    { 28, car_update_28 },
    { 31, car_update_31 },
  },
  .Hes = {
  },
  .sets = {
    { "rotational_inertia", car_set_rotational_inertia },
    { "center_to_front", car_set_center_to_front },
    { "center_to_rear", car_set_center_to_rear },
    { "stiffness_front", car_set_stiffness_front },
    { "stiffness_rear", car_set_stiffness_rear },
  },
  .extra_routines = {
  },
};

ekf_lib_init(car)
