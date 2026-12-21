#pragma once
#include "rednose/helpers/ekf.h"
extern "C" {
void car_update_25(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void car_update_24(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void car_update_30(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void car_update_26(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void car_update_27(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void car_update_29(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void car_update_28(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void car_update_31(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void car_err_fun(double *nom_x, double *delta_x, double *out_2273751079572030785);
void car_inv_err_fun(double *nom_x, double *true_x, double *out_8056071612157400475);
void car_H_mod_fun(double *state, double *out_5814370353759350744);
void car_f_fun(double *state, double dt, double *out_2421809056173262006);
void car_F_fun(double *state, double dt, double *out_2626441889491442036);
void car_h_25(double *state, double *unused, double *out_2029959036412177168);
void car_H_25(double *state, double *unused, double *out_6319704795959647456);
void car_h_24(double *state, double *unused, double *out_7512257906548473475);
void car_H_24(double *state, double *unused, double *out_8125327199119395527);
void car_h_30(double *state, double *unused, double *out_8800794262762528104);
void car_H_30(double *state, double *unused, double *out_5210348936258287405);
void car_h_26(double *state, double *unused, double *out_5247997729665394500);
void car_H_26(double *state, double *unused, double *out_6976558860069959360);
void car_h_27(double *state, double *unused, double *out_2971714231248668477);
void car_H_27(double *state, double *unused, double *out_7385112248058712316);
void car_h_29(double *state, double *unused, double *out_2554343205302354636);
void car_H_29(double *state, double *unused, double *out_4700117591943895221);
void car_h_28(double *state, double *unused, double *out_2028204378347006042);
void car_H_28(double *state, double *unused, double *out_8664227464696125821);
void car_h_31(double *state, double *unused, double *out_5733306220408495273);
void car_H_31(double *state, double *unused, double *out_6350350757836607884);
void car_predict(double *in_x, double *in_P, double *in_Q, double dt);
void car_set_rotational_inertia(double x);
void car_set_center_to_front(double x);
void car_set_center_to_rear(double x);
void car_set_stiffness_front(double x);
void car_set_stiffness_rear(double x);
}