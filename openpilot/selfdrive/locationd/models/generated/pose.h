#pragma once
#include "rednose/helpers/ekf.h"
extern "C" {
void pose_update_4(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void pose_update_10(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void pose_update_13(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void pose_update_14(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void pose_err_fun(double *nom_x, double *delta_x, double *out_8333331524803850079);
void pose_inv_err_fun(double *nom_x, double *true_x, double *out_844418611292141183);
void pose_H_mod_fun(double *state, double *out_6155375541568394160);
void pose_f_fun(double *state, double dt, double *out_1658959730243699024);
void pose_F_fun(double *state, double dt, double *out_2109824762434445512);
void pose_h_4(double *state, double *unused, double *out_2019194453316699174);
void pose_H_4(double *state, double *unused, double *out_8519561322297249884);
void pose_h_10(double *state, double *unused, double *out_1052275115107118389);
void pose_H_10(double *state, double *unused, double *out_3917067234195066187);
void pose_h_13(double *state, double *unused, double *out_3343725422707357389);
void pose_H_13(double *state, double *unused, double *out_5307287496964917083);
void pose_h_14(double *state, double *unused, double *out_8463049526762943715);
void pose_H_14(double *state, double *unused, double *out_6844394319116929436);
void pose_predict(double *in_x, double *in_P, double *in_Q, double dt);
}