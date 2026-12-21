#include "pose.h"

namespace {
#define DIM 18
#define EDIM 18
#define MEDIM 18
typedef void (*Hfun)(double *, double *, double *);
const static double MAHA_THRESH_4 = 7.814727903251177;
const static double MAHA_THRESH_10 = 7.814727903251177;
const static double MAHA_THRESH_13 = 7.814727903251177;
const static double MAHA_THRESH_14 = 7.814727903251177;

/******************************************************************************
 *                      Code generated with SymPy 1.14.0                      *
 *                                                                            *
 *              See http://www.sympy.org/ for more information.               *
 *                                                                            *
 *                         This file is part of 'ekf'                         *
 ******************************************************************************/
void err_fun(double *nom_x, double *delta_x, double *out_8333331524803850079) {
   out_8333331524803850079[0] = delta_x[0] + nom_x[0];
   out_8333331524803850079[1] = delta_x[1] + nom_x[1];
   out_8333331524803850079[2] = delta_x[2] + nom_x[2];
   out_8333331524803850079[3] = delta_x[3] + nom_x[3];
   out_8333331524803850079[4] = delta_x[4] + nom_x[4];
   out_8333331524803850079[5] = delta_x[5] + nom_x[5];
   out_8333331524803850079[6] = delta_x[6] + nom_x[6];
   out_8333331524803850079[7] = delta_x[7] + nom_x[7];
   out_8333331524803850079[8] = delta_x[8] + nom_x[8];
   out_8333331524803850079[9] = delta_x[9] + nom_x[9];
   out_8333331524803850079[10] = delta_x[10] + nom_x[10];
   out_8333331524803850079[11] = delta_x[11] + nom_x[11];
   out_8333331524803850079[12] = delta_x[12] + nom_x[12];
   out_8333331524803850079[13] = delta_x[13] + nom_x[13];
   out_8333331524803850079[14] = delta_x[14] + nom_x[14];
   out_8333331524803850079[15] = delta_x[15] + nom_x[15];
   out_8333331524803850079[16] = delta_x[16] + nom_x[16];
   out_8333331524803850079[17] = delta_x[17] + nom_x[17];
}
void inv_err_fun(double *nom_x, double *true_x, double *out_844418611292141183) {
   out_844418611292141183[0] = -nom_x[0] + true_x[0];
   out_844418611292141183[1] = -nom_x[1] + true_x[1];
   out_844418611292141183[2] = -nom_x[2] + true_x[2];
   out_844418611292141183[3] = -nom_x[3] + true_x[3];
   out_844418611292141183[4] = -nom_x[4] + true_x[4];
   out_844418611292141183[5] = -nom_x[5] + true_x[5];
   out_844418611292141183[6] = -nom_x[6] + true_x[6];
   out_844418611292141183[7] = -nom_x[7] + true_x[7];
   out_844418611292141183[8] = -nom_x[8] + true_x[8];
   out_844418611292141183[9] = -nom_x[9] + true_x[9];
   out_844418611292141183[10] = -nom_x[10] + true_x[10];
   out_844418611292141183[11] = -nom_x[11] + true_x[11];
   out_844418611292141183[12] = -nom_x[12] + true_x[12];
   out_844418611292141183[13] = -nom_x[13] + true_x[13];
   out_844418611292141183[14] = -nom_x[14] + true_x[14];
   out_844418611292141183[15] = -nom_x[15] + true_x[15];
   out_844418611292141183[16] = -nom_x[16] + true_x[16];
   out_844418611292141183[17] = -nom_x[17] + true_x[17];
}
void H_mod_fun(double *state, double *out_6155375541568394160) {
   out_6155375541568394160[0] = 1.0;
   out_6155375541568394160[1] = 0.0;
   out_6155375541568394160[2] = 0.0;
   out_6155375541568394160[3] = 0.0;
   out_6155375541568394160[4] = 0.0;
   out_6155375541568394160[5] = 0.0;
   out_6155375541568394160[6] = 0.0;
   out_6155375541568394160[7] = 0.0;
   out_6155375541568394160[8] = 0.0;
   out_6155375541568394160[9] = 0.0;
   out_6155375541568394160[10] = 0.0;
   out_6155375541568394160[11] = 0.0;
   out_6155375541568394160[12] = 0.0;
   out_6155375541568394160[13] = 0.0;
   out_6155375541568394160[14] = 0.0;
   out_6155375541568394160[15] = 0.0;
   out_6155375541568394160[16] = 0.0;
   out_6155375541568394160[17] = 0.0;
   out_6155375541568394160[18] = 0.0;
   out_6155375541568394160[19] = 1.0;
   out_6155375541568394160[20] = 0.0;
   out_6155375541568394160[21] = 0.0;
   out_6155375541568394160[22] = 0.0;
   out_6155375541568394160[23] = 0.0;
   out_6155375541568394160[24] = 0.0;
   out_6155375541568394160[25] = 0.0;
   out_6155375541568394160[26] = 0.0;
   out_6155375541568394160[27] = 0.0;
   out_6155375541568394160[28] = 0.0;
   out_6155375541568394160[29] = 0.0;
   out_6155375541568394160[30] = 0.0;
   out_6155375541568394160[31] = 0.0;
   out_6155375541568394160[32] = 0.0;
   out_6155375541568394160[33] = 0.0;
   out_6155375541568394160[34] = 0.0;
   out_6155375541568394160[35] = 0.0;
   out_6155375541568394160[36] = 0.0;
   out_6155375541568394160[37] = 0.0;
   out_6155375541568394160[38] = 1.0;
   out_6155375541568394160[39] = 0.0;
   out_6155375541568394160[40] = 0.0;
   out_6155375541568394160[41] = 0.0;
   out_6155375541568394160[42] = 0.0;
   out_6155375541568394160[43] = 0.0;
   out_6155375541568394160[44] = 0.0;
   out_6155375541568394160[45] = 0.0;
   out_6155375541568394160[46] = 0.0;
   out_6155375541568394160[47] = 0.0;
   out_6155375541568394160[48] = 0.0;
   out_6155375541568394160[49] = 0.0;
   out_6155375541568394160[50] = 0.0;
   out_6155375541568394160[51] = 0.0;
   out_6155375541568394160[52] = 0.0;
   out_6155375541568394160[53] = 0.0;
   out_6155375541568394160[54] = 0.0;
   out_6155375541568394160[55] = 0.0;
   out_6155375541568394160[56] = 0.0;
   out_6155375541568394160[57] = 1.0;
   out_6155375541568394160[58] = 0.0;
   out_6155375541568394160[59] = 0.0;
   out_6155375541568394160[60] = 0.0;
   out_6155375541568394160[61] = 0.0;
   out_6155375541568394160[62] = 0.0;
   out_6155375541568394160[63] = 0.0;
   out_6155375541568394160[64] = 0.0;
   out_6155375541568394160[65] = 0.0;
   out_6155375541568394160[66] = 0.0;
   out_6155375541568394160[67] = 0.0;
   out_6155375541568394160[68] = 0.0;
   out_6155375541568394160[69] = 0.0;
   out_6155375541568394160[70] = 0.0;
   out_6155375541568394160[71] = 0.0;
   out_6155375541568394160[72] = 0.0;
   out_6155375541568394160[73] = 0.0;
   out_6155375541568394160[74] = 0.0;
   out_6155375541568394160[75] = 0.0;
   out_6155375541568394160[76] = 1.0;
   out_6155375541568394160[77] = 0.0;
   out_6155375541568394160[78] = 0.0;
   out_6155375541568394160[79] = 0.0;
   out_6155375541568394160[80] = 0.0;
   out_6155375541568394160[81] = 0.0;
   out_6155375541568394160[82] = 0.0;
   out_6155375541568394160[83] = 0.0;
   out_6155375541568394160[84] = 0.0;
   out_6155375541568394160[85] = 0.0;
   out_6155375541568394160[86] = 0.0;
   out_6155375541568394160[87] = 0.0;
   out_6155375541568394160[88] = 0.0;
   out_6155375541568394160[89] = 0.0;
   out_6155375541568394160[90] = 0.0;
   out_6155375541568394160[91] = 0.0;
   out_6155375541568394160[92] = 0.0;
   out_6155375541568394160[93] = 0.0;
   out_6155375541568394160[94] = 0.0;
   out_6155375541568394160[95] = 1.0;
   out_6155375541568394160[96] = 0.0;
   out_6155375541568394160[97] = 0.0;
   out_6155375541568394160[98] = 0.0;
   out_6155375541568394160[99] = 0.0;
   out_6155375541568394160[100] = 0.0;
   out_6155375541568394160[101] = 0.0;
   out_6155375541568394160[102] = 0.0;
   out_6155375541568394160[103] = 0.0;
   out_6155375541568394160[104] = 0.0;
   out_6155375541568394160[105] = 0.0;
   out_6155375541568394160[106] = 0.0;
   out_6155375541568394160[107] = 0.0;
   out_6155375541568394160[108] = 0.0;
   out_6155375541568394160[109] = 0.0;
   out_6155375541568394160[110] = 0.0;
   out_6155375541568394160[111] = 0.0;
   out_6155375541568394160[112] = 0.0;
   out_6155375541568394160[113] = 0.0;
   out_6155375541568394160[114] = 1.0;
   out_6155375541568394160[115] = 0.0;
   out_6155375541568394160[116] = 0.0;
   out_6155375541568394160[117] = 0.0;
   out_6155375541568394160[118] = 0.0;
   out_6155375541568394160[119] = 0.0;
   out_6155375541568394160[120] = 0.0;
   out_6155375541568394160[121] = 0.0;
   out_6155375541568394160[122] = 0.0;
   out_6155375541568394160[123] = 0.0;
   out_6155375541568394160[124] = 0.0;
   out_6155375541568394160[125] = 0.0;
   out_6155375541568394160[126] = 0.0;
   out_6155375541568394160[127] = 0.0;
   out_6155375541568394160[128] = 0.0;
   out_6155375541568394160[129] = 0.0;
   out_6155375541568394160[130] = 0.0;
   out_6155375541568394160[131] = 0.0;
   out_6155375541568394160[132] = 0.0;
   out_6155375541568394160[133] = 1.0;
   out_6155375541568394160[134] = 0.0;
   out_6155375541568394160[135] = 0.0;
   out_6155375541568394160[136] = 0.0;
   out_6155375541568394160[137] = 0.0;
   out_6155375541568394160[138] = 0.0;
   out_6155375541568394160[139] = 0.0;
   out_6155375541568394160[140] = 0.0;
   out_6155375541568394160[141] = 0.0;
   out_6155375541568394160[142] = 0.0;
   out_6155375541568394160[143] = 0.0;
   out_6155375541568394160[144] = 0.0;
   out_6155375541568394160[145] = 0.0;
   out_6155375541568394160[146] = 0.0;
   out_6155375541568394160[147] = 0.0;
   out_6155375541568394160[148] = 0.0;
   out_6155375541568394160[149] = 0.0;
   out_6155375541568394160[150] = 0.0;
   out_6155375541568394160[151] = 0.0;
   out_6155375541568394160[152] = 1.0;
   out_6155375541568394160[153] = 0.0;
   out_6155375541568394160[154] = 0.0;
   out_6155375541568394160[155] = 0.0;
   out_6155375541568394160[156] = 0.0;
   out_6155375541568394160[157] = 0.0;
   out_6155375541568394160[158] = 0.0;
   out_6155375541568394160[159] = 0.0;
   out_6155375541568394160[160] = 0.0;
   out_6155375541568394160[161] = 0.0;
   out_6155375541568394160[162] = 0.0;
   out_6155375541568394160[163] = 0.0;
   out_6155375541568394160[164] = 0.0;
   out_6155375541568394160[165] = 0.0;
   out_6155375541568394160[166] = 0.0;
   out_6155375541568394160[167] = 0.0;
   out_6155375541568394160[168] = 0.0;
   out_6155375541568394160[169] = 0.0;
   out_6155375541568394160[170] = 0.0;
   out_6155375541568394160[171] = 1.0;
   out_6155375541568394160[172] = 0.0;
   out_6155375541568394160[173] = 0.0;
   out_6155375541568394160[174] = 0.0;
   out_6155375541568394160[175] = 0.0;
   out_6155375541568394160[176] = 0.0;
   out_6155375541568394160[177] = 0.0;
   out_6155375541568394160[178] = 0.0;
   out_6155375541568394160[179] = 0.0;
   out_6155375541568394160[180] = 0.0;
   out_6155375541568394160[181] = 0.0;
   out_6155375541568394160[182] = 0.0;
   out_6155375541568394160[183] = 0.0;
   out_6155375541568394160[184] = 0.0;
   out_6155375541568394160[185] = 0.0;
   out_6155375541568394160[186] = 0.0;
   out_6155375541568394160[187] = 0.0;
   out_6155375541568394160[188] = 0.0;
   out_6155375541568394160[189] = 0.0;
   out_6155375541568394160[190] = 1.0;
   out_6155375541568394160[191] = 0.0;
   out_6155375541568394160[192] = 0.0;
   out_6155375541568394160[193] = 0.0;
   out_6155375541568394160[194] = 0.0;
   out_6155375541568394160[195] = 0.0;
   out_6155375541568394160[196] = 0.0;
   out_6155375541568394160[197] = 0.0;
   out_6155375541568394160[198] = 0.0;
   out_6155375541568394160[199] = 0.0;
   out_6155375541568394160[200] = 0.0;
   out_6155375541568394160[201] = 0.0;
   out_6155375541568394160[202] = 0.0;
   out_6155375541568394160[203] = 0.0;
   out_6155375541568394160[204] = 0.0;
   out_6155375541568394160[205] = 0.0;
   out_6155375541568394160[206] = 0.0;
   out_6155375541568394160[207] = 0.0;
   out_6155375541568394160[208] = 0.0;
   out_6155375541568394160[209] = 1.0;
   out_6155375541568394160[210] = 0.0;
   out_6155375541568394160[211] = 0.0;
   out_6155375541568394160[212] = 0.0;
   out_6155375541568394160[213] = 0.0;
   out_6155375541568394160[214] = 0.0;
   out_6155375541568394160[215] = 0.0;
   out_6155375541568394160[216] = 0.0;
   out_6155375541568394160[217] = 0.0;
   out_6155375541568394160[218] = 0.0;
   out_6155375541568394160[219] = 0.0;
   out_6155375541568394160[220] = 0.0;
   out_6155375541568394160[221] = 0.0;
   out_6155375541568394160[222] = 0.0;
   out_6155375541568394160[223] = 0.0;
   out_6155375541568394160[224] = 0.0;
   out_6155375541568394160[225] = 0.0;
   out_6155375541568394160[226] = 0.0;
   out_6155375541568394160[227] = 0.0;
   out_6155375541568394160[228] = 1.0;
   out_6155375541568394160[229] = 0.0;
   out_6155375541568394160[230] = 0.0;
   out_6155375541568394160[231] = 0.0;
   out_6155375541568394160[232] = 0.0;
   out_6155375541568394160[233] = 0.0;
   out_6155375541568394160[234] = 0.0;
   out_6155375541568394160[235] = 0.0;
   out_6155375541568394160[236] = 0.0;
   out_6155375541568394160[237] = 0.0;
   out_6155375541568394160[238] = 0.0;
   out_6155375541568394160[239] = 0.0;
   out_6155375541568394160[240] = 0.0;
   out_6155375541568394160[241] = 0.0;
   out_6155375541568394160[242] = 0.0;
   out_6155375541568394160[243] = 0.0;
   out_6155375541568394160[244] = 0.0;
   out_6155375541568394160[245] = 0.0;
   out_6155375541568394160[246] = 0.0;
   out_6155375541568394160[247] = 1.0;
   out_6155375541568394160[248] = 0.0;
   out_6155375541568394160[249] = 0.0;
   out_6155375541568394160[250] = 0.0;
   out_6155375541568394160[251] = 0.0;
   out_6155375541568394160[252] = 0.0;
   out_6155375541568394160[253] = 0.0;
   out_6155375541568394160[254] = 0.0;
   out_6155375541568394160[255] = 0.0;
   out_6155375541568394160[256] = 0.0;
   out_6155375541568394160[257] = 0.0;
   out_6155375541568394160[258] = 0.0;
   out_6155375541568394160[259] = 0.0;
   out_6155375541568394160[260] = 0.0;
   out_6155375541568394160[261] = 0.0;
   out_6155375541568394160[262] = 0.0;
   out_6155375541568394160[263] = 0.0;
   out_6155375541568394160[264] = 0.0;
   out_6155375541568394160[265] = 0.0;
   out_6155375541568394160[266] = 1.0;
   out_6155375541568394160[267] = 0.0;
   out_6155375541568394160[268] = 0.0;
   out_6155375541568394160[269] = 0.0;
   out_6155375541568394160[270] = 0.0;
   out_6155375541568394160[271] = 0.0;
   out_6155375541568394160[272] = 0.0;
   out_6155375541568394160[273] = 0.0;
   out_6155375541568394160[274] = 0.0;
   out_6155375541568394160[275] = 0.0;
   out_6155375541568394160[276] = 0.0;
   out_6155375541568394160[277] = 0.0;
   out_6155375541568394160[278] = 0.0;
   out_6155375541568394160[279] = 0.0;
   out_6155375541568394160[280] = 0.0;
   out_6155375541568394160[281] = 0.0;
   out_6155375541568394160[282] = 0.0;
   out_6155375541568394160[283] = 0.0;
   out_6155375541568394160[284] = 0.0;
   out_6155375541568394160[285] = 1.0;
   out_6155375541568394160[286] = 0.0;
   out_6155375541568394160[287] = 0.0;
   out_6155375541568394160[288] = 0.0;
   out_6155375541568394160[289] = 0.0;
   out_6155375541568394160[290] = 0.0;
   out_6155375541568394160[291] = 0.0;
   out_6155375541568394160[292] = 0.0;
   out_6155375541568394160[293] = 0.0;
   out_6155375541568394160[294] = 0.0;
   out_6155375541568394160[295] = 0.0;
   out_6155375541568394160[296] = 0.0;
   out_6155375541568394160[297] = 0.0;
   out_6155375541568394160[298] = 0.0;
   out_6155375541568394160[299] = 0.0;
   out_6155375541568394160[300] = 0.0;
   out_6155375541568394160[301] = 0.0;
   out_6155375541568394160[302] = 0.0;
   out_6155375541568394160[303] = 0.0;
   out_6155375541568394160[304] = 1.0;
   out_6155375541568394160[305] = 0.0;
   out_6155375541568394160[306] = 0.0;
   out_6155375541568394160[307] = 0.0;
   out_6155375541568394160[308] = 0.0;
   out_6155375541568394160[309] = 0.0;
   out_6155375541568394160[310] = 0.0;
   out_6155375541568394160[311] = 0.0;
   out_6155375541568394160[312] = 0.0;
   out_6155375541568394160[313] = 0.0;
   out_6155375541568394160[314] = 0.0;
   out_6155375541568394160[315] = 0.0;
   out_6155375541568394160[316] = 0.0;
   out_6155375541568394160[317] = 0.0;
   out_6155375541568394160[318] = 0.0;
   out_6155375541568394160[319] = 0.0;
   out_6155375541568394160[320] = 0.0;
   out_6155375541568394160[321] = 0.0;
   out_6155375541568394160[322] = 0.0;
   out_6155375541568394160[323] = 1.0;
}
void f_fun(double *state, double dt, double *out_1658959730243699024) {
   out_1658959730243699024[0] = atan2((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), -(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]));
   out_1658959730243699024[1] = asin(sin(dt*state[7])*cos(state[0])*cos(state[1]) - sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1]) + sin(state[1])*cos(dt*state[7])*cos(dt*state[8]));
   out_1658959730243699024[2] = atan2(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), -(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]));
   out_1658959730243699024[3] = dt*state[12] + state[3];
   out_1658959730243699024[4] = dt*state[13] + state[4];
   out_1658959730243699024[5] = dt*state[14] + state[5];
   out_1658959730243699024[6] = state[6];
   out_1658959730243699024[7] = state[7];
   out_1658959730243699024[8] = state[8];
   out_1658959730243699024[9] = state[9];
   out_1658959730243699024[10] = state[10];
   out_1658959730243699024[11] = state[11];
   out_1658959730243699024[12] = state[12];
   out_1658959730243699024[13] = state[13];
   out_1658959730243699024[14] = state[14];
   out_1658959730243699024[15] = state[15];
   out_1658959730243699024[16] = state[16];
   out_1658959730243699024[17] = state[17];
}
void F_fun(double *state, double dt, double *out_2109824762434445512) {
   out_2109824762434445512[0] = ((-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*cos(state[0])*cos(state[1]) - sin(state[0])*cos(dt*state[6])*cos(dt*state[7])*cos(state[1]))*(-(sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) - sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2)) + ((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*cos(state[0])*cos(state[1]) - sin(dt*state[6])*sin(state[0])*cos(dt*state[7])*cos(state[1]))*(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2));
   out_2109824762434445512[1] = ((-sin(dt*state[6])*sin(dt*state[8]) - sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*cos(state[1]) - (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*sin(state[1]) - sin(state[1])*cos(dt*state[6])*cos(dt*state[7])*cos(state[0]))*(-(sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) - sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2)) + (-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))*(-(sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*sin(state[1]) + (-sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) + sin(dt*state[8])*cos(dt*state[6]))*cos(state[1]) - sin(dt*state[6])*sin(state[1])*cos(dt*state[7])*cos(state[0]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2));
   out_2109824762434445512[2] = 0;
   out_2109824762434445512[3] = 0;
   out_2109824762434445512[4] = 0;
   out_2109824762434445512[5] = 0;
   out_2109824762434445512[6] = (-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))*(dt*cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]) + (-dt*sin(dt*state[6])*sin(dt*state[8]) - dt*sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-dt*sin(dt*state[6])*cos(dt*state[8]) + dt*sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2)) + (-(sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) - sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))*(-dt*sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]) + (-dt*sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) - dt*cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (dt*sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - dt*sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2));
   out_2109824762434445512[7] = (-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))*(-dt*sin(dt*state[6])*sin(dt*state[7])*cos(state[0])*cos(state[1]) + dt*sin(dt*state[6])*sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1]) - dt*sin(dt*state[6])*sin(state[1])*cos(dt*state[7])*cos(dt*state[8]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2)) + (-(sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) - sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))*(-dt*sin(dt*state[7])*cos(dt*state[6])*cos(state[0])*cos(state[1]) + dt*sin(dt*state[8])*sin(state[0])*cos(dt*state[6])*cos(dt*state[7])*cos(state[1]) - dt*sin(state[1])*cos(dt*state[6])*cos(dt*state[7])*cos(dt*state[8]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2));
   out_2109824762434445512[8] = ((dt*sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + dt*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (dt*sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - dt*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]))*(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2)) + ((dt*sin(dt*state[6])*sin(dt*state[8]) + dt*sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (-dt*sin(dt*state[6])*cos(dt*state[8]) + dt*sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]))*(-(sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) - sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2));
   out_2109824762434445512[9] = 0;
   out_2109824762434445512[10] = 0;
   out_2109824762434445512[11] = 0;
   out_2109824762434445512[12] = 0;
   out_2109824762434445512[13] = 0;
   out_2109824762434445512[14] = 0;
   out_2109824762434445512[15] = 0;
   out_2109824762434445512[16] = 0;
   out_2109824762434445512[17] = 0;
   out_2109824762434445512[18] = (-sin(dt*state[7])*sin(state[0])*cos(state[1]) - sin(dt*state[8])*cos(dt*state[7])*cos(state[0])*cos(state[1]))/sqrt(1 - pow(sin(dt*state[7])*cos(state[0])*cos(state[1]) - sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1]) + sin(state[1])*cos(dt*state[7])*cos(dt*state[8]), 2));
   out_2109824762434445512[19] = (-sin(dt*state[7])*sin(state[1])*cos(state[0]) + sin(dt*state[8])*sin(state[0])*sin(state[1])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))/sqrt(1 - pow(sin(dt*state[7])*cos(state[0])*cos(state[1]) - sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1]) + sin(state[1])*cos(dt*state[7])*cos(dt*state[8]), 2));
   out_2109824762434445512[20] = 0;
   out_2109824762434445512[21] = 0;
   out_2109824762434445512[22] = 0;
   out_2109824762434445512[23] = 0;
   out_2109824762434445512[24] = 0;
   out_2109824762434445512[25] = (dt*sin(dt*state[7])*sin(dt*state[8])*sin(state[0])*cos(state[1]) - dt*sin(dt*state[7])*sin(state[1])*cos(dt*state[8]) + dt*cos(dt*state[7])*cos(state[0])*cos(state[1]))/sqrt(1 - pow(sin(dt*state[7])*cos(state[0])*cos(state[1]) - sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1]) + sin(state[1])*cos(dt*state[7])*cos(dt*state[8]), 2));
   out_2109824762434445512[26] = (-dt*sin(dt*state[8])*sin(state[1])*cos(dt*state[7]) - dt*sin(state[0])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))/sqrt(1 - pow(sin(dt*state[7])*cos(state[0])*cos(state[1]) - sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1]) + sin(state[1])*cos(dt*state[7])*cos(dt*state[8]), 2));
   out_2109824762434445512[27] = 0;
   out_2109824762434445512[28] = 0;
   out_2109824762434445512[29] = 0;
   out_2109824762434445512[30] = 0;
   out_2109824762434445512[31] = 0;
   out_2109824762434445512[32] = 0;
   out_2109824762434445512[33] = 0;
   out_2109824762434445512[34] = 0;
   out_2109824762434445512[35] = 0;
   out_2109824762434445512[36] = ((sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[7]))*((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) - (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) - sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2)) + ((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[7]))*(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2));
   out_2109824762434445512[37] = (-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))*(-sin(dt*state[7])*sin(state[2])*cos(state[0])*cos(state[1]) + sin(dt*state[8])*sin(state[0])*sin(state[2])*cos(dt*state[7])*cos(state[1]) - sin(state[1])*sin(state[2])*cos(dt*state[7])*cos(dt*state[8]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2)) + ((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) - (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) - sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))*(-sin(dt*state[7])*cos(state[0])*cos(state[1])*cos(state[2]) + sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1])*cos(state[2]) - sin(state[1])*cos(dt*state[7])*cos(dt*state[8])*cos(state[2]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2));
   out_2109824762434445512[38] = ((-sin(state[0])*sin(state[2]) - sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))*(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2)) + ((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (-sin(state[0])*sin(state[1])*sin(state[2]) - cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) - sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))*((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) - (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) - sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2));
   out_2109824762434445512[39] = 0;
   out_2109824762434445512[40] = 0;
   out_2109824762434445512[41] = 0;
   out_2109824762434445512[42] = 0;
   out_2109824762434445512[43] = (-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))*(dt*(sin(state[0])*cos(state[2]) - sin(state[1])*sin(state[2])*cos(state[0]))*cos(dt*state[7]) - dt*(sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[7])*sin(dt*state[8]) - dt*sin(dt*state[7])*sin(state[2])*cos(dt*state[8])*cos(state[1]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2)) + ((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) - (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) - sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))*(dt*(-sin(state[0])*sin(state[2]) - sin(state[1])*cos(state[0])*cos(state[2]))*cos(dt*state[7]) - dt*(sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[7])*sin(dt*state[8]) - dt*sin(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2));
   out_2109824762434445512[44] = (dt*(sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*cos(dt*state[7])*cos(dt*state[8]) - dt*sin(dt*state[8])*sin(state[2])*cos(dt*state[7])*cos(state[1]))*(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2)) + (dt*(sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*cos(dt*state[7])*cos(dt*state[8]) - dt*sin(dt*state[8])*cos(dt*state[7])*cos(state[1])*cos(state[2]))*((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) - (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) - sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2));
   out_2109824762434445512[45] = 0;
   out_2109824762434445512[46] = 0;
   out_2109824762434445512[47] = 0;
   out_2109824762434445512[48] = 0;
   out_2109824762434445512[49] = 0;
   out_2109824762434445512[50] = 0;
   out_2109824762434445512[51] = 0;
   out_2109824762434445512[52] = 0;
   out_2109824762434445512[53] = 0;
   out_2109824762434445512[54] = 0;
   out_2109824762434445512[55] = 0;
   out_2109824762434445512[56] = 0;
   out_2109824762434445512[57] = 1;
   out_2109824762434445512[58] = 0;
   out_2109824762434445512[59] = 0;
   out_2109824762434445512[60] = 0;
   out_2109824762434445512[61] = 0;
   out_2109824762434445512[62] = 0;
   out_2109824762434445512[63] = 0;
   out_2109824762434445512[64] = 0;
   out_2109824762434445512[65] = 0;
   out_2109824762434445512[66] = dt;
   out_2109824762434445512[67] = 0;
   out_2109824762434445512[68] = 0;
   out_2109824762434445512[69] = 0;
   out_2109824762434445512[70] = 0;
   out_2109824762434445512[71] = 0;
   out_2109824762434445512[72] = 0;
   out_2109824762434445512[73] = 0;
   out_2109824762434445512[74] = 0;
   out_2109824762434445512[75] = 0;
   out_2109824762434445512[76] = 1;
   out_2109824762434445512[77] = 0;
   out_2109824762434445512[78] = 0;
   out_2109824762434445512[79] = 0;
   out_2109824762434445512[80] = 0;
   out_2109824762434445512[81] = 0;
   out_2109824762434445512[82] = 0;
   out_2109824762434445512[83] = 0;
   out_2109824762434445512[84] = 0;
   out_2109824762434445512[85] = dt;
   out_2109824762434445512[86] = 0;
   out_2109824762434445512[87] = 0;
   out_2109824762434445512[88] = 0;
   out_2109824762434445512[89] = 0;
   out_2109824762434445512[90] = 0;
   out_2109824762434445512[91] = 0;
   out_2109824762434445512[92] = 0;
   out_2109824762434445512[93] = 0;
   out_2109824762434445512[94] = 0;
   out_2109824762434445512[95] = 1;
   out_2109824762434445512[96] = 0;
   out_2109824762434445512[97] = 0;
   out_2109824762434445512[98] = 0;
   out_2109824762434445512[99] = 0;
   out_2109824762434445512[100] = 0;
   out_2109824762434445512[101] = 0;
   out_2109824762434445512[102] = 0;
   out_2109824762434445512[103] = 0;
   out_2109824762434445512[104] = dt;
   out_2109824762434445512[105] = 0;
   out_2109824762434445512[106] = 0;
   out_2109824762434445512[107] = 0;
   out_2109824762434445512[108] = 0;
   out_2109824762434445512[109] = 0;
   out_2109824762434445512[110] = 0;
   out_2109824762434445512[111] = 0;
   out_2109824762434445512[112] = 0;
   out_2109824762434445512[113] = 0;
   out_2109824762434445512[114] = 1;
   out_2109824762434445512[115] = 0;
   out_2109824762434445512[116] = 0;
   out_2109824762434445512[117] = 0;
   out_2109824762434445512[118] = 0;
   out_2109824762434445512[119] = 0;
   out_2109824762434445512[120] = 0;
   out_2109824762434445512[121] = 0;
   out_2109824762434445512[122] = 0;
   out_2109824762434445512[123] = 0;
   out_2109824762434445512[124] = 0;
   out_2109824762434445512[125] = 0;
   out_2109824762434445512[126] = 0;
   out_2109824762434445512[127] = 0;
   out_2109824762434445512[128] = 0;
   out_2109824762434445512[129] = 0;
   out_2109824762434445512[130] = 0;
   out_2109824762434445512[131] = 0;
   out_2109824762434445512[132] = 0;
   out_2109824762434445512[133] = 1;
   out_2109824762434445512[134] = 0;
   out_2109824762434445512[135] = 0;
   out_2109824762434445512[136] = 0;
   out_2109824762434445512[137] = 0;
   out_2109824762434445512[138] = 0;
   out_2109824762434445512[139] = 0;
   out_2109824762434445512[140] = 0;
   out_2109824762434445512[141] = 0;
   out_2109824762434445512[142] = 0;
   out_2109824762434445512[143] = 0;
   out_2109824762434445512[144] = 0;
   out_2109824762434445512[145] = 0;
   out_2109824762434445512[146] = 0;
   out_2109824762434445512[147] = 0;
   out_2109824762434445512[148] = 0;
   out_2109824762434445512[149] = 0;
   out_2109824762434445512[150] = 0;
   out_2109824762434445512[151] = 0;
   out_2109824762434445512[152] = 1;
   out_2109824762434445512[153] = 0;
   out_2109824762434445512[154] = 0;
   out_2109824762434445512[155] = 0;
   out_2109824762434445512[156] = 0;
   out_2109824762434445512[157] = 0;
   out_2109824762434445512[158] = 0;
   out_2109824762434445512[159] = 0;
   out_2109824762434445512[160] = 0;
   out_2109824762434445512[161] = 0;
   out_2109824762434445512[162] = 0;
   out_2109824762434445512[163] = 0;
   out_2109824762434445512[164] = 0;
   out_2109824762434445512[165] = 0;
   out_2109824762434445512[166] = 0;
   out_2109824762434445512[167] = 0;
   out_2109824762434445512[168] = 0;
   out_2109824762434445512[169] = 0;
   out_2109824762434445512[170] = 0;
   out_2109824762434445512[171] = 1;
   out_2109824762434445512[172] = 0;
   out_2109824762434445512[173] = 0;
   out_2109824762434445512[174] = 0;
   out_2109824762434445512[175] = 0;
   out_2109824762434445512[176] = 0;
   out_2109824762434445512[177] = 0;
   out_2109824762434445512[178] = 0;
   out_2109824762434445512[179] = 0;
   out_2109824762434445512[180] = 0;
   out_2109824762434445512[181] = 0;
   out_2109824762434445512[182] = 0;
   out_2109824762434445512[183] = 0;
   out_2109824762434445512[184] = 0;
   out_2109824762434445512[185] = 0;
   out_2109824762434445512[186] = 0;
   out_2109824762434445512[187] = 0;
   out_2109824762434445512[188] = 0;
   out_2109824762434445512[189] = 0;
   out_2109824762434445512[190] = 1;
   out_2109824762434445512[191] = 0;
   out_2109824762434445512[192] = 0;
   out_2109824762434445512[193] = 0;
   out_2109824762434445512[194] = 0;
   out_2109824762434445512[195] = 0;
   out_2109824762434445512[196] = 0;
   out_2109824762434445512[197] = 0;
   out_2109824762434445512[198] = 0;
   out_2109824762434445512[199] = 0;
   out_2109824762434445512[200] = 0;
   out_2109824762434445512[201] = 0;
   out_2109824762434445512[202] = 0;
   out_2109824762434445512[203] = 0;
   out_2109824762434445512[204] = 0;
   out_2109824762434445512[205] = 0;
   out_2109824762434445512[206] = 0;
   out_2109824762434445512[207] = 0;
   out_2109824762434445512[208] = 0;
   out_2109824762434445512[209] = 1;
   out_2109824762434445512[210] = 0;
   out_2109824762434445512[211] = 0;
   out_2109824762434445512[212] = 0;
   out_2109824762434445512[213] = 0;
   out_2109824762434445512[214] = 0;
   out_2109824762434445512[215] = 0;
   out_2109824762434445512[216] = 0;
   out_2109824762434445512[217] = 0;
   out_2109824762434445512[218] = 0;
   out_2109824762434445512[219] = 0;
   out_2109824762434445512[220] = 0;
   out_2109824762434445512[221] = 0;
   out_2109824762434445512[222] = 0;
   out_2109824762434445512[223] = 0;
   out_2109824762434445512[224] = 0;
   out_2109824762434445512[225] = 0;
   out_2109824762434445512[226] = 0;
   out_2109824762434445512[227] = 0;
   out_2109824762434445512[228] = 1;
   out_2109824762434445512[229] = 0;
   out_2109824762434445512[230] = 0;
   out_2109824762434445512[231] = 0;
   out_2109824762434445512[232] = 0;
   out_2109824762434445512[233] = 0;
   out_2109824762434445512[234] = 0;
   out_2109824762434445512[235] = 0;
   out_2109824762434445512[236] = 0;
   out_2109824762434445512[237] = 0;
   out_2109824762434445512[238] = 0;
   out_2109824762434445512[239] = 0;
   out_2109824762434445512[240] = 0;
   out_2109824762434445512[241] = 0;
   out_2109824762434445512[242] = 0;
   out_2109824762434445512[243] = 0;
   out_2109824762434445512[244] = 0;
   out_2109824762434445512[245] = 0;
   out_2109824762434445512[246] = 0;
   out_2109824762434445512[247] = 1;
   out_2109824762434445512[248] = 0;
   out_2109824762434445512[249] = 0;
   out_2109824762434445512[250] = 0;
   out_2109824762434445512[251] = 0;
   out_2109824762434445512[252] = 0;
   out_2109824762434445512[253] = 0;
   out_2109824762434445512[254] = 0;
   out_2109824762434445512[255] = 0;
   out_2109824762434445512[256] = 0;
   out_2109824762434445512[257] = 0;
   out_2109824762434445512[258] = 0;
   out_2109824762434445512[259] = 0;
   out_2109824762434445512[260] = 0;
   out_2109824762434445512[261] = 0;
   out_2109824762434445512[262] = 0;
   out_2109824762434445512[263] = 0;
   out_2109824762434445512[264] = 0;
   out_2109824762434445512[265] = 0;
   out_2109824762434445512[266] = 1;
   out_2109824762434445512[267] = 0;
   out_2109824762434445512[268] = 0;
   out_2109824762434445512[269] = 0;
   out_2109824762434445512[270] = 0;
   out_2109824762434445512[271] = 0;
   out_2109824762434445512[272] = 0;
   out_2109824762434445512[273] = 0;
   out_2109824762434445512[274] = 0;
   out_2109824762434445512[275] = 0;
   out_2109824762434445512[276] = 0;
   out_2109824762434445512[277] = 0;
   out_2109824762434445512[278] = 0;
   out_2109824762434445512[279] = 0;
   out_2109824762434445512[280] = 0;
   out_2109824762434445512[281] = 0;
   out_2109824762434445512[282] = 0;
   out_2109824762434445512[283] = 0;
   out_2109824762434445512[284] = 0;
   out_2109824762434445512[285] = 1;
   out_2109824762434445512[286] = 0;
   out_2109824762434445512[287] = 0;
   out_2109824762434445512[288] = 0;
   out_2109824762434445512[289] = 0;
   out_2109824762434445512[290] = 0;
   out_2109824762434445512[291] = 0;
   out_2109824762434445512[292] = 0;
   out_2109824762434445512[293] = 0;
   out_2109824762434445512[294] = 0;
   out_2109824762434445512[295] = 0;
   out_2109824762434445512[296] = 0;
   out_2109824762434445512[297] = 0;
   out_2109824762434445512[298] = 0;
   out_2109824762434445512[299] = 0;
   out_2109824762434445512[300] = 0;
   out_2109824762434445512[301] = 0;
   out_2109824762434445512[302] = 0;
   out_2109824762434445512[303] = 0;
   out_2109824762434445512[304] = 1;
   out_2109824762434445512[305] = 0;
   out_2109824762434445512[306] = 0;
   out_2109824762434445512[307] = 0;
   out_2109824762434445512[308] = 0;
   out_2109824762434445512[309] = 0;
   out_2109824762434445512[310] = 0;
   out_2109824762434445512[311] = 0;
   out_2109824762434445512[312] = 0;
   out_2109824762434445512[313] = 0;
   out_2109824762434445512[314] = 0;
   out_2109824762434445512[315] = 0;
   out_2109824762434445512[316] = 0;
   out_2109824762434445512[317] = 0;
   out_2109824762434445512[318] = 0;
   out_2109824762434445512[319] = 0;
   out_2109824762434445512[320] = 0;
   out_2109824762434445512[321] = 0;
   out_2109824762434445512[322] = 0;
   out_2109824762434445512[323] = 1;
}
void h_4(double *state, double *unused, double *out_2019194453316699174) {
   out_2019194453316699174[0] = state[6] + state[9];
   out_2019194453316699174[1] = state[7] + state[10];
   out_2019194453316699174[2] = state[8] + state[11];
}
void H_4(double *state, double *unused, double *out_8519561322297249884) {
   out_8519561322297249884[0] = 0;
   out_8519561322297249884[1] = 0;
   out_8519561322297249884[2] = 0;
   out_8519561322297249884[3] = 0;
   out_8519561322297249884[4] = 0;
   out_8519561322297249884[5] = 0;
   out_8519561322297249884[6] = 1;
   out_8519561322297249884[7] = 0;
   out_8519561322297249884[8] = 0;
   out_8519561322297249884[9] = 1;
   out_8519561322297249884[10] = 0;
   out_8519561322297249884[11] = 0;
   out_8519561322297249884[12] = 0;
   out_8519561322297249884[13] = 0;
   out_8519561322297249884[14] = 0;
   out_8519561322297249884[15] = 0;
   out_8519561322297249884[16] = 0;
   out_8519561322297249884[17] = 0;
   out_8519561322297249884[18] = 0;
   out_8519561322297249884[19] = 0;
   out_8519561322297249884[20] = 0;
   out_8519561322297249884[21] = 0;
   out_8519561322297249884[22] = 0;
   out_8519561322297249884[23] = 0;
   out_8519561322297249884[24] = 0;
   out_8519561322297249884[25] = 1;
   out_8519561322297249884[26] = 0;
   out_8519561322297249884[27] = 0;
   out_8519561322297249884[28] = 1;
   out_8519561322297249884[29] = 0;
   out_8519561322297249884[30] = 0;
   out_8519561322297249884[31] = 0;
   out_8519561322297249884[32] = 0;
   out_8519561322297249884[33] = 0;
   out_8519561322297249884[34] = 0;
   out_8519561322297249884[35] = 0;
   out_8519561322297249884[36] = 0;
   out_8519561322297249884[37] = 0;
   out_8519561322297249884[38] = 0;
   out_8519561322297249884[39] = 0;
   out_8519561322297249884[40] = 0;
   out_8519561322297249884[41] = 0;
   out_8519561322297249884[42] = 0;
   out_8519561322297249884[43] = 0;
   out_8519561322297249884[44] = 1;
   out_8519561322297249884[45] = 0;
   out_8519561322297249884[46] = 0;
   out_8519561322297249884[47] = 1;
   out_8519561322297249884[48] = 0;
   out_8519561322297249884[49] = 0;
   out_8519561322297249884[50] = 0;
   out_8519561322297249884[51] = 0;
   out_8519561322297249884[52] = 0;
   out_8519561322297249884[53] = 0;
}
void h_10(double *state, double *unused, double *out_1052275115107118389) {
   out_1052275115107118389[0] = 9.8100000000000005*sin(state[1]) - state[4]*state[8] + state[5]*state[7] + state[12] + state[15];
   out_1052275115107118389[1] = -9.8100000000000005*sin(state[0])*cos(state[1]) + state[3]*state[8] - state[5]*state[6] + state[13] + state[16];
   out_1052275115107118389[2] = -9.8100000000000005*cos(state[0])*cos(state[1]) - state[3]*state[7] + state[4]*state[6] + state[14] + state[17];
}
void H_10(double *state, double *unused, double *out_3917067234195066187) {
   out_3917067234195066187[0] = 0;
   out_3917067234195066187[1] = 9.8100000000000005*cos(state[1]);
   out_3917067234195066187[2] = 0;
   out_3917067234195066187[3] = 0;
   out_3917067234195066187[4] = -state[8];
   out_3917067234195066187[5] = state[7];
   out_3917067234195066187[6] = 0;
   out_3917067234195066187[7] = state[5];
   out_3917067234195066187[8] = -state[4];
   out_3917067234195066187[9] = 0;
   out_3917067234195066187[10] = 0;
   out_3917067234195066187[11] = 0;
   out_3917067234195066187[12] = 1;
   out_3917067234195066187[13] = 0;
   out_3917067234195066187[14] = 0;
   out_3917067234195066187[15] = 1;
   out_3917067234195066187[16] = 0;
   out_3917067234195066187[17] = 0;
   out_3917067234195066187[18] = -9.8100000000000005*cos(state[0])*cos(state[1]);
   out_3917067234195066187[19] = 9.8100000000000005*sin(state[0])*sin(state[1]);
   out_3917067234195066187[20] = 0;
   out_3917067234195066187[21] = state[8];
   out_3917067234195066187[22] = 0;
   out_3917067234195066187[23] = -state[6];
   out_3917067234195066187[24] = -state[5];
   out_3917067234195066187[25] = 0;
   out_3917067234195066187[26] = state[3];
   out_3917067234195066187[27] = 0;
   out_3917067234195066187[28] = 0;
   out_3917067234195066187[29] = 0;
   out_3917067234195066187[30] = 0;
   out_3917067234195066187[31] = 1;
   out_3917067234195066187[32] = 0;
   out_3917067234195066187[33] = 0;
   out_3917067234195066187[34] = 1;
   out_3917067234195066187[35] = 0;
   out_3917067234195066187[36] = 9.8100000000000005*sin(state[0])*cos(state[1]);
   out_3917067234195066187[37] = 9.8100000000000005*sin(state[1])*cos(state[0]);
   out_3917067234195066187[38] = 0;
   out_3917067234195066187[39] = -state[7];
   out_3917067234195066187[40] = state[6];
   out_3917067234195066187[41] = 0;
   out_3917067234195066187[42] = state[4];
   out_3917067234195066187[43] = -state[3];
   out_3917067234195066187[44] = 0;
   out_3917067234195066187[45] = 0;
   out_3917067234195066187[46] = 0;
   out_3917067234195066187[47] = 0;
   out_3917067234195066187[48] = 0;
   out_3917067234195066187[49] = 0;
   out_3917067234195066187[50] = 1;
   out_3917067234195066187[51] = 0;
   out_3917067234195066187[52] = 0;
   out_3917067234195066187[53] = 1;
}
void h_13(double *state, double *unused, double *out_3343725422707357389) {
   out_3343725422707357389[0] = state[3];
   out_3343725422707357389[1] = state[4];
   out_3343725422707357389[2] = state[5];
}
void H_13(double *state, double *unused, double *out_5307287496964917083) {
   out_5307287496964917083[0] = 0;
   out_5307287496964917083[1] = 0;
   out_5307287496964917083[2] = 0;
   out_5307287496964917083[3] = 1;
   out_5307287496964917083[4] = 0;
   out_5307287496964917083[5] = 0;
   out_5307287496964917083[6] = 0;
   out_5307287496964917083[7] = 0;
   out_5307287496964917083[8] = 0;
   out_5307287496964917083[9] = 0;
   out_5307287496964917083[10] = 0;
   out_5307287496964917083[11] = 0;
   out_5307287496964917083[12] = 0;
   out_5307287496964917083[13] = 0;
   out_5307287496964917083[14] = 0;
   out_5307287496964917083[15] = 0;
   out_5307287496964917083[16] = 0;
   out_5307287496964917083[17] = 0;
   out_5307287496964917083[18] = 0;
   out_5307287496964917083[19] = 0;
   out_5307287496964917083[20] = 0;
   out_5307287496964917083[21] = 0;
   out_5307287496964917083[22] = 1;
   out_5307287496964917083[23] = 0;
   out_5307287496964917083[24] = 0;
   out_5307287496964917083[25] = 0;
   out_5307287496964917083[26] = 0;
   out_5307287496964917083[27] = 0;
   out_5307287496964917083[28] = 0;
   out_5307287496964917083[29] = 0;
   out_5307287496964917083[30] = 0;
   out_5307287496964917083[31] = 0;
   out_5307287496964917083[32] = 0;
   out_5307287496964917083[33] = 0;
   out_5307287496964917083[34] = 0;
   out_5307287496964917083[35] = 0;
   out_5307287496964917083[36] = 0;
   out_5307287496964917083[37] = 0;
   out_5307287496964917083[38] = 0;
   out_5307287496964917083[39] = 0;
   out_5307287496964917083[40] = 0;
   out_5307287496964917083[41] = 1;
   out_5307287496964917083[42] = 0;
   out_5307287496964917083[43] = 0;
   out_5307287496964917083[44] = 0;
   out_5307287496964917083[45] = 0;
   out_5307287496964917083[46] = 0;
   out_5307287496964917083[47] = 0;
   out_5307287496964917083[48] = 0;
   out_5307287496964917083[49] = 0;
   out_5307287496964917083[50] = 0;
   out_5307287496964917083[51] = 0;
   out_5307287496964917083[52] = 0;
   out_5307287496964917083[53] = 0;
}
void h_14(double *state, double *unused, double *out_8463049526762943715) {
   out_8463049526762943715[0] = state[6];
   out_8463049526762943715[1] = state[7];
   out_8463049526762943715[2] = state[8];
}
void H_14(double *state, double *unused, double *out_6844394319116929436) {
   out_6844394319116929436[0] = 0;
   out_6844394319116929436[1] = 0;
   out_6844394319116929436[2] = 0;
   out_6844394319116929436[3] = 0;
   out_6844394319116929436[4] = 0;
   out_6844394319116929436[5] = 0;
   out_6844394319116929436[6] = 1;
   out_6844394319116929436[7] = 0;
   out_6844394319116929436[8] = 0;
   out_6844394319116929436[9] = 0;
   out_6844394319116929436[10] = 0;
   out_6844394319116929436[11] = 0;
   out_6844394319116929436[12] = 0;
   out_6844394319116929436[13] = 0;
   out_6844394319116929436[14] = 0;
   out_6844394319116929436[15] = 0;
   out_6844394319116929436[16] = 0;
   out_6844394319116929436[17] = 0;
   out_6844394319116929436[18] = 0;
   out_6844394319116929436[19] = 0;
   out_6844394319116929436[20] = 0;
   out_6844394319116929436[21] = 0;
   out_6844394319116929436[22] = 0;
   out_6844394319116929436[23] = 0;
   out_6844394319116929436[24] = 0;
   out_6844394319116929436[25] = 1;
   out_6844394319116929436[26] = 0;
   out_6844394319116929436[27] = 0;
   out_6844394319116929436[28] = 0;
   out_6844394319116929436[29] = 0;
   out_6844394319116929436[30] = 0;
   out_6844394319116929436[31] = 0;
   out_6844394319116929436[32] = 0;
   out_6844394319116929436[33] = 0;
   out_6844394319116929436[34] = 0;
   out_6844394319116929436[35] = 0;
   out_6844394319116929436[36] = 0;
   out_6844394319116929436[37] = 0;
   out_6844394319116929436[38] = 0;
   out_6844394319116929436[39] = 0;
   out_6844394319116929436[40] = 0;
   out_6844394319116929436[41] = 0;
   out_6844394319116929436[42] = 0;
   out_6844394319116929436[43] = 0;
   out_6844394319116929436[44] = 1;
   out_6844394319116929436[45] = 0;
   out_6844394319116929436[46] = 0;
   out_6844394319116929436[47] = 0;
   out_6844394319116929436[48] = 0;
   out_6844394319116929436[49] = 0;
   out_6844394319116929436[50] = 0;
   out_6844394319116929436[51] = 0;
   out_6844394319116929436[52] = 0;
   out_6844394319116929436[53] = 0;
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

void pose_update_4(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea) {
  update<3, 3, 0>(in_x, in_P, h_4, H_4, NULL, in_z, in_R, in_ea, MAHA_THRESH_4);
}
void pose_update_10(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea) {
  update<3, 3, 0>(in_x, in_P, h_10, H_10, NULL, in_z, in_R, in_ea, MAHA_THRESH_10);
}
void pose_update_13(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea) {
  update<3, 3, 0>(in_x, in_P, h_13, H_13, NULL, in_z, in_R, in_ea, MAHA_THRESH_13);
}
void pose_update_14(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea) {
  update<3, 3, 0>(in_x, in_P, h_14, H_14, NULL, in_z, in_R, in_ea, MAHA_THRESH_14);
}
void pose_err_fun(double *nom_x, double *delta_x, double *out_8333331524803850079) {
  err_fun(nom_x, delta_x, out_8333331524803850079);
}
void pose_inv_err_fun(double *nom_x, double *true_x, double *out_844418611292141183) {
  inv_err_fun(nom_x, true_x, out_844418611292141183);
}
void pose_H_mod_fun(double *state, double *out_6155375541568394160) {
  H_mod_fun(state, out_6155375541568394160);
}
void pose_f_fun(double *state, double dt, double *out_1658959730243699024) {
  f_fun(state,  dt, out_1658959730243699024);
}
void pose_F_fun(double *state, double dt, double *out_2109824762434445512) {
  F_fun(state,  dt, out_2109824762434445512);
}
void pose_h_4(double *state, double *unused, double *out_2019194453316699174) {
  h_4(state, unused, out_2019194453316699174);
}
void pose_H_4(double *state, double *unused, double *out_8519561322297249884) {
  H_4(state, unused, out_8519561322297249884);
}
void pose_h_10(double *state, double *unused, double *out_1052275115107118389) {
  h_10(state, unused, out_1052275115107118389);
}
void pose_H_10(double *state, double *unused, double *out_3917067234195066187) {
  H_10(state, unused, out_3917067234195066187);
}
void pose_h_13(double *state, double *unused, double *out_3343725422707357389) {
  h_13(state, unused, out_3343725422707357389);
}
void pose_H_13(double *state, double *unused, double *out_5307287496964917083) {
  H_13(state, unused, out_5307287496964917083);
}
void pose_h_14(double *state, double *unused, double *out_8463049526762943715) {
  h_14(state, unused, out_8463049526762943715);
}
void pose_H_14(double *state, double *unused, double *out_6844394319116929436) {
  H_14(state, unused, out_6844394319116929436);
}
void pose_predict(double *in_x, double *in_P, double *in_Q, double dt) {
  predict(in_x, in_P, in_Q, dt);
}
}

const EKF pose = {
  .name = "pose",
  .kinds = { 4, 10, 13, 14 },
  .feature_kinds = {  },
  .f_fun = pose_f_fun,
  .F_fun = pose_F_fun,
  .err_fun = pose_err_fun,
  .inv_err_fun = pose_inv_err_fun,
  .H_mod_fun = pose_H_mod_fun,
  .predict = pose_predict,
  .hs = {
    { 4, pose_h_4 },
    { 10, pose_h_10 },
    { 13, pose_h_13 },
    { 14, pose_h_14 },
  },
  .Hs = {
    { 4, pose_H_4 },
    { 10, pose_H_10 },
    { 13, pose_H_13 },
    { 14, pose_H_14 },
  },
  .updates = {
    { 4, pose_update_4 },
    { 10, pose_update_10 },
    { 13, pose_update_13 },
    { 14, pose_update_14 },
  },
  .Hes = {
  },
  .sets = {
  },
  .extra_routines = {
  },
};

ekf_lib_init(pose)
