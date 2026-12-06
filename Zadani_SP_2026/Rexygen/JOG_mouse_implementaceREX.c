/*
 * Academic License - for use in teaching, academic research, and meeting
 * course requirements at degree granting institutions only.  Not for
 * government, commercial, or other organizational use.
 * File: JOG_mouse_implementaceREX.c
 *
 * MATLAB Coder version            : 3.1
 * C/C++ source code generated on  : 26-Jun-2017 14:39:29
 */

/* Include Files */
#include "rt_nonfinite.h"
#include "JOG_mouse_implementaceREX.h"
#include "JOG_mouse_implementaceREX_data.h"

/* Function Declarations */
static double rt_atan2d_snf(double u0, double u1);

/* Function Definitions */

/*
 * Arguments    : double u0
 *                double u1
 * Return Type  : double
 */
static double rt_atan2d_snf(double u0, double u1)
{
  double y;
  int b_u0;
  int b_u1;
  if (rtIsNaN(u0) || rtIsNaN(u1)) {
    y = rtNaN;
  } else if (rtIsInf(u0) && rtIsInf(u1)) {
    if (u0 > 0.0) {
      b_u0 = 1;
    } else {
      b_u0 = -1;
    }

    if (u1 > 0.0) {
      b_u1 = 1;
    } else {
      b_u1 = -1;
    }

    y = atan2(b_u0, b_u1);
  } else if (u1 == 0.0) {
    if (u0 > 0.0) {
      y = RT_PI / 2.0;
    } else if (u0 < 0.0) {
      y = -(RT_PI / 2.0);
    } else {
      y = 0.0;
    }
  } else {
    y = atan2(u0, u1);
  }

  return y;
}

/*
 * T ... peridou tasku [s]
 *  JOG tool: dX = dX = [dO_ee;omega_ee] ... pozadovana rychlost koncoveho efektoru vzhledem k jeho aktualni poloze - vstup
 *  JOG world - fixed axes XYZ: dX = dX_eb = [dO_eb;omega_eb] ... pozadovana rychlost koncoveho efektoru vzhledem k Fb - vstup
 * Arguments    : double dX[6]
 *                const double X_eb_init[6]
 *                double T
 *                const char method[4]
 *                const double R[9]
 *                double genCoords_eb[12]
 * Return Type  : void
 */
void JOG_mouse_implementaceREX(double dX[6], const double X_eb_init[6], double T,
  const char method[4], const double R[9], double genCoords_eb[12])
{
  double b_dX;
  double scale;
  double absxk;
  double t;
  double c_dX;
  double d_dX;
  int k;
  boolean_T b_bool;
  int exitg1;
  static const char cv0[4] = { 't', 'o', 'o', 'l' };

  double R_eb_idx_0;
  double R_eb_idx_4;
  int c_bool;
  double R_eb_idx_8;
  double dO_eb[3];
  double R_eb_idx_3;
  double R_eb_idx_6;
  double R_eb_idx_1;
  double b_scale;
  double dQ_eb[4];
  double R_eb_idx_7;
  double R_eb_idx_2;
  double R_eb_idx_5;
  double b_absxk;
  double R_eb[3];
  double b_t;
  double omega_eb_idx_0;
  double omega_eb_idx_1;
  double omega_eb_idx_2;
  double dv2[4];
  double EA_eb[3];
  double omega_eb[3];
  double dEA_eb[3];

  /*  genCoords_eb = [X_eb;dX_eb], X_eb = [O_eb;EA_eb] ... poloha/rychlost koncoveho efektoru v s.s. Fb - vystup pro JOG, schema rotace v EA: ZYX ! */
  /*  X_eb_init = [O_eb_init;EA_eb_init] ... aktualni poloha koncoveho efektoru v s.s. Fb - init stav */
  /*  R ... kompenzace */
  /*  stav: dimenze O_eb_global[6x1], Q_eb_global[4x1] */
  /*  kompenzace dX */
  b_dX = dX[0];
  scale = dX[0];
  absxk = dX[1];
  t = dX[3];
  c_dX = dX[3];
  d_dX = dX[4];
  dX[0] = (R[0] * dX[0] + R[3] * dX[1]) + R[6] * dX[2];
  dX[1] = (R[1] * b_dX + R[4] * dX[1]) + R[7] * dX[2];
  dX[2] = (R[2] * scale + R[5] * absxk) + R[8] * dX[2];
  dX[3] = (R[0] * dX[3] + R[3] * dX[4]) + R[6] * dX[5];
  dX[4] = (R[1] * t + R[4] * dX[4]) + R[7] * dX[5];
  dX[5] = (R[2] * c_dX + R[5] * d_dX) + R[8] * dX[5];
  b_dX = 0.0;
  scale = 2.2250738585072014E-308;
  for (k = 0; k < 6; k++) {
    absxk = fabs(dX[k]);
    if (absxk > scale) {
      t = scale / absxk;
      b_dX = 1.0 + b_dX * t * t;
      scale = absxk;
    } else {
      t = absxk / scale;
      b_dX += t * t;
    }
  }

  b_dX = scale * sqrt(b_dX);
  if (b_dX < 1.0E-8) {
    /*  pokud neni JOGovaci rychlost - drz (soucasny) init stav (aktualni poloha robotu) */
    /*  init */
    for (k = 0; k < 6; k++) {
      genCoords_eb[k] = X_eb_init[k];
      genCoords_eb[6 + k] = 0.0;
    }

    for (k = 0; k < 3; k++) {
      O_eb_global[k] = X_eb_init[k];
    }

    R_eb_idx_0 = cos(X_eb_init[3]) * cos(X_eb_init[4]);
    R_eb_idx_4 = cos(X_eb_init[3]) * cos(X_eb_init[5]) + sin(X_eb_init[3]) * sin
      (X_eb_init[4]) * sin(X_eb_init[5]);
    R_eb_idx_8 = cos(X_eb_init[4]) * cos(X_eb_init[5]);
    scale = cos(X_eb_init[4]) * sin(X_eb_init[5]) - (-cos(X_eb_init[3]) * sin
      (X_eb_init[5]) + sin(X_eb_init[3]) * sin(X_eb_init[4]) * cos(X_eb_init[5]));
    absxk = (sin(X_eb_init[3]) * sin(X_eb_init[5]) + cos(X_eb_init[3]) * sin
             (X_eb_init[4]) * cos(X_eb_init[5])) - (-sin(X_eb_init[4]));
    t = sin(X_eb_init[3]) * cos(X_eb_init[4]) - (-sin(X_eb_init[3]) * cos
      (X_eb_init[5]) + cos(X_eb_init[3]) * sin(X_eb_init[4]) * sin(X_eb_init[5]));
    Q_eb_global[0] = 0.5 * sqrt(((R_eb_idx_0 + R_eb_idx_4) + R_eb_idx_8) + 1.0);
    if (scale < 0.0) {
      b_scale = -1.0;
    } else if (scale > 0.0) {
      b_scale = 1.0;
    } else if (scale == 0.0) {
      b_scale = 0.0;
    } else {
      b_scale = scale;
    }

    Q_eb_global[1] = b_scale * 0.5 * sqrt(((R_eb_idx_0 - R_eb_idx_4) -
      R_eb_idx_8) + 1.0);
    if (absxk < 0.0) {
      b_absxk = -1.0;
    } else if (absxk > 0.0) {
      b_absxk = 1.0;
    } else if (absxk == 0.0) {
      b_absxk = 0.0;
    } else {
      b_absxk = absxk;
    }

    Q_eb_global[2] = b_absxk * 0.5 * sqrt(((R_eb_idx_4 - R_eb_idx_8) -
      R_eb_idx_0) + 1.0);
    if (t < 0.0) {
      b_t = -1.0;
    } else if (t > 0.0) {
      b_t = 1.0;
    } else if (t == 0.0) {
      b_t = 0.0;
    } else {
      b_t = t;
    }

    Q_eb_global[3] = b_t * 0.5 * sqrt(((R_eb_idx_8 - R_eb_idx_0) - R_eb_idx_4) +
      1.0);
  } else {
    b_bool = false;
    k = 0;
    do {
      exitg1 = 0;
      if (k + 1 < 5) {
        if (method[k] != cv0[k]) {
          exitg1 = 1;
        } else {
          k++;
        }
      } else {
        b_bool = true;
        exitg1 = 1;
      }
    } while (exitg1 == 0);

    if (b_bool) {
      c_bool = 0;
    } else {
      c_bool = -1;
    }

    switch (c_bool) {
     case 0:
      R_eb_idx_0 = (2.0 * (Q_eb_global[0] * Q_eb_global[0]) + 2.0 *
                    (Q_eb_global[1] * Q_eb_global[1])) - 1.0;
      R_eb_idx_3 = 2.0 * Q_eb_global[1] * Q_eb_global[2] - 2.0 * Q_eb_global[0] *
        Q_eb_global[3];
      R_eb_idx_6 = 2.0 * Q_eb_global[1] * Q_eb_global[3] + 2.0 * Q_eb_global[0] *
        Q_eb_global[2];
      R_eb_idx_1 = 2.0 * Q_eb_global[1] * Q_eb_global[2] + 2.0 * Q_eb_global[0] *
        Q_eb_global[3];
      R_eb_idx_4 = (2.0 * (Q_eb_global[0] * Q_eb_global[0]) + 2.0 *
                    (Q_eb_global[2] * Q_eb_global[2])) - 1.0;
      R_eb_idx_7 = 2.0 * Q_eb_global[2] * Q_eb_global[3] - 2.0 * Q_eb_global[0] *
        Q_eb_global[1];
      R_eb_idx_2 = 2.0 * Q_eb_global[1] * Q_eb_global[3] - 2.0 * Q_eb_global[0] *
        Q_eb_global[2];
      R_eb_idx_5 = 2.0 * Q_eb_global[2] * Q_eb_global[3] + 2.0 * Q_eb_global[0] *
        Q_eb_global[1];
      R_eb_idx_8 = (2.0 * (Q_eb_global[0] * Q_eb_global[0]) + 2.0 *
                    (Q_eb_global[3] * Q_eb_global[3])) - 1.0;
      R_eb[0] = (R_eb_idx_0 * dX[0] + R_eb_idx_3 * dX[1]) + R_eb_idx_6 * dX[2];
      R_eb[1] = (R_eb_idx_1 * dX[0] + R_eb_idx_4 * dX[1]) + R_eb_idx_7 * dX[2];
      R_eb[2] = (R_eb_idx_2 * dX[0] + R_eb_idx_5 * dX[1]) + R_eb_idx_8 * dX[2];
      for (k = 0; k < 3; k++) {
        dO_eb[k] = R_eb[k];
      }

      omega_eb_idx_0 = (R_eb_idx_0 * dX[3] + R_eb_idx_3 * dX[4]) + R_eb_idx_6 *
        dX[5];
      omega_eb_idx_1 = (R_eb_idx_1 * dX[3] + R_eb_idx_4 * dX[4]) + R_eb_idx_7 *
        dX[5];
      omega_eb_idx_2 = (R_eb_idx_2 * dX[3] + R_eb_idx_5 * dX[4]) + R_eb_idx_8 *
        dX[5];
      dv2[0] = (-0.5 * Q_eb_global[1] * omega_eb_idx_0 - 0.5 * Q_eb_global[2] *
                omega_eb_idx_1) - 0.5 * Q_eb_global[3] * omega_eb_idx_2;
      dv2[1] = (0.5 * Q_eb_global[0] * omega_eb_idx_0 + 0.5 * Q_eb_global[3] *
                omega_eb_idx_1) - 0.5 * Q_eb_global[2] * omega_eb_idx_2;
      dv2[2] = (-0.5 * Q_eb_global[3] * omega_eb_idx_0 + 0.5 * Q_eb_global[0] *
                omega_eb_idx_1) + 0.5 * Q_eb_global[1] * omega_eb_idx_2;
      dv2[3] = (0.5 * Q_eb_global[2] * omega_eb_idx_0 - 0.5 * Q_eb_global[1] *
                omega_eb_idx_1) + 0.5 * Q_eb_global[0] * omega_eb_idx_2;
      for (k = 0; k < 4; k++) {
        dQ_eb[k] = dv2[k];
      }
      break;

     default:
      /* 'world' */
      for (k = 0; k < 3; k++) {
        dO_eb[k] = dX[k];
      }

      dQ_eb[0] = (-0.5 * Q_eb_global[1] * dX[3] - 0.5 * Q_eb_global[2] * dX[4])
        - 0.5 * Q_eb_global[3] * dX[5];
      dQ_eb[1] = (0.5 * Q_eb_global[0] * dX[3] + 0.5 * Q_eb_global[3] * dX[4]) -
        0.5 * Q_eb_global[2] * dX[5];
      dQ_eb[2] = (-0.5 * Q_eb_global[3] * dX[3] + 0.5 * Q_eb_global[0] * dX[4])
        + 0.5 * Q_eb_global[1] * dX[5];
      dQ_eb[3] = (0.5 * Q_eb_global[2] * dX[3] - 0.5 * Q_eb_global[1] * dX[4]) +
        0.5 * Q_eb_global[0] * dX[5];
      break;
    }

    /*  Newtonova metoda (stavova rovnice) */
    for (k = 0; k < 3; k++) {
      O_eb_global[k] += T * dO_eb[k];
    }

    b_dX = 0.0;
    scale = 2.2250738585072014E-308;
    for (k = 0; k < 4; k++) {
      Q_eb_global[k] += T * dQ_eb[k];
      absxk = fabs(Q_eb_global[k]);
      if (absxk > scale) {
        t = scale / absxk;
        b_dX = 1.0 + b_dX * t * t;
        scale = absxk;
      } else {
        t = absxk / scale;
        b_dX += t * t;
      }
    }

    b_dX = scale * sqrt(b_dX);
    for (k = 0; k < 4; k++) {
      Q_eb_global[k] /= b_dX;
    }

    /*  normovani */
    /*  vystupni rovnice */
    R_eb_idx_3 = 2.0 * Q_eb_global[1] * Q_eb_global[2] - 2.0 * Q_eb_global[0] *
      Q_eb_global[3];
    R_eb_idx_6 = 2.0 * Q_eb_global[1] * Q_eb_global[3] + 2.0 * Q_eb_global[0] *
      Q_eb_global[2];
    R_eb_idx_2 = 2.0 * Q_eb_global[1] * Q_eb_global[3] - 2.0 * Q_eb_global[0] *
      Q_eb_global[2];
    R_eb_idx_5 = 2.0 * Q_eb_global[2] * Q_eb_global[3] + 2.0 * Q_eb_global[0] *
      Q_eb_global[1];
    R_eb_idx_8 = (2.0 * (Q_eb_global[0] * Q_eb_global[0]) + 2.0 * (Q_eb_global[3]
      * Q_eb_global[3])) - 1.0;
    omega_eb_idx_0 = ((-2.0 * Q_eb_global[1] * dQ_eb[0] + 2.0 * Q_eb_global[0] *
                       dQ_eb[1]) - 2.0 * Q_eb_global[3] * dQ_eb[2]) + 2.0 *
      Q_eb_global[2] * dQ_eb[3];
    omega_eb_idx_1 = ((-2.0 * Q_eb_global[2] * dQ_eb[0] + 2.0 * Q_eb_global[3] *
                       dQ_eb[1]) + 2.0 * Q_eb_global[0] * dQ_eb[2]) - 2.0 *
      Q_eb_global[1] * dQ_eb[3];
    omega_eb_idx_2 = ((-2.0 * Q_eb_global[3] * dQ_eb[0] - 2.0 * Q_eb_global[2] *
                       dQ_eb[1]) + 2.0 * Q_eb_global[1] * dQ_eb[2]) + 2.0 *
      Q_eb_global[0] * dQ_eb[3];
    if (fabs(R_eb_idx_2 + 1.0) < 1.0E-5) {
      /*  singularita */
      EA_eb[0] = -rt_atan2d_snf(R_eb_idx_3, R_eb_idx_6);
      EA_eb[1] = 1.5707963267948966;
      EA_eb[2] = 0.0;
    } else if (fabs(R_eb_idx_2 - 1.0) < 1.0E-5) {
      /*  pravdepodobne nikdy nenastane - prevod Quaternion -> matice rotace to zajisti... */
      EA_eb[0] = rt_atan2d_snf(-R_eb_idx_3, -R_eb_idx_6);
      EA_eb[1] = -1.5707963267948966;
      EA_eb[2] = 0.0;
    } else {
      /*  sol = -1 ... beta = [pi/2;3/2pi], sol = 1 ... beta = [-pi/2;pi/2]  */
      EA_eb[0] = rt_atan2d_snf(2.0 * Q_eb_global[1] * Q_eb_global[2] + 2.0 *
        Q_eb_global[0] * Q_eb_global[3], (2.0 * (Q_eb_global[0] * Q_eb_global[0])
        + 2.0 * (Q_eb_global[1] * Q_eb_global[1])) - 1.0);
      EA_eb[1] = rt_atan2d_snf(-R_eb_idx_2, sqrt(R_eb_idx_5 * R_eb_idx_5 +
        R_eb_idx_8 * R_eb_idx_8));
      EA_eb[2] = rt_atan2d_snf(R_eb_idx_5, R_eb_idx_8);
    }

    if (fabs(R_eb_idx_2 + 1.0) < 1.0E-5) {
      /*  singularita */
      omega_eb[0] = omega_eb_idx_2 / 2.0;
      omega_eb[1] = -sin(EA_eb[0]) * omega_eb_idx_0 + cos(EA_eb[0]) *
        omega_eb_idx_1;
      omega_eb[2] = -omega_eb_idx_2 / 2.0;
      for (k = 0; k < 3; k++) {
        dEA_eb[k] = omega_eb[k];
      }
    } else if (fabs(R_eb_idx_2 - 1.0) < 1.0E-5) {
      omega_eb[0] = omega_eb_idx_2 / 2.0;
      omega_eb[1] = -sin(EA_eb[0]) * omega_eb_idx_0 + cos(EA_eb[0]) *
        omega_eb_idx_1;
      omega_eb[2] = omega_eb_idx_2 / 2.0;
      for (k = 0; k < 3; k++) {
        dEA_eb[k] = omega_eb[k];
      }
    } else {
      omega_eb[0] = ((cos(EA_eb[0]) * sin(EA_eb[1]) * omega_eb_idx_0 + sin
                      (EA_eb[0]) * sin(EA_eb[1]) * omega_eb_idx_1) +
                     omega_eb_idx_2 * cos(EA_eb[1])) / cos(EA_eb[1]);
      omega_eb[1] = -sin(EA_eb[0]) * omega_eb_idx_0 + cos(EA_eb[0]) *
        omega_eb_idx_1;
      omega_eb[2] = (cos(EA_eb[0]) * omega_eb_idx_0 + sin(EA_eb[0]) *
                     omega_eb_idx_1) / cos(EA_eb[1]);
      for (k = 0; k < 3; k++) {
        dEA_eb[k] = omega_eb[k];
      }
    }

    for (k = 0; k < 3; k++) {
      genCoords_eb[k] = O_eb_global[k];
      genCoords_eb[k + 3] = EA_eb[k];
      genCoords_eb[6 + k] = dO_eb[k];
      genCoords_eb[k + 9] = dEA_eb[k];
    }
  }
}

/*
 * File trailer for JOG_mouse_implementaceREX.c
 *
 * [EOF]
 */
