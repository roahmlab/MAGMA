/*
 * Academic License - for use in teaching, academic research, and meeting
 * course requirements at degree granting institutions only.  Not for
 * government, commercial, or other organizational use.
 *
 * d_jcalc.cpp
 *
 * Code generation for function 'd_jcalc'
 *
 */

/* Include files */
#include "mwmathutil.h"
#include "rt_nonfinite.h"
#include "getD_dot_crb_coder.h"
#include "d_jcalc.h"

/* Variable Definitions */
static emlrtRSInfo c_emlrtRSI = { 71,  /* lineNo */
  "d_jcalc",                           /* fcnName */
  "/home/cesarch/repos/AGHF/AGHF_pinnochio/differentiate/matlab/d_jcalc.m"/* pathName */
};

static emlrtMCInfo emlrtMCI = { 27,    /* lineNo */
  5,                                   /* colNo */
  "error",                             /* fName */
  "/home/cesarch/installs/matlab_2019a/installation/toolbox/eml/lib/matlab/lang/error.m"/* pName */
};

static emlrtRSInfo d_emlrtRSI = { 27,  /* lineNo */
  "error",                             /* fcnName */
  "/home/cesarch/installs/matlab_2019a/installation/toolbox/eml/lib/matlab/lang/error.m"/* pathName */
};

/* Function Declarations */
static void error(const emlrtStack *sp, const mxArray *b, const mxArray *c,
                  emlrtMCInfo *location);

/* Function Definitions */
static void error(const emlrtStack *sp, const mxArray *b, const mxArray *c,
                  emlrtMCInfo *location)
{
  const mxArray *pArrays[2];
  pArrays[0] = b;
  pArrays[1] = c;
  emlrtCallMATLABR2012b(sp, 0, NULL, 2, pArrays, "error", true, location);
}

void d_jcalc(const emlrtStack *sp, const emxArray_char_T *jtyp, real_T q, real_T
             Xj[36], real_T dXjdq[36], real_T ddXjddq[36], real_T S[6])
{
  boolean_T b_bool;
  int32_T kstr;
  int32_T exitg1;
  static const char_T cv0[2] = { 'R', 'x' };

  const mxArray *y;
  static const char_T cv1[2] = { 'R', 'y' };

  const mxArray *m0;
  static const int32_T iv1[2] = { 1, 28 };

  static const char_T varargin_1[28] = { 'u', 'n', 'r', 'e', 'c', 'o', 'g', 'n',
    'i', 's', 'e', 'd', ' ', 'j', 'o', 'i', 'n', 't', ' ', 'c', 'o', 'd', 'e',
    ' ', '\'', '%', 's', '\'' };

  const mxArray *b_y;
  real_T c_tmp;
  const mxArray *m1;
  real_T s_tmp;
  static const int8_T iv2[6] = { 1, 0, 0, 0, 0, 0 };

  static const int8_T iv3[6] = { 0, 1, 0, 0, 0, 0 };

  static const int8_T iv4[6] = { 0, 0, 1, 0, 0, 0 };

  static const char_T varargin_3_f2[2] = { 'R', 'z' };

  static const char_T cv2[3] = { '-', 'R', 'x' };

  static const char_T cv3[3] = { '-', 'R', 'y' };

  static const char_T varargin_6_f1[2] = { '-', 'R' };

  static const char_T varargin_6_f2[3] = { '-', 'R', 'z' };

  static const char_T cv4[2] = { 'P', 'x' };

  static const char_T cv5[2] = { 'P', 'y' };

  static const int8_T iv5[36] = { 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, -1, 0, 0, 0,
    0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0 };

  static const int8_T iv6[36] = { 0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    -1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0 };

  static const int8_T iv7[36] = { 0, 0, 0, 0, -1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0 };

  static const int8_T iv8[6] = { 0, 0, 0, 1, 0, 0 };

  static const int8_T iv9[6] = { 0, 0, 0, 0, 1, 0 };

  static const int8_T iv10[6] = { 0, 0, 0, 0, 0, 1 };

  static const char_T varargin_9_f2[2] = { 'P', 'z' };

  int32_T Xj_tmp;
  static const int8_T iv11[6] = { 0, 0, 0, 1, 0, 0 };

  int32_T b_Xj_tmp;
  static const int8_T iv12[6] = { 1, 0, 0, 0, 0, 0 };

  static const int8_T iv13[6] = { 0, 0, 0, 0, 1, 0 };

  static const int8_T iv14[6] = { 0, 0, 0, 0, 0, 1 };

  static const int8_T iv15[6] = { -1, 0, 0, 0, 0, 0 };

  static const int8_T iv16[6] = { 0, 1, 0, 0, 0, 0 };

  static const int8_T iv17[6] = { 0, 0, 1, 0, 0, 0 };

  static const int8_T iv18[6] = { 0, -1, 0, 0, 0, 0 };

  static const int8_T iv19[6] = { 0, 0, -1, 0, 0, 0 };

  emlrtStack st;
  emlrtStack b_st;
  st.prev = sp;
  st.tls = sp->tls;
  b_st.prev = &st;
  b_st.tls = st.tls;

  /*  jcalc  joint transform and motion subspace matrices. */
  /*  [Xj,S]=jcalc(type,q)  returns the joint transform and motion subspace */
  /*  matrices for a joint of the given type.  jtyp can be either a string or a */
  /*  structure containing a string-valued field called 'code'.  Either way, */
  /*  the string contains the joint type code.  For joints that take */
  /*  parameters (e.g. helical), jtyp must be a structure, and it must contain */
  /*  a field called 'pars', which in turn is a structure containing one or */
  /*  more parameters.  (For a helical joint, pars contains a parameter called */
  /*  'pitch'.)  q is the joint's position variable. */
  b_bool = false;
  if (jtyp->size[1] == 2) {
    kstr = 0;
    do {
      exitg1 = 0;
      if (kstr < 2) {
        if (jtyp->data[kstr] != cv0[kstr]) {
          exitg1 = 1;
        } else {
          kstr++;
        }
      } else {
        b_bool = true;
        exitg1 = 1;
      }
    } while (exitg1 == 0);
  }

  if (b_bool) {
    kstr = 0;
  } else {
    b_bool = false;
    if (jtyp->size[1] == 2) {
      kstr = 0;
      do {
        exitg1 = 0;
        if (kstr < 2) {
          if (jtyp->data[kstr] != cv1[kstr]) {
            exitg1 = 1;
          } else {
            kstr++;
          }
        } else {
          b_bool = true;
          exitg1 = 1;
        }
      } while (exitg1 == 0);
    }

    if (b_bool) {
      kstr = 1;
    } else {
      b_bool = false;
      if ((jtyp->size[1] == 1) && (!(jtyp->data[0] != 'R'))) {
        b_bool = true;
      }

      if (b_bool) {
        kstr = 2;
      } else {
        b_bool = false;
        if (jtyp->size[1] == 2) {
          kstr = 0;
          do {
            exitg1 = 0;
            if (kstr < 2) {
              if (jtyp->data[kstr] != varargin_3_f2[kstr]) {
                exitg1 = 1;
              } else {
                kstr++;
              }
            } else {
              b_bool = true;
              exitg1 = 1;
            }
          } while (exitg1 == 0);
        }

        if (b_bool) {
          kstr = 2;
        } else {
          b_bool = false;
          if (jtyp->size[1] == 3) {
            kstr = 0;
            do {
              exitg1 = 0;
              if (kstr < 3) {
                if (jtyp->data[kstr] != cv2[kstr]) {
                  exitg1 = 1;
                } else {
                  kstr++;
                }
              } else {
                b_bool = true;
                exitg1 = 1;
              }
            } while (exitg1 == 0);
          }

          if (b_bool) {
            kstr = 3;
          } else {
            b_bool = false;
            if (jtyp->size[1] == 3) {
              kstr = 0;
              do {
                exitg1 = 0;
                if (kstr < 3) {
                  if (jtyp->data[kstr] != cv3[kstr]) {
                    exitg1 = 1;
                  } else {
                    kstr++;
                  }
                } else {
                  b_bool = true;
                  exitg1 = 1;
                }
              } while (exitg1 == 0);
            }

            if (b_bool) {
              kstr = 4;
            } else {
              b_bool = false;
              if (jtyp->size[1] == 2) {
                kstr = 0;
                do {
                  exitg1 = 0;
                  if (kstr < 2) {
                    if (jtyp->data[kstr] != varargin_6_f1[kstr]) {
                      exitg1 = 1;
                    } else {
                      kstr++;
                    }
                  } else {
                    b_bool = true;
                    exitg1 = 1;
                  }
                } while (exitg1 == 0);
              }

              if (b_bool) {
                kstr = 5;
              } else {
                b_bool = false;
                if (jtyp->size[1] == 3) {
                  kstr = 0;
                  do {
                    exitg1 = 0;
                    if (kstr < 3) {
                      if (jtyp->data[kstr] != varargin_6_f2[kstr]) {
                        exitg1 = 1;
                      } else {
                        kstr++;
                      }
                    } else {
                      b_bool = true;
                      exitg1 = 1;
                    }
                  } while (exitg1 == 0);
                }

                if (b_bool) {
                  kstr = 5;
                } else {
                  b_bool = false;
                  if (jtyp->size[1] == 2) {
                    kstr = 0;
                    do {
                      exitg1 = 0;
                      if (kstr < 2) {
                        if (jtyp->data[kstr] != cv4[kstr]) {
                          exitg1 = 1;
                        } else {
                          kstr++;
                        }
                      } else {
                        b_bool = true;
                        exitg1 = 1;
                      }
                    } while (exitg1 == 0);
                  }

                  if (b_bool) {
                    kstr = 6;
                  } else {
                    b_bool = false;
                    if (jtyp->size[1] == 2) {
                      kstr = 0;
                      do {
                        exitg1 = 0;
                        if (kstr < 2) {
                          if (jtyp->data[kstr] != cv5[kstr]) {
                            exitg1 = 1;
                          } else {
                            kstr++;
                          }
                        } else {
                          b_bool = true;
                          exitg1 = 1;
                        }
                      } while (exitg1 == 0);
                    }

                    if (b_bool) {
                      kstr = 7;
                    } else {
                      b_bool = false;
                      if ((jtyp->size[1] == 1) && (!(jtyp->data[0] != 'P'))) {
                        b_bool = true;
                      }

                      if (b_bool) {
                        kstr = 8;
                      } else {
                        b_bool = false;
                        if (jtyp->size[1] == 2) {
                          kstr = 0;
                          do {
                            exitg1 = 0;
                            if (kstr < 2) {
                              if (jtyp->data[kstr] != varargin_9_f2[kstr]) {
                                exitg1 = 1;
                              } else {
                                kstr++;
                              }
                            } else {
                              b_bool = true;
                              exitg1 = 1;
                            }
                          } while (exitg1 == 0);
                        }

                        if (b_bool) {
                          kstr = 8;
                        } else {
                          kstr = -1;
                        }
                      }
                    }
                  }
                }
              }
            }
          }
        }
      }
    }
  }

  switch (kstr) {
   case 0:
    /*  revolute X axis */
    /*  rotx  spatial coordinate transform (X-axis rotation). */
    /*  rotx(theta)  calculates the coordinate transform matrix from A to B */
    /*  coordinates for spatial motion vectors, where coordinate frame B is */
    /*  rotated by an angle theta (radians) relative to frame A about their */
    /*  common X axis. */
    c_tmp = muDoubleScalarCos(q);
    s_tmp = muDoubleScalarSin(q);
    Xj[1] = 0.0;
    Xj[7] = c_tmp;
    Xj[13] = s_tmp;
    Xj[19] = 0.0;
    Xj[25] = 0.0;
    Xj[31] = 0.0;
    Xj[2] = 0.0;
    Xj[8] = -s_tmp;
    Xj[14] = c_tmp;
    Xj[20] = 0.0;
    Xj[26] = 0.0;
    Xj[32] = 0.0;
    Xj[4] = 0.0;
    Xj[10] = 0.0;
    Xj[16] = 0.0;
    Xj[22] = 0.0;
    Xj[28] = c_tmp;
    Xj[34] = s_tmp;
    Xj[5] = 0.0;
    Xj[11] = 0.0;
    Xj[17] = 0.0;
    Xj[23] = 0.0;
    Xj[29] = -s_tmp;
    Xj[35] = c_tmp;

    /*  rotx  spatial coordinate transform (X-axis rotation). */
    /*  rotx(theta)  calculates the coordinate transform matrix from A to B */
    /*  coordinates for spatial motion vectors, where coordinate frame B is */
    /*  rotated by an angle theta (radians) relative to frame A about their */
    /*  common X axis. */
    /*  X = [ 1  0  0  0  0  0 ; */
    /*        0  c  s  0  0  0 ; */
    /*        0 -s  c  0  0  0 ; */
    /*        0  0  0  1  0  0 ; */
    /*        0  0  0  0  c  s ; */
    /*        0  0  0  0 -s  c */
    /*      ]; */
    dXjdq[1] = 0.0;
    dXjdq[7] = -s_tmp;
    dXjdq[13] = c_tmp;
    dXjdq[19] = 0.0;
    dXjdq[25] = 0.0;
    dXjdq[31] = 0.0;
    dXjdq[2] = 0.0;
    dXjdq[8] = -c_tmp;
    dXjdq[14] = -s_tmp;
    dXjdq[20] = 0.0;
    dXjdq[26] = 0.0;
    dXjdq[32] = 0.0;
    dXjdq[4] = 0.0;
    dXjdq[10] = 0.0;
    dXjdq[16] = 0.0;
    dXjdq[22] = 0.0;
    dXjdq[28] = -s_tmp;
    dXjdq[34] = c_tmp;
    dXjdq[5] = 0.0;
    dXjdq[11] = 0.0;
    dXjdq[17] = 0.0;
    dXjdq[23] = 0.0;
    dXjdq[29] = -c_tmp;
    dXjdq[35] = -s_tmp;

    /*  rotx  spatial coordinate transform (X-axis rotation). */
    /*  rotx(theta)  calculates the coordinate transform matrix from A to B */
    /*  coordinates for spatial motion vectors, where coordinate frame B is */
    /*  rotated by an angle theta (radians) relative to frame A about their */
    /*  common X axis. */
    /*  X = [ 1  0  0  0  0  0 ; */
    /*        0  c  s  0  0  0 ; */
    /*        0 -s  c  0  0  0 ; */
    /*        0  0  0  1  0  0 ; */
    /*        0  0  0  0  c  s ; */
    /*        0  0  0  0 -s  c */
    /*      ]; */
    ddXjddq[1] = 0.0;
    ddXjddq[7] = -c_tmp;
    ddXjddq[13] = -s_tmp;
    ddXjddq[19] = 0.0;
    ddXjddq[25] = 0.0;
    ddXjddq[31] = 0.0;
    ddXjddq[2] = 0.0;
    ddXjddq[8] = s_tmp;
    ddXjddq[14] = -c_tmp;
    ddXjddq[20] = 0.0;
    ddXjddq[26] = 0.0;
    ddXjddq[32] = 0.0;
    ddXjddq[4] = 0.0;
    ddXjddq[10] = 0.0;
    ddXjddq[16] = 0.0;
    ddXjddq[22] = 0.0;
    ddXjddq[28] = -c_tmp;
    ddXjddq[34] = -s_tmp;
    ddXjddq[5] = 0.0;
    ddXjddq[11] = 0.0;
    ddXjddq[17] = 0.0;
    ddXjddq[23] = 0.0;
    ddXjddq[29] = s_tmp;
    ddXjddq[35] = -c_tmp;
    for (kstr = 0; kstr < 6; kstr++) {
      Xj[6 * kstr] = iv2[kstr];
      Xj_tmp = 3 + 6 * kstr;
      Xj[Xj_tmp] = iv11[kstr];
      dXjdq[6 * kstr] = 0.0;
      dXjdq[Xj_tmp] = 0.0;
      ddXjddq[6 * kstr] = 0.0;
      ddXjddq[Xj_tmp] = 0.0;
      S[kstr] = iv12[kstr];
    }
    break;

   case 1:
    /*  revolute Y axis */
    /*  roty  spatial coordinate transform (Y-axis rotation). */
    /*  roty(theta)  calculates the coordinate transform matrix from A to B */
    /*  coordinates for spatial motion vectors, where coordinate frame B is */
    /*  rotated by an angle theta (radians) relative to frame A about their */
    /*  common Y axis. */
    c_tmp = muDoubleScalarCos(q);
    s_tmp = muDoubleScalarSin(q);
    Xj[0] = c_tmp;
    Xj[6] = 0.0;
    Xj[12] = -s_tmp;
    Xj[18] = 0.0;
    Xj[24] = 0.0;
    Xj[30] = 0.0;
    Xj[2] = s_tmp;
    Xj[8] = 0.0;
    Xj[14] = c_tmp;
    Xj[20] = 0.0;
    Xj[26] = 0.0;
    Xj[32] = 0.0;
    Xj[3] = 0.0;
    Xj[9] = 0.0;
    Xj[15] = 0.0;
    Xj[21] = c_tmp;
    Xj[27] = 0.0;
    Xj[33] = -s_tmp;
    Xj[5] = 0.0;
    Xj[11] = 0.0;
    Xj[17] = 0.0;
    Xj[23] = s_tmp;
    Xj[29] = 0.0;
    Xj[35] = c_tmp;

    /*  roty  spatial coordinate transform (Y-axis rotation). */
    /*  roty(theta)  calculates the coordinate transform matrix from A to B */
    /*  coordinates for spatial motion vectors, where coordinate frame B is */
    /*  rotated by an angle theta (radians) relative to frame A about their */
    /*  common Y axis. */
    c_tmp = muDoubleScalarCos(q);
    s_tmp = muDoubleScalarSin(q);

    /*  X = [ c  0 -s  0  0  0 ; */
    /*        0  1  0  0  0  0 ; */
    /*        s  0  c  0  0  0 ; */
    /*        0  0  0  c  0 -s ; */
    /*        0  0  0  0  1  0 ; */
    /*        0  0  0  s  0  c */
    /*      ]; */
    dXjdq[0] = -s_tmp;
    dXjdq[6] = 0.0;
    dXjdq[12] = -c_tmp;
    dXjdq[18] = 0.0;
    dXjdq[24] = 0.0;
    dXjdq[30] = 0.0;
    dXjdq[2] = c_tmp;
    dXjdq[8] = 0.0;
    dXjdq[14] = -s_tmp;
    dXjdq[20] = 0.0;
    dXjdq[26] = 0.0;
    dXjdq[32] = 0.0;
    dXjdq[3] = 0.0;
    dXjdq[9] = 0.0;
    dXjdq[15] = 0.0;
    dXjdq[21] = -s_tmp;
    dXjdq[27] = 0.0;
    dXjdq[33] = -c_tmp;
    dXjdq[5] = 0.0;
    dXjdq[11] = 0.0;
    dXjdq[17] = 0.0;
    dXjdq[23] = c_tmp;
    dXjdq[29] = 0.0;
    dXjdq[35] = -s_tmp;

    /*  roty  spatial coordinate transform (Y-axis rotation). */
    /*  roty(theta)  calculates the coordinate transform matrix from A to B */
    /*  coordinates for spatial motion vectors, where coordinate frame B is */
    /*  rotated by an angle theta (radians) relative to frame A about their */
    /*  common Y axis. */
    c_tmp = muDoubleScalarCos(q);
    s_tmp = muDoubleScalarSin(q);

    /*  X = [ c  0 -s  0  0  0 ; */
    /*        0  1  0  0  0  0 ; */
    /*        s  0  c  0  0  0 ; */
    /*        0  0  0  c  0 -s ; */
    /*        0  0  0  0  1  0 ; */
    /*        0  0  0  s  0  c */
    /*      ]; */
    ddXjddq[0] = -c_tmp;
    ddXjddq[6] = 0.0;
    ddXjddq[12] = s_tmp;
    ddXjddq[18] = 0.0;
    ddXjddq[24] = 0.0;
    ddXjddq[30] = 0.0;
    ddXjddq[2] = -s_tmp;
    ddXjddq[8] = 0.0;
    ddXjddq[14] = -c_tmp;
    ddXjddq[20] = 0.0;
    ddXjddq[26] = 0.0;
    ddXjddq[32] = 0.0;
    ddXjddq[3] = 0.0;
    ddXjddq[9] = 0.0;
    ddXjddq[15] = 0.0;
    ddXjddq[21] = -c_tmp;
    ddXjddq[27] = 0.0;
    ddXjddq[33] = s_tmp;
    ddXjddq[5] = 0.0;
    ddXjddq[11] = 0.0;
    ddXjddq[17] = 0.0;
    ddXjddq[23] = -s_tmp;
    ddXjddq[29] = 0.0;
    ddXjddq[35] = -c_tmp;
    for (kstr = 0; kstr < 6; kstr++) {
      Xj_tmp = 1 + 6 * kstr;
      Xj[Xj_tmp] = iv3[kstr];
      b_Xj_tmp = 4 + 6 * kstr;
      Xj[b_Xj_tmp] = iv13[kstr];
      dXjdq[Xj_tmp] = 0.0;
      dXjdq[b_Xj_tmp] = 0.0;
      ddXjddq[Xj_tmp] = 0.0;
      ddXjddq[b_Xj_tmp] = 0.0;
      S[kstr] = iv16[kstr];
    }
    break;

   case 2:
    /*  revolute Z axis */
    /*  rotz  spatial coordinate transform (Z-axis rotation). */
    /*  rotz(theta)  calculates the coordinate transform matrix from A to B */
    /*  coordinates for spatial motion vectors, where coordinate frame B is */
    /*  rotated by an angle theta (radians) relative to frame A about their */
    /*  common Z axis. */
    c_tmp = muDoubleScalarCos(q);
    s_tmp = muDoubleScalarSin(q);
    Xj[0] = c_tmp;
    Xj[6] = s_tmp;
    Xj[12] = 0.0;
    Xj[18] = 0.0;
    Xj[24] = 0.0;
    Xj[30] = 0.0;
    Xj[1] = -s_tmp;
    Xj[7] = c_tmp;
    Xj[13] = 0.0;
    Xj[19] = 0.0;
    Xj[25] = 0.0;
    Xj[31] = 0.0;
    Xj[3] = 0.0;
    Xj[9] = 0.0;
    Xj[15] = 0.0;
    Xj[21] = c_tmp;
    Xj[27] = s_tmp;
    Xj[33] = 0.0;
    Xj[4] = 0.0;
    Xj[10] = 0.0;
    Xj[16] = 0.0;
    Xj[22] = -s_tmp;
    Xj[28] = c_tmp;
    Xj[34] = 0.0;

    /*  rotz  spatial coordinate transform (Z-axis rotation). */
    /*  rotz(theta)  calculates the coordinate transform matrix from A to B */
    /*  coordinates for spatial motion vectors, where coordinate frame B is */
    /*  rotated by an angle theta (radians) relative to frame A about their */
    /*  common Z axis. */
    c_tmp = muDoubleScalarCos(q);
    s_tmp = muDoubleScalarSin(q);

    /*  X = [  c  s  0  0  0  0 ; */
    /*        -s  c  0  0  0  0 ; */
    /*         0  0  1  0  0  0 ; */
    /*         0  0  0  c  s  0 ; */
    /*         0  0  0 -s  c  0 ; */
    /*         0  0  0  0  0  1 */
    /*      ]; */
    dXjdq[0] = -s_tmp;
    dXjdq[6] = c_tmp;
    dXjdq[12] = 0.0;
    dXjdq[18] = 0.0;
    dXjdq[24] = 0.0;
    dXjdq[30] = 0.0;
    dXjdq[1] = -c_tmp;
    dXjdq[7] = -s_tmp;
    dXjdq[13] = 0.0;
    dXjdq[19] = 0.0;
    dXjdq[25] = 0.0;
    dXjdq[31] = 0.0;
    dXjdq[3] = 0.0;
    dXjdq[9] = 0.0;
    dXjdq[15] = 0.0;
    dXjdq[21] = -s_tmp;
    dXjdq[27] = c_tmp;
    dXjdq[33] = 0.0;
    dXjdq[4] = 0.0;
    dXjdq[10] = 0.0;
    dXjdq[16] = 0.0;
    dXjdq[22] = -c_tmp;
    dXjdq[28] = -s_tmp;
    dXjdq[34] = 0.0;

    /*  rotz  spatial coordinate transform (Z-axis rotation). */
    /*  rotz(theta)  calculates the coordinate transform matrix from A to B */
    /*  coordinates for spatial motion vectors, where coordinate frame B is */
    /*  rotated by an angle theta (radians) relative to frame A about their */
    /*  common Z axis. */
    c_tmp = muDoubleScalarCos(q);
    s_tmp = muDoubleScalarSin(q);

    /*  X = [  c  s  0  0  0  0 ; */
    /*        -s  c  0  0  0  0 ; */
    /*         0  0  1  0  0  0 ; */
    /*         0  0  0  c  s  0 ; */
    /*         0  0  0 -s  c  0 ; */
    /*         0  0  0  0  0  1 */
    /*      ]; */
    ddXjddq[0] = -c_tmp;
    ddXjddq[6] = -s_tmp;
    ddXjddq[12] = 0.0;
    ddXjddq[18] = 0.0;
    ddXjddq[24] = 0.0;
    ddXjddq[30] = 0.0;
    ddXjddq[1] = s_tmp;
    ddXjddq[7] = -c_tmp;
    ddXjddq[13] = 0.0;
    ddXjddq[19] = 0.0;
    ddXjddq[25] = 0.0;
    ddXjddq[31] = 0.0;
    ddXjddq[3] = 0.0;
    ddXjddq[9] = 0.0;
    ddXjddq[15] = 0.0;
    ddXjddq[21] = -c_tmp;
    ddXjddq[27] = -s_tmp;
    ddXjddq[33] = 0.0;
    ddXjddq[4] = 0.0;
    ddXjddq[10] = 0.0;
    ddXjddq[16] = 0.0;
    ddXjddq[22] = s_tmp;
    ddXjddq[28] = -c_tmp;
    ddXjddq[34] = 0.0;
    for (kstr = 0; kstr < 6; kstr++) {
      Xj_tmp = 2 + 6 * kstr;
      Xj[Xj_tmp] = iv4[kstr];
      b_Xj_tmp = 5 + 6 * kstr;
      Xj[b_Xj_tmp] = iv14[kstr];
      dXjdq[Xj_tmp] = 0.0;
      dXjdq[b_Xj_tmp] = 0.0;
      ddXjddq[Xj_tmp] = 0.0;
      ddXjddq[b_Xj_tmp] = 0.0;
      S[kstr] = iv17[kstr];
    }
    break;

   case 3:
    /*  reversed revolute X axis */
    /*  rotx  spatial coordinate transform (X-axis rotation). */
    /*  rotx(theta)  calculates the coordinate transform matrix from A to B */
    /*  coordinates for spatial motion vectors, where coordinate frame B is */
    /*  rotated by an angle theta (radians) relative to frame A about their */
    /*  common X axis. */
    c_tmp = muDoubleScalarCos(-q);
    s_tmp = muDoubleScalarSin(-q);
    Xj[1] = 0.0;
    Xj[7] = c_tmp;
    Xj[13] = s_tmp;
    Xj[19] = 0.0;
    Xj[25] = 0.0;
    Xj[31] = 0.0;
    Xj[2] = 0.0;
    Xj[8] = -s_tmp;
    Xj[14] = c_tmp;
    Xj[20] = 0.0;
    Xj[26] = 0.0;
    Xj[32] = 0.0;
    Xj[4] = 0.0;
    Xj[10] = 0.0;
    Xj[16] = 0.0;
    Xj[22] = 0.0;
    Xj[28] = c_tmp;
    Xj[34] = s_tmp;
    Xj[5] = 0.0;
    Xj[11] = 0.0;
    Xj[17] = 0.0;
    Xj[23] = 0.0;
    Xj[29] = -s_tmp;
    Xj[35] = c_tmp;

    /*  rotx  spatial coordinate transform (X-axis rotation). */
    /*  rotx(theta)  calculates the coordinate transform matrix from A to B */
    /*  coordinates for spatial motion vectors, where coordinate frame B is */
    /*  rotated by an angle theta (radians) relative to frame A about their */
    /*  common X axis. */
    /*  X = [ 1  0  0  0  0  0 ; */
    /*        0  c  s  0  0  0 ; */
    /*        0 -s  c  0  0  0 ; */
    /*        0  0  0  1  0  0 ; */
    /*        0  0  0  0  c  s ; */
    /*        0  0  0  0 -s  c */
    /*      ]; */
    dXjdq[1] = -0.0;
    dXjdq[7] = s_tmp;
    dXjdq[13] = -c_tmp;
    dXjdq[19] = -0.0;
    dXjdq[25] = -0.0;
    dXjdq[31] = -0.0;
    dXjdq[2] = -0.0;
    dXjdq[8] = c_tmp;
    dXjdq[14] = s_tmp;
    dXjdq[20] = -0.0;
    dXjdq[26] = -0.0;
    dXjdq[32] = -0.0;
    dXjdq[4] = -0.0;
    dXjdq[10] = -0.0;
    dXjdq[16] = -0.0;
    dXjdq[22] = -0.0;
    dXjdq[28] = s_tmp;
    dXjdq[34] = -c_tmp;
    dXjdq[5] = -0.0;
    dXjdq[11] = -0.0;
    dXjdq[17] = -0.0;
    dXjdq[23] = -0.0;
    dXjdq[29] = c_tmp;
    dXjdq[35] = s_tmp;

    /*  rotx  spatial coordinate transform (X-axis rotation). */
    /*  rotx(theta)  calculates the coordinate transform matrix from A to B */
    /*  coordinates for spatial motion vectors, where coordinate frame B is */
    /*  rotated by an angle theta (radians) relative to frame A about their */
    /*  common X axis. */
    /*  X = [ 1  0  0  0  0  0 ; */
    /*        0  c  s  0  0  0 ; */
    /*        0 -s  c  0  0  0 ; */
    /*        0  0  0  1  0  0 ; */
    /*        0  0  0  0  c  s ; */
    /*        0  0  0  0 -s  c */
    /*      ]; */
    ddXjddq[1] = 0.0;
    ddXjddq[7] = -c_tmp;
    ddXjddq[13] = -s_tmp;
    ddXjddq[19] = 0.0;
    ddXjddq[25] = 0.0;
    ddXjddq[31] = 0.0;
    ddXjddq[2] = 0.0;
    ddXjddq[8] = s_tmp;
    ddXjddq[14] = -c_tmp;
    ddXjddq[20] = 0.0;
    ddXjddq[26] = 0.0;
    ddXjddq[32] = 0.0;
    ddXjddq[4] = 0.0;
    ddXjddq[10] = 0.0;
    ddXjddq[16] = 0.0;
    ddXjddq[22] = 0.0;
    ddXjddq[28] = -c_tmp;
    ddXjddq[34] = -s_tmp;
    ddXjddq[5] = 0.0;
    ddXjddq[11] = 0.0;
    ddXjddq[17] = 0.0;
    ddXjddq[23] = 0.0;
    ddXjddq[29] = s_tmp;
    ddXjddq[35] = -c_tmp;
    for (kstr = 0; kstr < 6; kstr++) {
      Xj[6 * kstr] = iv2[kstr];
      Xj_tmp = 3 + 6 * kstr;
      Xj[Xj_tmp] = iv11[kstr];
      dXjdq[6 * kstr] = -0.0;
      dXjdq[Xj_tmp] = -0.0;
      ddXjddq[6 * kstr] = 0.0;
      ddXjddq[Xj_tmp] = 0.0;
      S[kstr] = iv15[kstr];
    }
    break;

   case 4:
    /*  reversed revolute Y axis */
    /*  roty  spatial coordinate transform (Y-axis rotation). */
    /*  roty(theta)  calculates the coordinate transform matrix from A to B */
    /*  coordinates for spatial motion vectors, where coordinate frame B is */
    /*  rotated by an angle theta (radians) relative to frame A about their */
    /*  common Y axis. */
    c_tmp = muDoubleScalarCos(-q);
    s_tmp = muDoubleScalarSin(-q);
    Xj[0] = c_tmp;
    Xj[6] = 0.0;
    Xj[12] = -s_tmp;
    Xj[18] = 0.0;
    Xj[24] = 0.0;
    Xj[30] = 0.0;
    Xj[2] = s_tmp;
    Xj[8] = 0.0;
    Xj[14] = c_tmp;
    Xj[20] = 0.0;
    Xj[26] = 0.0;
    Xj[32] = 0.0;
    Xj[3] = 0.0;
    Xj[9] = 0.0;
    Xj[15] = 0.0;
    Xj[21] = c_tmp;
    Xj[27] = 0.0;
    Xj[33] = -s_tmp;
    Xj[5] = 0.0;
    Xj[11] = 0.0;
    Xj[17] = 0.0;
    Xj[23] = s_tmp;
    Xj[29] = 0.0;
    Xj[35] = c_tmp;

    /*  roty  spatial coordinate transform (Y-axis rotation). */
    /*  roty(theta)  calculates the coordinate transform matrix from A to B */
    /*  coordinates for spatial motion vectors, where coordinate frame B is */
    /*  rotated by an angle theta (radians) relative to frame A about their */
    /*  common Y axis. */
    c_tmp = muDoubleScalarCos(-q);
    s_tmp = muDoubleScalarSin(-q);

    /*  X = [ c  0 -s  0  0  0 ; */
    /*        0  1  0  0  0  0 ; */
    /*        s  0  c  0  0  0 ; */
    /*        0  0  0  c  0 -s ; */
    /*        0  0  0  0  1  0 ; */
    /*        0  0  0  s  0  c */
    /*      ]; */
    dXjdq[0] = s_tmp;
    dXjdq[6] = -0.0;
    dXjdq[12] = c_tmp;
    dXjdq[18] = -0.0;
    dXjdq[24] = -0.0;
    dXjdq[30] = -0.0;
    dXjdq[2] = -c_tmp;
    dXjdq[8] = -0.0;
    dXjdq[14] = s_tmp;
    dXjdq[20] = -0.0;
    dXjdq[26] = -0.0;
    dXjdq[32] = -0.0;
    dXjdq[3] = -0.0;
    dXjdq[9] = -0.0;
    dXjdq[15] = -0.0;
    dXjdq[21] = s_tmp;
    dXjdq[27] = -0.0;
    dXjdq[33] = c_tmp;
    dXjdq[5] = -0.0;
    dXjdq[11] = -0.0;
    dXjdq[17] = -0.0;
    dXjdq[23] = -c_tmp;
    dXjdq[29] = -0.0;
    dXjdq[35] = s_tmp;

    /*  roty  spatial coordinate transform (Y-axis rotation). */
    /*  roty(theta)  calculates the coordinate transform matrix from A to B */
    /*  coordinates for spatial motion vectors, where coordinate frame B is */
    /*  rotated by an angle theta (radians) relative to frame A about their */
    /*  common Y axis. */
    c_tmp = muDoubleScalarCos(-q);
    s_tmp = muDoubleScalarSin(-q);

    /*  X = [ c  0 -s  0  0  0 ; */
    /*        0  1  0  0  0  0 ; */
    /*        s  0  c  0  0  0 ; */
    /*        0  0  0  c  0 -s ; */
    /*        0  0  0  0  1  0 ; */
    /*        0  0  0  s  0  c */
    /*      ]; */
    ddXjddq[0] = -c_tmp;
    ddXjddq[6] = 0.0;
    ddXjddq[12] = s_tmp;
    ddXjddq[18] = 0.0;
    ddXjddq[24] = 0.0;
    ddXjddq[30] = 0.0;
    ddXjddq[2] = -s_tmp;
    ddXjddq[8] = 0.0;
    ddXjddq[14] = -c_tmp;
    ddXjddq[20] = 0.0;
    ddXjddq[26] = 0.0;
    ddXjddq[32] = 0.0;
    ddXjddq[3] = 0.0;
    ddXjddq[9] = 0.0;
    ddXjddq[15] = 0.0;
    ddXjddq[21] = -c_tmp;
    ddXjddq[27] = 0.0;
    ddXjddq[33] = s_tmp;
    ddXjddq[5] = 0.0;
    ddXjddq[11] = 0.0;
    ddXjddq[17] = 0.0;
    ddXjddq[23] = -s_tmp;
    ddXjddq[29] = 0.0;
    ddXjddq[35] = -c_tmp;
    for (kstr = 0; kstr < 6; kstr++) {
      Xj_tmp = 1 + 6 * kstr;
      Xj[Xj_tmp] = iv3[kstr];
      b_Xj_tmp = 4 + 6 * kstr;
      Xj[b_Xj_tmp] = iv13[kstr];
      dXjdq[Xj_tmp] = -0.0;
      dXjdq[b_Xj_tmp] = -0.0;
      ddXjddq[Xj_tmp] = 0.0;
      ddXjddq[b_Xj_tmp] = 0.0;
      S[kstr] = iv18[kstr];
    }
    break;

   case 5:
    /*  reversed revolute Z axis */
    /*  rotz  spatial coordinate transform (Z-axis rotation). */
    /*  rotz(theta)  calculates the coordinate transform matrix from A to B */
    /*  coordinates for spatial motion vectors, where coordinate frame B is */
    /*  rotated by an angle theta (radians) relative to frame A about their */
    /*  common Z axis. */
    c_tmp = muDoubleScalarCos(-q);
    s_tmp = muDoubleScalarSin(-q);
    Xj[0] = c_tmp;
    Xj[6] = s_tmp;
    Xj[12] = 0.0;
    Xj[18] = 0.0;
    Xj[24] = 0.0;
    Xj[30] = 0.0;
    Xj[1] = -s_tmp;
    Xj[7] = c_tmp;
    Xj[13] = 0.0;
    Xj[19] = 0.0;
    Xj[25] = 0.0;
    Xj[31] = 0.0;
    Xj[3] = 0.0;
    Xj[9] = 0.0;
    Xj[15] = 0.0;
    Xj[21] = c_tmp;
    Xj[27] = s_tmp;
    Xj[33] = 0.0;
    Xj[4] = 0.0;
    Xj[10] = 0.0;
    Xj[16] = 0.0;
    Xj[22] = -s_tmp;
    Xj[28] = c_tmp;
    Xj[34] = 0.0;

    /*  rotz  spatial coordinate transform (Z-axis rotation). */
    /*  rotz(theta)  calculates the coordinate transform matrix from A to B */
    /*  coordinates for spatial motion vectors, where coordinate frame B is */
    /*  rotated by an angle theta (radians) relative to frame A about their */
    /*  common Z axis. */
    c_tmp = muDoubleScalarCos(-q);
    s_tmp = muDoubleScalarSin(-q);

    /*  X = [  c  s  0  0  0  0 ; */
    /*        -s  c  0  0  0  0 ; */
    /*         0  0  1  0  0  0 ; */
    /*         0  0  0  c  s  0 ; */
    /*         0  0  0 -s  c  0 ; */
    /*         0  0  0  0  0  1 */
    /*      ]; */
    dXjdq[0] = s_tmp;
    dXjdq[6] = -c_tmp;
    dXjdq[12] = -0.0;
    dXjdq[18] = -0.0;
    dXjdq[24] = -0.0;
    dXjdq[30] = -0.0;
    dXjdq[1] = c_tmp;
    dXjdq[7] = s_tmp;
    dXjdq[13] = -0.0;
    dXjdq[19] = -0.0;
    dXjdq[25] = -0.0;
    dXjdq[31] = -0.0;
    dXjdq[3] = -0.0;
    dXjdq[9] = -0.0;
    dXjdq[15] = -0.0;
    dXjdq[21] = s_tmp;
    dXjdq[27] = -c_tmp;
    dXjdq[33] = -0.0;
    dXjdq[4] = -0.0;
    dXjdq[10] = -0.0;
    dXjdq[16] = -0.0;
    dXjdq[22] = c_tmp;
    dXjdq[28] = s_tmp;
    dXjdq[34] = -0.0;

    /*  rotz  spatial coordinate transform (Z-axis rotation). */
    /*  rotz(theta)  calculates the coordinate transform matrix from A to B */
    /*  coordinates for spatial motion vectors, where coordinate frame B is */
    /*  rotated by an angle theta (radians) relative to frame A about their */
    /*  common Z axis. */
    c_tmp = muDoubleScalarCos(-q);
    s_tmp = muDoubleScalarSin(-q);

    /*  X = [  c  s  0  0  0  0 ; */
    /*        -s  c  0  0  0  0 ; */
    /*         0  0  1  0  0  0 ; */
    /*         0  0  0  c  s  0 ; */
    /*         0  0  0 -s  c  0 ; */
    /*         0  0  0  0  0  1 */
    /*      ]; */
    ddXjddq[0] = -c_tmp;
    ddXjddq[6] = -s_tmp;
    ddXjddq[12] = 0.0;
    ddXjddq[18] = 0.0;
    ddXjddq[24] = 0.0;
    ddXjddq[30] = 0.0;
    ddXjddq[1] = s_tmp;
    ddXjddq[7] = -c_tmp;
    ddXjddq[13] = 0.0;
    ddXjddq[19] = 0.0;
    ddXjddq[25] = 0.0;
    ddXjddq[31] = 0.0;
    ddXjddq[3] = 0.0;
    ddXjddq[9] = 0.0;
    ddXjddq[15] = 0.0;
    ddXjddq[21] = -c_tmp;
    ddXjddq[27] = -s_tmp;
    ddXjddq[33] = 0.0;
    ddXjddq[4] = 0.0;
    ddXjddq[10] = 0.0;
    ddXjddq[16] = 0.0;
    ddXjddq[22] = s_tmp;
    ddXjddq[28] = -c_tmp;
    ddXjddq[34] = 0.0;
    for (kstr = 0; kstr < 6; kstr++) {
      Xj_tmp = 2 + 6 * kstr;
      Xj[Xj_tmp] = iv4[kstr];
      b_Xj_tmp = 5 + 6 * kstr;
      Xj[b_Xj_tmp] = iv14[kstr];
      dXjdq[Xj_tmp] = -0.0;
      dXjdq[b_Xj_tmp] = -0.0;
      ddXjddq[Xj_tmp] = 0.0;
      ddXjddq[b_Xj_tmp] = 0.0;
      S[kstr] = iv19[kstr];
    }
    break;

   case 6:
    /*  prismatic X axis */
    /*  xlt  spatial coordinate transform (translation of origin). */
    /*  xlt(r)  calculates the coordinate transform matrix from A to B */
    /*  coordinates for spatial motion vectors, in which frame B is translated by */
    /*  an amount r (3D vector) relative to frame A.  r can be a row or column */
    /*  vector. */
    for (kstr = 0; kstr < 6; kstr++) {
      Xj[6 * kstr] = iv2[kstr];
      Xj[1 + 6 * kstr] = iv3[kstr];
      Xj[2 + 6 * kstr] = iv4[kstr];
    }

    Xj[3] = 0.0;
    Xj[9] = 0.0;
    Xj[15] = -0.0;
    Xj[21] = 1.0;
    Xj[27] = 0.0;
    Xj[33] = 0.0;
    Xj[4] = -0.0;
    Xj[10] = 0.0;
    Xj[16] = q;
    Xj[22] = 0.0;
    Xj[28] = 1.0;
    Xj[34] = 0.0;
    Xj[5] = 0.0;
    Xj[11] = -q;
    Xj[17] = 0.0;
    Xj[23] = 0.0;
    Xj[29] = 0.0;
    Xj[35] = 1.0;

    /*  xlt  spatial coordinate transform (translation of origin). */
    /*  xlt(r)  calculates the coordinate transform matrix from A to B */
    /*  coordinates for spatial motion vectors, in which frame B is translated by */
    /*  an amount r (3D vector) relative to frame A.  r can be a row or column */
    /*  vector. */
    /*  X = [  1     0     0    0  0  0 ; */
    /*         0     1     0    0  0  0 ; */
    /*         0     0     1    0  0  0 ; */
    /*         0     r(3) -r(2) 1  0  0 ; */
    /*        -r(3)  0     r(1) 0  1  0 ; */
    /*         r(2) -r(1)  0    0  0  1 */
    /*      ]; */
    for (kstr = 0; kstr < 36; kstr++) {
      dXjdq[kstr] = iv5[kstr];
      ddXjddq[kstr] = 0.0;
    }

    for (kstr = 0; kstr < 6; kstr++) {
      S[kstr] = iv8[kstr];
    }
    break;

   case 7:
    /*  prismatic Y axis */
    /*  xlt  spatial coordinate transform (translation of origin). */
    /*  xlt(r)  calculates the coordinate transform matrix from A to B */
    /*  coordinates for spatial motion vectors, in which frame B is translated by */
    /*  an amount r (3D vector) relative to frame A.  r can be a row or column */
    /*  vector. */
    for (kstr = 0; kstr < 6; kstr++) {
      Xj[6 * kstr] = iv2[kstr];
      Xj[1 + 6 * kstr] = iv3[kstr];
      Xj[2 + 6 * kstr] = iv4[kstr];
    }

    Xj[3] = 0.0;
    Xj[9] = 0.0;
    Xj[15] = -q;
    Xj[21] = 1.0;
    Xj[27] = 0.0;
    Xj[33] = 0.0;
    Xj[4] = -0.0;
    Xj[10] = 0.0;
    Xj[16] = 0.0;
    Xj[22] = 0.0;
    Xj[28] = 1.0;
    Xj[34] = 0.0;
    Xj[5] = q;
    Xj[11] = -0.0;
    Xj[17] = 0.0;
    Xj[23] = 0.0;
    Xj[29] = 0.0;
    Xj[35] = 1.0;

    /*  xlt  spatial coordinate transform (translation of origin). */
    /*  xlt(r)  calculates the coordinate transform matrix from A to B */
    /*  coordinates for spatial motion vectors, in which frame B is translated by */
    /*  an amount r (3D vector) relative to frame A.  r can be a row or column */
    /*  vector. */
    /*  X = [  1     0     0    0  0  0 ; */
    /*         0     1     0    0  0  0 ; */
    /*         0     0     1    0  0  0 ; */
    /*         0     r(3) -r(2) 1  0  0 ; */
    /*        -r(3)  0     r(1) 0  1  0 ; */
    /*         r(2) -r(1)  0    0  0  1 */
    /*      ]; */
    for (kstr = 0; kstr < 36; kstr++) {
      dXjdq[kstr] = iv6[kstr];
      ddXjddq[kstr] = 0.0;
    }

    for (kstr = 0; kstr < 6; kstr++) {
      S[kstr] = iv9[kstr];
    }
    break;

   case 8:
    /*  prismatic Z axis */
    /*  xlt  spatial coordinate transform (translation of origin). */
    /*  xlt(r)  calculates the coordinate transform matrix from A to B */
    /*  coordinates for spatial motion vectors, in which frame B is translated by */
    /*  an amount r (3D vector) relative to frame A.  r can be a row or column */
    /*  vector. */
    for (kstr = 0; kstr < 6; kstr++) {
      Xj[6 * kstr] = iv2[kstr];
      Xj[1 + 6 * kstr] = iv3[kstr];
      Xj[2 + 6 * kstr] = iv4[kstr];
    }

    Xj[3] = 0.0;
    Xj[9] = q;
    Xj[15] = -0.0;
    Xj[21] = 1.0;
    Xj[27] = 0.0;
    Xj[33] = 0.0;
    Xj[4] = -q;
    Xj[10] = 0.0;
    Xj[16] = 0.0;
    Xj[22] = 0.0;
    Xj[28] = 1.0;
    Xj[34] = 0.0;
    Xj[5] = 0.0;
    Xj[11] = -0.0;
    Xj[17] = 0.0;
    Xj[23] = 0.0;
    Xj[29] = 0.0;
    Xj[35] = 1.0;

    /*  xlt  spatial coordinate transform (translation of origin). */
    /*  xlt(r)  calculates the coordinate transform matrix from A to B */
    /*  coordinates for spatial motion vectors, in which frame B is translated by */
    /*  an amount r (3D vector) relative to frame A.  r can be a row or column */
    /*  vector. */
    /*  X = [  1     0     0    0  0  0 ; */
    /*         0     1     0    0  0  0 ; */
    /*         0     0     1    0  0  0 ; */
    /*         0     r(3) -r(2) 1  0  0 ; */
    /*        -r(3)  0     r(1) 0  1  0 ; */
    /*         r(2) -r(1)  0    0  0  1 */
    /*      ]; */
    for (kstr = 0; kstr < 36; kstr++) {
      dXjdq[kstr] = iv7[kstr];
      ddXjddq[kstr] = 0.0;
    }

    for (kstr = 0; kstr < 6; kstr++) {
      S[kstr] = iv10[kstr];
    }

    /*    case 'r'				% planar revolute */
    /*      Xj = plnr( q, [0 0] ); */
    /*      dXjdq = d_plnr(q, [0 0] ); */
    /*      ddXjddq = dd_plnr(q, [0 0] ); */
    /*      S = [1;0;0]; */
    break;

   default:
    st.site = &c_emlrtRSI;
    y = NULL;
    m0 = emlrtCreateCharArray(2, iv1);
    emlrtInitCharArrayR2013a(&st, 28, m0, (char_T *)&varargin_1[0]);
    emlrtAssign(&y, m0);
    b_y = NULL;
    m1 = emlrtCreateCharArray(2, *(int32_T (*)[2])jtyp->size);
    emlrtInitCharArrayR2013a(&st, jtyp->size[1], m1, &jtyp->data[0]);
    emlrtAssign(&b_y, m1);
    b_st.site = &d_emlrtRSI;
    error(&b_st, y, b_y, &emlrtMCI);
    break;
  }
}

/* End of code generation (d_jcalc.cpp) */
