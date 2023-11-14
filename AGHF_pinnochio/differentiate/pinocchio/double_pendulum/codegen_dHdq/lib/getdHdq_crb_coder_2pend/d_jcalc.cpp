//
// Academic License - for use in teaching, academic research, and meeting
// course requirements at degree granting institutions only.  Not for
// government, commercial, or other organizational use.
//
// d_jcalc.cpp
//
// Code generation for function 'd_jcalc'
//

// Include files
#include "d_jcalc.h"
#include <cmath>
#include <string.h>

// Function Definitions
void d_jcalc(const char jtyp[2], double q, double Xj[36], double dXjdq[36],
             double ddXjddq[36], double S[6])
{
  static const signed char iv6[36]{0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, -1,
                                   0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0,
                                   0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
  static const signed char iv7[36]{0, 0, 0, 0,  0, 1, 0, 0, 0, 0, 0, 0,
                                   0, 0, 0, -1, 0, 0, 0, 0, 0, 0, 0, 0,
                                   0, 0, 0, 0,  0, 0, 0, 0, 0, 0, 0, 0};
  static const signed char iv8[36]{0, 0, 0, 0, -1, 0, 0, 0, 0, 1, 0, 0,
                                   0, 0, 0, 0, 0,  0, 0, 0, 0, 0, 0, 0,
                                   0, 0, 0, 0, 0,  0, 0, 0, 0, 0, 0, 0};
  static const signed char iv[6]{1, 0, 0, 0, 0, 0};
  static const signed char iv1[6]{0, 1, 0, 0, 0, 0};
  static const signed char iv10[6]{0, 0, 0, 0, 1, 0};
  static const signed char iv11[6]{0, 0, 0, 0, 0, 1};
  static const signed char iv12[6]{0, 0, 0, 1, 0, 0};
  static const signed char iv13[6]{0, 0, 0, 0, 1, 0};
  static const signed char iv14[6]{0, 0, 0, 0, 0, 1};
  static const signed char iv15[6]{1, 0, 0, 0, 0, 0};
  static const signed char iv16[6]{-1, 0, 0, 0, 0, 0};
  static const signed char iv17[6]{0, 1, 0, 0, 0, 0};
  static const signed char iv18[6]{0, 0, 1, 0, 0, 0};
  static const signed char iv19[6]{0, -1, 0, 0, 0, 0};
  static const signed char iv2[6]{0, 0, 1, 0, 0, 0};
  static const signed char iv20[6]{0, 0, -1, 0, 0, 0};
  static const signed char iv3[6]{0, 0, 0, 1, 0, 0};
  static const signed char iv4[6]{0, 0, 0, 0, 1, 0};
  static const signed char iv5[6]{0, 0, 0, 0, 0, 1};
  static const signed char iv9[6]{0, 0, 0, 1, 0, 0};
  static const char b[2]{'R', 'x'};
  static const char b_b[2]{'R', 'y'};
  static const char c_b[2]{'P', 'x'};
  static const char d_b[2]{'P', 'y'};
  static const char t0_f2[2]{'R', 'z'};
  static const char t1_f1[2]{'-', 'R'};
  static const char t2_f2[2]{'P', 'z'};
  int ret;
  //  jcalc  joint transform and motion subspace matrices.
  //  [Xj,S]=jcalc(type,q)  returns the joint transform and motion subspace
  //  matrices for a joint of the given type.  jtyp can be either a string or a
  //  structure containing a string-valued field called 'code'.  Either way,
  //  the string contains the joint type code.  For joints that take
  //  parameters (e.g. helical), jtyp must be a structure, and it must contain
  //  a field called 'pars', which in turn is a structure containing one or
  //  more parameters.  (For a helical joint, pars contains a parameter called
  //  'pitch'.)  q is the joint's position variable.
  ret = memcmp(&jtyp[0], &b[0], 2);
  if (ret == 0) {
    ret = 0;
  } else {
    ret = memcmp(&jtyp[0], &b_b[0], 2);
    if (ret == 0) {
      ret = 1;
    } else {
      ret = memcmp(&jtyp[0], &t0_f2[0], 2);
      if (ret == 0) {
        ret = 2;
      } else {
        ret = memcmp(&jtyp[0], &t1_f1[0], 2);
        if (ret == 0) {
          ret = 5;
        } else {
          ret = memcmp(&jtyp[0], &c_b[0], 2);
          if (ret == 0) {
            ret = 6;
          } else {
            ret = memcmp(&jtyp[0], &d_b[0], 2);
            if (ret == 0) {
              ret = 7;
            } else {
              ret = memcmp(&jtyp[0], &t2_f2[0], 2);
              if (ret == 0) {
                ret = 8;
              } else {
                ret = -1;
              }
            }
          }
        }
      }
    }
  }
  switch (ret) {
  case 0: {
    double c_tmp;
    double s_tmp;
    //  revolute X axis
    //  rotx  spatial coordinate transform (X-axis rotation).
    //  rotx(theta)  calculates the coordinate transform matrix from A to B
    //  coordinates for spatial motion vectors, where coordinate frame B is
    //  rotated by an angle theta (radians) relative to frame A about their
    //  common X axis.
    c_tmp = std::cos(q);
    s_tmp = std::sin(q);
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
    //  rotx  spatial coordinate transform (X-axis rotation).
    //  rotx(theta)  calculates the coordinate transform matrix from A to B
    //  coordinates for spatial motion vectors, where coordinate frame B is
    //  rotated by an angle theta (radians) relative to frame A about their
    //  common X axis.
    //  X = [ 1  0  0  0  0  0 ;
    //        0  c  s  0  0  0 ;
    //        0 -s  c  0  0  0 ;
    //        0  0  0  1  0  0 ;
    //        0  0  0  0  c  s ;
    //        0  0  0  0 -s  c
    //      ];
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
    //  rotx  spatial coordinate transform (X-axis rotation).
    //  rotx(theta)  calculates the coordinate transform matrix from A to B
    //  coordinates for spatial motion vectors, where coordinate frame B is
    //  rotated by an angle theta (radians) relative to frame A about their
    //  common X axis.
    //  X = [ 1  0  0  0  0  0 ;
    //        0  c  s  0  0  0 ;
    //        0 -s  c  0  0  0 ;
    //        0  0  0  1  0  0 ;
    //        0  0  0  0  c  s ;
    //        0  0  0  0 -s  c
    //      ];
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
    for (ret = 0; ret < 6; ret++) {
      int Xj_tmp;
      Xj[6 * ret] = iv[ret];
      Xj_tmp = 6 * ret + 3;
      Xj[Xj_tmp] = iv12[ret];
      dXjdq[6 * ret] = 0.0;
      dXjdq[Xj_tmp] = 0.0;
      ddXjddq[6 * ret] = 0.0;
      ddXjddq[Xj_tmp] = 0.0;
      S[ret] = iv15[ret];
    }
  } break;
  case 1: {
    double c_tmp;
    double s_tmp;
    //  revolute Y axis
    //  roty  spatial coordinate transform (Y-axis rotation).
    //  roty(theta)  calculates the coordinate transform matrix from A to B
    //  coordinates for spatial motion vectors, where coordinate frame B is
    //  rotated by an angle theta (radians) relative to frame A about their
    //  common Y axis.
    c_tmp = std::cos(q);
    s_tmp = std::sin(q);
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
    //  roty  spatial coordinate transform (Y-axis rotation).
    //  roty(theta)  calculates the coordinate transform matrix from A to B
    //  coordinates for spatial motion vectors, where coordinate frame B is
    //  rotated by an angle theta (radians) relative to frame A about their
    //  common Y axis.
    //  X = [ c  0 -s  0  0  0 ;
    //        0  1  0  0  0  0 ;
    //        s  0  c  0  0  0 ;
    //        0  0  0  c  0 -s ;
    //        0  0  0  0  1  0 ;
    //        0  0  0  s  0  c
    //      ];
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
    //  roty  spatial coordinate transform (Y-axis rotation).
    //  roty(theta)  calculates the coordinate transform matrix from A to B
    //  coordinates for spatial motion vectors, where coordinate frame B is
    //  rotated by an angle theta (radians) relative to frame A about their
    //  common Y axis.
    //  X = [ c  0 -s  0  0  0 ;
    //        0  1  0  0  0  0 ;
    //        s  0  c  0  0  0 ;
    //        0  0  0  c  0 -s ;
    //        0  0  0  0  1  0 ;
    //        0  0  0  s  0  c
    //      ];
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
    for (ret = 0; ret < 6; ret++) {
      int Xj_tmp;
      int b_Xj_tmp;
      Xj_tmp = 6 * ret + 1;
      Xj[Xj_tmp] = iv1[ret];
      b_Xj_tmp = 6 * ret + 4;
      Xj[b_Xj_tmp] = iv13[ret];
      dXjdq[Xj_tmp] = 0.0;
      dXjdq[b_Xj_tmp] = 0.0;
      ddXjddq[Xj_tmp] = 0.0;
      ddXjddq[b_Xj_tmp] = 0.0;
      S[ret] = iv17[ret];
    }
  } break;
  case 2: {
    double c_tmp;
    double s_tmp;
    //  revolute Z axis
    //  rotz  spatial coordinate transform (Z-axis rotation).
    //  rotz(theta)  calculates the coordinate transform matrix from A to B
    //  coordinates for spatial motion vectors, where coordinate frame B is
    //  rotated by an angle theta (radians) relative to frame A about their
    //  common Z axis.
    c_tmp = std::cos(q);
    s_tmp = std::sin(q);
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
    //  rotz  spatial coordinate transform (Z-axis rotation).
    //  rotz(theta)  calculates the coordinate transform matrix from A to B
    //  coordinates for spatial motion vectors, where coordinate frame B is
    //  rotated by an angle theta (radians) relative to frame A about their
    //  common Z axis.
    //  X = [  c  s  0  0  0  0 ;
    //        -s  c  0  0  0  0 ;
    //         0  0  1  0  0  0 ;
    //         0  0  0  c  s  0 ;
    //         0  0  0 -s  c  0 ;
    //         0  0  0  0  0  1
    //      ];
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
    //  rotz  spatial coordinate transform (Z-axis rotation).
    //  rotz(theta)  calculates the coordinate transform matrix from A to B
    //  coordinates for spatial motion vectors, where coordinate frame B is
    //  rotated by an angle theta (radians) relative to frame A about their
    //  common Z axis.
    //  X = [  c  s  0  0  0  0 ;
    //        -s  c  0  0  0  0 ;
    //         0  0  1  0  0  0 ;
    //         0  0  0  c  s  0 ;
    //         0  0  0 -s  c  0 ;
    //         0  0  0  0  0  1
    //      ];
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
    for (ret = 0; ret < 6; ret++) {
      int Xj_tmp;
      int b_Xj_tmp;
      Xj_tmp = 6 * ret + 2;
      Xj[Xj_tmp] = iv2[ret];
      b_Xj_tmp = 6 * ret + 5;
      Xj[b_Xj_tmp] = iv14[ret];
      dXjdq[Xj_tmp] = 0.0;
      dXjdq[b_Xj_tmp] = 0.0;
      ddXjddq[Xj_tmp] = 0.0;
      ddXjddq[b_Xj_tmp] = 0.0;
      S[ret] = iv18[ret];
    }
  } break;
  case 3: {
    double c_tmp;
    double s_tmp;
    //  reversed revolute X axis
    //  rotx  spatial coordinate transform (X-axis rotation).
    //  rotx(theta)  calculates the coordinate transform matrix from A to B
    //  coordinates for spatial motion vectors, where coordinate frame B is
    //  rotated by an angle theta (radians) relative to frame A about their
    //  common X axis.
    c_tmp = std::cos(-q);
    s_tmp = std::sin(-q);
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
    //  rotx  spatial coordinate transform (X-axis rotation).
    //  rotx(theta)  calculates the coordinate transform matrix from A to B
    //  coordinates for spatial motion vectors, where coordinate frame B is
    //  rotated by an angle theta (radians) relative to frame A about their
    //  common X axis.
    //  X = [ 1  0  0  0  0  0 ;
    //        0  c  s  0  0  0 ;
    //        0 -s  c  0  0  0 ;
    //        0  0  0  1  0  0 ;
    //        0  0  0  0  c  s ;
    //        0  0  0  0 -s  c
    //      ];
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
    //  rotx  spatial coordinate transform (X-axis rotation).
    //  rotx(theta)  calculates the coordinate transform matrix from A to B
    //  coordinates for spatial motion vectors, where coordinate frame B is
    //  rotated by an angle theta (radians) relative to frame A about their
    //  common X axis.
    //  X = [ 1  0  0  0  0  0 ;
    //        0  c  s  0  0  0 ;
    //        0 -s  c  0  0  0 ;
    //        0  0  0  1  0  0 ;
    //        0  0  0  0  c  s ;
    //        0  0  0  0 -s  c
    //      ];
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
    for (ret = 0; ret < 6; ret++) {
      int Xj_tmp;
      Xj[6 * ret] = iv[ret];
      Xj_tmp = 6 * ret + 3;
      Xj[Xj_tmp] = iv12[ret];
      dXjdq[6 * ret] = -0.0;
      dXjdq[Xj_tmp] = -0.0;
      ddXjddq[6 * ret] = 0.0;
      ddXjddq[Xj_tmp] = 0.0;
      S[ret] = iv16[ret];
    }
  } break;
  case 4: {
    double c_tmp;
    double s_tmp;
    //  reversed revolute Y axis
    //  roty  spatial coordinate transform (Y-axis rotation).
    //  roty(theta)  calculates the coordinate transform matrix from A to B
    //  coordinates for spatial motion vectors, where coordinate frame B is
    //  rotated by an angle theta (radians) relative to frame A about their
    //  common Y axis.
    c_tmp = std::cos(-q);
    s_tmp = std::sin(-q);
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
    //  roty  spatial coordinate transform (Y-axis rotation).
    //  roty(theta)  calculates the coordinate transform matrix from A to B
    //  coordinates for spatial motion vectors, where coordinate frame B is
    //  rotated by an angle theta (radians) relative to frame A about their
    //  common Y axis.
    //  X = [ c  0 -s  0  0  0 ;
    //        0  1  0  0  0  0 ;
    //        s  0  c  0  0  0 ;
    //        0  0  0  c  0 -s ;
    //        0  0  0  0  1  0 ;
    //        0  0  0  s  0  c
    //      ];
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
    //  roty  spatial coordinate transform (Y-axis rotation).
    //  roty(theta)  calculates the coordinate transform matrix from A to B
    //  coordinates for spatial motion vectors, where coordinate frame B is
    //  rotated by an angle theta (radians) relative to frame A about their
    //  common Y axis.
    //  X = [ c  0 -s  0  0  0 ;
    //        0  1  0  0  0  0 ;
    //        s  0  c  0  0  0 ;
    //        0  0  0  c  0 -s ;
    //        0  0  0  0  1  0 ;
    //        0  0  0  s  0  c
    //      ];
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
    for (ret = 0; ret < 6; ret++) {
      int Xj_tmp;
      int b_Xj_tmp;
      Xj_tmp = 6 * ret + 1;
      Xj[Xj_tmp] = iv1[ret];
      b_Xj_tmp = 6 * ret + 4;
      Xj[b_Xj_tmp] = iv13[ret];
      dXjdq[Xj_tmp] = -0.0;
      dXjdq[b_Xj_tmp] = -0.0;
      ddXjddq[Xj_tmp] = 0.0;
      ddXjddq[b_Xj_tmp] = 0.0;
      S[ret] = iv19[ret];
    }
  } break;
  case 5: {
    double c_tmp;
    double s_tmp;
    //  reversed revolute Z axis
    //  rotz  spatial coordinate transform (Z-axis rotation).
    //  rotz(theta)  calculates the coordinate transform matrix from A to B
    //  coordinates for spatial motion vectors, where coordinate frame B is
    //  rotated by an angle theta (radians) relative to frame A about their
    //  common Z axis.
    c_tmp = std::cos(-q);
    s_tmp = std::sin(-q);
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
    //  rotz  spatial coordinate transform (Z-axis rotation).
    //  rotz(theta)  calculates the coordinate transform matrix from A to B
    //  coordinates for spatial motion vectors, where coordinate frame B is
    //  rotated by an angle theta (radians) relative to frame A about their
    //  common Z axis.
    //  X = [  c  s  0  0  0  0 ;
    //        -s  c  0  0  0  0 ;
    //         0  0  1  0  0  0 ;
    //         0  0  0  c  s  0 ;
    //         0  0  0 -s  c  0 ;
    //         0  0  0  0  0  1
    //      ];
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
    //  rotz  spatial coordinate transform (Z-axis rotation).
    //  rotz(theta)  calculates the coordinate transform matrix from A to B
    //  coordinates for spatial motion vectors, where coordinate frame B is
    //  rotated by an angle theta (radians) relative to frame A about their
    //  common Z axis.
    //  X = [  c  s  0  0  0  0 ;
    //        -s  c  0  0  0  0 ;
    //         0  0  1  0  0  0 ;
    //         0  0  0  c  s  0 ;
    //         0  0  0 -s  c  0 ;
    //         0  0  0  0  0  1
    //      ];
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
    for (ret = 0; ret < 6; ret++) {
      int Xj_tmp;
      int b_Xj_tmp;
      Xj_tmp = 6 * ret + 2;
      Xj[Xj_tmp] = iv2[ret];
      b_Xj_tmp = 6 * ret + 5;
      Xj[b_Xj_tmp] = iv14[ret];
      dXjdq[Xj_tmp] = -0.0;
      dXjdq[b_Xj_tmp] = -0.0;
      ddXjddq[Xj_tmp] = 0.0;
      ddXjddq[b_Xj_tmp] = 0.0;
      S[ret] = iv20[ret];
    }
  } break;
  case 6:
    //  prismatic X axis
    //  xlt  spatial coordinate transform (translation of origin).
    //  xlt(r)  calculates the coordinate transform matrix from A to B
    //  coordinates for spatial motion vectors, in which frame B is translated
    //  by an amount r (3D vector) relative to frame A.  r can be a row or
    //  column vector.
    for (ret = 0; ret < 6; ret++) {
      Xj[6 * ret] = iv[ret];
      Xj[6 * ret + 1] = iv1[ret];
      Xj[6 * ret + 2] = iv2[ret];
      Xj[6 * ret + 3] = iv3[ret];
    }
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
    //  xlt  spatial coordinate transform (translation of origin).
    //  xlt(r)  calculates the coordinate transform matrix from A to B
    //  coordinates for spatial motion vectors, in which frame B is translated
    //  by an amount r (3D vector) relative to frame A.  r can be a row or
    //  column vector. X = [  1     0     0    0  0  0 ;
    //         0     1     0    0  0  0 ;
    //         0     0     1    0  0  0 ;
    //         0     r(3) -r(2) 1  0  0 ;
    //        -r(3)  0     r(1) 0  1  0 ;
    //         r(2) -r(1)  0    0  0  1
    //      ];
    for (ret = 0; ret < 36; ret++) {
      dXjdq[ret] = iv6[ret];
      ddXjddq[ret] = 0.0;
    }
    for (ret = 0; ret < 6; ret++) {
      S[ret] = iv9[ret];
    }
    break;
  case 7:
    //  prismatic Y axis
    //  xlt  spatial coordinate transform (translation of origin).
    //  xlt(r)  calculates the coordinate transform matrix from A to B
    //  coordinates for spatial motion vectors, in which frame B is translated
    //  by an amount r (3D vector) relative to frame A.  r can be a row or
    //  column vector.
    Xj[3] = 0.0;
    Xj[9] = 0.0;
    Xj[15] = -q;
    Xj[21] = 1.0;
    Xj[27] = 0.0;
    Xj[33] = 0.0;
    for (ret = 0; ret < 6; ret++) {
      Xj[6 * ret] = iv[ret];
      Xj[6 * ret + 1] = iv1[ret];
      Xj[6 * ret + 2] = iv2[ret];
      Xj[6 * ret + 4] = iv4[ret];
    }
    Xj[5] = q;
    Xj[11] = -0.0;
    Xj[17] = 0.0;
    Xj[23] = 0.0;
    Xj[29] = 0.0;
    Xj[35] = 1.0;
    //  xlt  spatial coordinate transform (translation of origin).
    //  xlt(r)  calculates the coordinate transform matrix from A to B
    //  coordinates for spatial motion vectors, in which frame B is translated
    //  by an amount r (3D vector) relative to frame A.  r can be a row or
    //  column vector. X = [  1     0     0    0  0  0 ;
    //         0     1     0    0  0  0 ;
    //         0     0     1    0  0  0 ;
    //         0     r(3) -r(2) 1  0  0 ;
    //        -r(3)  0     r(1) 0  1  0 ;
    //         r(2) -r(1)  0    0  0  1
    //      ];
    for (ret = 0; ret < 36; ret++) {
      dXjdq[ret] = iv7[ret];
      ddXjddq[ret] = 0.0;
    }
    for (ret = 0; ret < 6; ret++) {
      S[ret] = iv10[ret];
    }
    break;
  case 8:
    //  prismatic Z axis
    //  xlt  spatial coordinate transform (translation of origin).
    //  xlt(r)  calculates the coordinate transform matrix from A to B
    //  coordinates for spatial motion vectors, in which frame B is translated
    //  by an amount r (3D vector) relative to frame A.  r can be a row or
    //  column vector.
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
    for (ret = 0; ret < 6; ret++) {
      Xj[6 * ret] = iv[ret];
      Xj[6 * ret + 1] = iv1[ret];
      Xj[6 * ret + 2] = iv2[ret];
      Xj[6 * ret + 5] = iv5[ret];
    }
    //  xlt  spatial coordinate transform (translation of origin).
    //  xlt(r)  calculates the coordinate transform matrix from A to B
    //  coordinates for spatial motion vectors, in which frame B is translated
    //  by an amount r (3D vector) relative to frame A.  r can be a row or
    //  column vector. X = [  1     0     0    0  0  0 ;
    //         0     1     0    0  0  0 ;
    //         0     0     1    0  0  0 ;
    //         0     r(3) -r(2) 1  0  0 ;
    //        -r(3)  0     r(1) 0  1  0 ;
    //         r(2) -r(1)  0    0  0  1
    //      ];
    for (ret = 0; ret < 36; ret++) {
      dXjdq[ret] = iv8[ret];
      ddXjddq[ret] = 0.0;
    }
    for (ret = 0; ret < 6; ret++) {
      S[ret] = iv11[ret];
    }
    //    case 'r'				% planar revolute
    //      Xj = plnr( q, [0 0] );
    //      dXjdq = d_plnr(q, [0 0] );
    //      ddXjddq = dd_plnr(q, [0 0] );
    //      S = [1;0;0];
    break;
  }
}

// End of code generation (d_jcalc.cpp)
