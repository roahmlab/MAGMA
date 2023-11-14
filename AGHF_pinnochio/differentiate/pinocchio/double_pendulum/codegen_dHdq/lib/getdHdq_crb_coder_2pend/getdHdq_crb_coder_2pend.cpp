//
// Academic License - for use in teaching, academic research, and meeting
// course requirements at degree granting institutions only.  Not for
// government, commercial, or other organizational use.
//
// getdHdq_crb_coder_2pend.cpp
//
// Code generation for function 'getdHdq_crb_coder_2pend'
//

// Include files
#include "getdHdq_crb_coder_2pend.h"
#include "d_jcalc.h"
#include "getdHdq_crb_coder_2pend_types.h"
#include "coder_array.h"
#include <algorithm>
#include <string.h>

// Type Definitions
struct cell_wrap_4 {
  coder::array<double, 3U> f1;
};

// Function Definitions
void getdHdq_crb_coder_2pend(double N, const cell_wrap_0 jtype[2],
                             const cell_wrap_1 Xtree[2], const double parent[2],
                             const cell_wrap_1 b_I[2],
                             const double transmissionInertia[2],
                             const double q[2], const double[2],
                             coder::array<double, 2U> &H,
                             coder::array<double, 3U> &dHdq)
{
  coder::array<cell_wrap_1, 2U> Xup;
  coder::array<cell_wrap_1, 2U> dXupdq;
  coder::array<cell_wrap_4, 2U> dICdq;
  coder::array<double, 2U> S;
  coder::array<double, 2U> dfhdq;
  cell_wrap_1 IC[2];
  double XJ[36];
  double dXJdq[36];
  double ddXJddq[36];
  double vJ[6];
  double b_j;
  double c_i;
  double d;
  double d1;
  int b_loop_ub;
  int i;
  int i1;
  int i3;
  int i4;
  int i5;
  int i6;
  int loop_ub;
  int loop_ub_tmp;
  //  get_gravity(model);%get_gravity(model);
  //  variables that need to be differentiated:
  //  1. Xup (Xup{i} -> q{i})
  //  2. fvp (fvp{i} -> q{1:i}, qd{1:i})
  //  3. IC  (IC{i}  -> q{1:i})
  i = static_cast<int>(N);
  Xup.set_size(1, i);
  S.set_size(6, i);
  loop_ub_tmp = 6 * static_cast<int>(N);
  for (i1 = 0; i1 < loop_ub_tmp; i1++) {
    S[i1] = 0.0;
  }
  dXupdq.set_size(1, i);
  for (int b_i{0}; b_i < i; b_i++) {
    for (i1 = 0; i1 < 36; i1++) {
      Xup[b_i].f1[i1] = 0.0;
      dXupdq[b_i].f1[i1] = 0.0;
    }
  }
  for (int b_i{0}; b_i < i; b_i++) {
    //      switch jtype{i}
    //        case 'x'
    //          jt = 'Rx';
    //        case 'y'
    //          jt = 'Ry';
    //        case 'z'
    //          jt = 'Rz';
    //        case 'a'
    //          jt = '-Rx';
    //        case 'b'
    //          jt = '-Ry';
    //        case 'c'
    //          jt = '-Rz';
    //        otherwise
    //          error('Unrecognized joint type!');
    //      end
    d_jcalc(jtype[b_i].f1, q[b_i], XJ, dXJdq, ddXJddq, vJ);
    for (int i7{0}; i7 < 6; i7++) {
      (*(double(*)[6]) & S[6 * b_i])[i7] = vJ[i7];
    }
    for (i1 = 0; i1 < 6; i1++) {
      for (int i2{0}; i2 < 6; i2++) {
        d = 0.0;
        d1 = 0.0;
        for (i3 = 0; i3 < 6; i3++) {
          c_i = Xtree[b_i].f1[i3 + 6 * i2];
          i4 = i1 + 6 * i3;
          d += XJ[i4] * c_i;
          d1 += dXJdq[i4] * c_i;
        }
        i3 = i1 + 6 * i2;
        dXupdq[b_i].f1[i3] = d1;
        Xup[b_i].f1[i3] = d;
      }
    }
  }
  std::copy(&b_I[0], &b_I[2], &IC[0]);
  //  composite inertia calculation
  i1 = static_cast<int>(-((-1.0 - N) + 1.0));
  dICdq.set_size(1, i);
  if (static_cast<int>(-((-1.0 - N) + 1.0)) - 1 >= 0) {
    loop_ub = 36 * static_cast<int>(N);
  }
  for (int b_i{0}; b_i < i1; b_i++) {
    dICdq[dICdq.size(0) * (static_cast<int>(N - static_cast<double>(b_i)) - 1)]
        .f1.set_size(6, 6, static_cast<int>(N));
    for (int i2{0}; i2 < loop_ub; i2++) {
      dICdq[static_cast<int>(N - static_cast<double>(b_i)) - 1].f1[i2] = 0.0;
    }
  }
  for (int b_i{0}; b_i < i1; b_i++) {
    c_i = N - static_cast<double>(b_i);
    d = parent[static_cast<int>(c_i) - 1];
    if (d != 0.0) {
      for (int i2{0}; i2 < 6; i2++) {
        for (i3 = 0; i3 < 6; i3++) {
          d1 = 0.0;
          for (i4 = 0; i4 < 6; i4++) {
            d1 += Xup[static_cast<int>(c_i) - 1].f1[i4 + 6 * i2] *
                  IC[static_cast<int>(c_i) - 1].f1[i4 + 6 * i3];
          }
          dXJdq[i2 + 6 * i3] = d1;
        }
      }
      for (int i2{0}; i2 < 6; i2++) {
        for (i3 = 0; i3 < 6; i3++) {
          d1 = 0.0;
          for (i4 = 0; i4 < 6; i4++) {
            d1 += dXJdq[i2 + 6 * i4] *
                  Xup[static_cast<int>(c_i) - 1].f1[i4 + 6 * i3];
          }
          i4 = i2 + 6 * i3;
          IC[static_cast<int>(parent[static_cast<int>(c_i) - 1]) - 1].f1[i4] =
              IC[static_cast<int>(d) - 1].f1[i4] + d1;
        }
      }
      for (int j{0}; j < i1; j++) {
        b_j = N - static_cast<double>(j);
        if (c_i == b_j) {
          for (int i2{0}; i2 < 6; i2++) {
            for (i3 = 0; i3 < 6; i3++) {
              d = 0.0;
              d1 = 0.0;
              for (i4 = 0; i4 < 6; i4++) {
                loop_ub = i4 + 6 * i2;
                d += dXupdq[static_cast<int>(c_i) - 1].f1[loop_ub] *
                     IC[static_cast<int>(c_i) - 1].f1[i4 + 6 * i3];
                d1 += Xup[static_cast<int>(c_i) - 1].f1[loop_ub] *
                      dICdq[static_cast<int>(c_i) - 1]
                          .f1[(i4 + 6 * i3) + 36 * (static_cast<int>(b_j) - 1)];
              }
              loop_ub = i2 + 6 * i3;
              dXJdq[loop_ub] = d1;
              XJ[loop_ub] = d;
            }
            for (i3 = 0; i3 < 6; i3++) {
              d = 0.0;
              for (i4 = 0; i4 < 6; i4++) {
                d += XJ[i2 + 6 * i4] *
                     Xup[static_cast<int>(c_i) - 1].f1[i4 + 6 * i3];
              }
              ddXJddq[i2 + 6 * i3] =
                  dICdq[static_cast<int>(parent[static_cast<int>(c_i) - 1]) - 1]
                      .f1[(i2 + 6 * i3) + 36 * (static_cast<int>(b_j) - 1)] +
                  d;
            }
            for (i3 = 0; i3 < 6; i3++) {
              d = 0.0;
              for (i4 = 0; i4 < 6; i4++) {
                d += dXJdq[i2 + 6 * i4] *
                     Xup[static_cast<int>(c_i) - 1].f1[i4 + 6 * i3];
              }
              XJ[i2 + 6 * i3] = d;
            }
            for (i3 = 0; i3 < 6; i3++) {
              d = 0.0;
              for (i4 = 0; i4 < 6; i4++) {
                d += Xup[static_cast<int>(c_i) - 1].f1[i4 + 6 * i2] *
                     IC[static_cast<int>(c_i) - 1].f1[i4 + 6 * i3];
              }
              dXJdq[i2 + 6 * i3] = d;
            }
          }
          for (int i2{0}; i2 < 6; i2++) {
            for (i3 = 0; i3 < 6; i3++) {
              d = 0.0;
              for (i4 = 0; i4 < 6; i4++) {
                d += dXJdq[i2 + 6 * i4] *
                     dXupdq[static_cast<int>(c_i) - 1].f1[i4 + 6 * i3];
              }
              i4 = i2 + 6 * i3;
              dICdq[static_cast<int>(parent[static_cast<int>(c_i) - 1]) - 1]
                  .f1[(i2 + 6 * i3) + 36 * (static_cast<int>(b_j) - 1)] =
                  (ddXJddq[i4] + XJ[i4]) + d;
            }
          }
        } else {
          for (int i2{0}; i2 < 6; i2++) {
            for (i3 = 0; i3 < 6; i3++) {
              d = 0.0;
              for (i4 = 0; i4 < 6; i4++) {
                d += Xup[static_cast<int>(c_i) - 1].f1[i4 + 6 * i2] *
                     dICdq[static_cast<int>(c_i) - 1]
                         .f1[(i4 + 6 * i3) + 36 * (static_cast<int>(b_j) - 1)];
              }
              dXJdq[i2 + 6 * i3] = d;
            }
            for (i3 = 0; i3 < 6; i3++) {
              d = 0.0;
              for (i4 = 0; i4 < 6; i4++) {
                d += dXJdq[i2 + 6 * i4] *
                     Xup[static_cast<int>(c_i) - 1].f1[i4 + 6 * i3];
              }
              ddXJddq[i2 + 6 * i3] =
                  dICdq[static_cast<int>(parent[static_cast<int>(c_i) - 1]) - 1]
                      .f1[(i2 + 6 * i3) + 36 * (static_cast<int>(b_j) - 1)] +
                  d;
            }
          }
          for (int i2{0}; i2 < 6; i2++) {
            for (i3 = 0; i3 < 6; i3++) {
              dICdq[static_cast<int>(parent[static_cast<int>(c_i) - 1]) - 1]
                  .f1[(i3 + 6 * i2) + 36 * (static_cast<int>(b_j) - 1)] =
                  ddXJddq[i3 + 6 * i2];
            }
          }
        }
      }
    }
  }
  H.set_size(i, i);
  loop_ub = static_cast<int>(N) * static_cast<int>(N);
  for (i1 = 0; i1 < loop_ub; i1++) {
    H[i1] = 0.0;
  }
  dHdq.set_size(i, i, i);
  loop_ub *= static_cast<int>(N);
  for (i1 = 0; i1 < loop_ub; i1++) {
    dHdq[i1] = 0.0;
  }
  if (static_cast<int>(N) - 1 >= 0) {
    b_loop_ub = loop_ub_tmp;
    i5 = static_cast<int>(N);
    i6 = static_cast<int>(N);
  }
  for (int b_i{0}; b_i < i; b_i++) {
    for (i1 = 0; i1 < 6; i1++) {
      d = 0.0;
      for (int i2{0}; i2 < 6; i2++) {
        d += IC[b_i].f1[i1 + 6 * i2] * S[i2 + 6 * b_i];
      }
      vJ[i1] = d;
    }
    dfhdq.set_size(6, static_cast<int>(N));
    for (i1 = 0; i1 < b_loop_ub; i1++) {
      dfhdq[i1] = 0.0;
    }
    for (loop_ub = 0; loop_ub < i5; loop_ub++) {
      for (i1 = 0; i1 < 6; i1++) {
        d = 0.0;
        for (int i2{0}; i2 < 6; i2++) {
          d += dICdq[b_i].f1[(i1 + 6 * i2) + 36 * loop_ub] * S[i2 + 6 * b_i];
        }
        dfhdq[i1 + 6 * loop_ub] = d;
      }
    }
    c_i = 0.0;
    for (i1 = 0; i1 < 6; i1++) {
      c_i += S[i1 + 6 * b_i] * vJ[i1];
    }
    H[b_i + H.size(0) * b_i] = c_i + transmissionInertia[b_i];
    for (loop_ub = 0; loop_ub < i6; loop_ub++) {
      c_i = 0.0;
      for (i1 = 0; i1 < 6; i1++) {
        c_i += S[i1 + 6 * b_i] * dfhdq[i1 + 6 * loop_ub];
      }
      dHdq[(b_i + dHdq.size(0) * b_i) + dHdq.size(0) * dHdq.size(1) * loop_ub] =
          c_i;
    }
    b_j = static_cast<double>(b_i) + 1.0;
    int exitg1;
    do {
      exitg1 = 0;
      d = parent[static_cast<int>(b_j) - 1];
      if (d > 0.0) {
        double b_Xup[6];
        for (loop_ub = 0; loop_ub < i; loop_ub++) {
          if (static_cast<unsigned int>(loop_ub) + 1U ==
              static_cast<unsigned int>(b_j)) {
            double b_dXupdq[6];
            for (i1 = 0; i1 < 6; i1++) {
              d1 = 0.0;
              c_i = 0.0;
              for (int i2{0}; i2 < 6; i2++) {
                i3 = i2 + 6 * i1;
                d1 += dXupdq[static_cast<int>(b_j) - 1].f1[i3] * vJ[i2];
                c_i += Xup[static_cast<int>(b_j) - 1].f1[i3] *
                       dfhdq[i2 + 6 * loop_ub];
              }
              b_Xup[i1] = c_i;
              b_dXupdq[i1] = d1;
            }
            for (i1 = 0; i1 < 6; i1++) {
              dfhdq[i1 + 6 * loop_ub] = b_dXupdq[i1] + b_Xup[i1];
            }
          } else {
            for (i1 = 0; i1 < 6; i1++) {
              d1 = 0.0;
              for (int i2{0}; i2 < 6; i2++) {
                d1 += Xup[static_cast<int>(b_j) - 1].f1[i2 + 6 * i1] *
                      dfhdq[i2 + 6 * loop_ub];
              }
              b_Xup[i1] = d1;
            }
            for (i1 = 0; i1 < 6; i1++) {
              dfhdq[i1 + 6 * loop_ub] = b_Xup[i1];
            }
          }
        }
        for (i1 = 0; i1 < 6; i1++) {
          d1 = 0.0;
          for (int i2{0}; i2 < 6; i2++) {
            d1 += Xup[static_cast<int>(b_j) - 1].f1[i2 + 6 * i1] * vJ[i2];
          }
          b_Xup[i1] = d1;
        }
        b_j = d;
        c_i = 0.0;
        for (i1 = 0; i1 < 6; i1++) {
          d1 = b_Xup[i1];
          vJ[i1] = d1;
          c_i += S[i1 + 6 * (static_cast<int>(d) - 1)] * d1;
        }
        H[b_i + H.size(0) * (static_cast<int>(d) - 1)] = c_i;
        H[(static_cast<int>(d) + H.size(0) * b_i) - 1] =
            H[b_i + H.size(0) * (static_cast<int>(d) - 1)];
        for (loop_ub = 0; loop_ub < i; loop_ub++) {
          c_i = 0.0;
          for (i1 = 0; i1 < 6; i1++) {
            c_i +=
                S[i1 + 6 * (static_cast<int>(d) - 1)] * dfhdq[i1 + 6 * loop_ub];
          }
          dHdq[(b_i + dHdq.size(0) * (static_cast<int>(d) - 1)) +
               dHdq.size(0) * dHdq.size(1) * loop_ub] = c_i;
          dHdq[((static_cast<int>(d) + dHdq.size(0) * b_i) +
                dHdq.size(0) * dHdq.size(1) * loop_ub) -
               1] = dHdq[(b_i + dHdq.size(0) * (static_cast<int>(d) - 1)) +
                         dHdq.size(0) * dHdq.size(1) * loop_ub];
        }
      } else {
        exitg1 = 1;
      }
    } while (exitg1 == 0);
  }
}

// End of code generation (getdHdq_crb_coder_2pend.cpp)
