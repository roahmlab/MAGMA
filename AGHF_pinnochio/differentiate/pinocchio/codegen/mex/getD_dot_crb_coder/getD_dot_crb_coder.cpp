/*
 * Academic License - for use in teaching, academic research, and meeting
 * course requirements at degree granting institutions only.  Not for
 * government, commercial, or other organizational use.
 *
 * getD_dot_crb_coder.cpp
 *
 * Code generation for function 'getD_dot_crb_coder'
 *
 */

/* Include files */
#include "mwmathutil.h"
#include "rt_nonfinite.h"
#include "getD_dot_crb_coder.h"
#include "getD_dot_crb_coder_emxutil.h"
#include "getD_dot_crb_coder_qi.h"
#include "getD_dot_crb_coder_data.h"

/* Variable Definitions */
static emlrtRSInfo emlrtRSI = { 12,    /* lineNo */
  "getD_dot_crb_coder",                /* fcnName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder.m"/* pathName */
};

static emlrtRTEInfo emlrtRTEI = { 6,   /* lineNo */
  5,                                   /* colNo */
  "getD_dot_crb_coder",                /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder.m"/* pName */
};

static emlrtRTEInfo b_emlrtRTEI = { 8, /* lineNo */
  5,                                   /* colNo */
  "getD_dot_crb_coder",                /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder.m"/* pName */
};

static emlrtRTEInfo c_emlrtRTEI = { 12,/* lineNo */
  100,                                 /* colNo */
  "getD_dot_crb_coder",                /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder.m"/* pName */
};

static emlrtRTEInfo d_emlrtRTEI = { 12,/* lineNo */
  108,                                 /* colNo */
  "getD_dot_crb_coder",                /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder.m"/* pName */
};

static emlrtRTEInfo e_emlrtRTEI = { 1, /* lineNo */
  22,                                  /* colNo */
  "getD_dot_crb_coder",                /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder.m"/* pName */
};

static emlrtBCInfo emlrtBCI = { -1,    /* iFirst */
  -1,                                  /* iLast */
  12,                                  /* lineNo */
  104,                                 /* colNo */
  "q",                                 /* aName */
  "getD_dot_crb_coder",                /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo b_emlrtBCI = { -1,  /* iFirst */
  -1,                                  /* iLast */
  12,                                  /* lineNo */
  113,                                 /* colNo */
  "qd",                                /* aName */
  "getD_dot_crb_coder",                /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtBCInfo c_emlrtBCI = { -1,  /* iFirst */
  -1,                                  /* iLast */
  13,                                  /* lineNo */
  15,                                  /* colNo */
  "H",                                 /* aName */
  "getD_dot_crb_coder",                /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtECInfo emlrtECI = { -1,    /* nDims */
  13,                                  /* lineNo */
  9,                                   /* colNo */
  "getD_dot_crb_coder",                /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder.m"/* pName */
};

static emlrtBCInfo d_emlrtBCI = { -1,  /* iFirst */
  -1,                                  /* iLast */
  14,                                  /* lineNo */
  19,                                  /* colNo */
  "H_dot",                             /* aName */
  "getD_dot_crb_coder",                /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder.m",/* pName */
  0                                    /* checkKind */
};

static emlrtECInfo b_emlrtECI = { -1,  /* nDims */
  14,                                  /* lineNo */
  9,                                   /* colNo */
  "getD_dot_crb_coder",                /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder.m"/* pName */
};

static emlrtDCInfo emlrtDCI = { 6,     /* lineNo */
  15,                                  /* colNo */
  "getD_dot_crb_coder",                /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder.m",/* pName */
  1                                    /* checkKind */
};

static emlrtDCInfo b_emlrtDCI = { 6,   /* lineNo */
  15,                                  /* colNo */
  "getD_dot_crb_coder",                /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder.m",/* pName */
  4                                    /* checkKind */
};

static emlrtDCInfo c_emlrtDCI = { 6,   /* lineNo */
  17,                                  /* colNo */
  "getD_dot_crb_coder",                /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder.m",/* pName */
  1                                    /* checkKind */
};

static emlrtDCInfo d_emlrtDCI = { 8,   /* lineNo */
  19,                                  /* colNo */
  "getD_dot_crb_coder",                /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder.m",/* pName */
  1                                    /* checkKind */
};

static emlrtDCInfo e_emlrtDCI = { 8,   /* lineNo */
  21,                                  /* colNo */
  "getD_dot_crb_coder",                /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder.m",/* pName */
  1                                    /* checkKind */
};

static emlrtDCInfo f_emlrtDCI = { 6,   /* lineNo */
  5,                                   /* colNo */
  "getD_dot_crb_coder",                /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder.m",/* pName */
  1                                    /* checkKind */
};

static emlrtDCInfo g_emlrtDCI = { 8,   /* lineNo */
  5,                                   /* colNo */
  "getD_dot_crb_coder",                /* fName */
  "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/pinocchio/getD_dot_crb_coder.m",/* pName */
  1                                    /* checkKind */
};

/* Function Definitions */
void getD_dot_crb_coder(const emlrtStack *sp, real_T N, const
  emxArray_cell_wrap_0 *jtype, const emxArray_cell_wrap_1 *Xtree, const
  emxArray_real_T *parent, const emxArray_cell_wrap_1 *b_I, const
  emxArray_real_T *transmissionInertia, const emxArray_real_T *q, const
  emxArray_real_T *qd, emxArray_real_T *H, emxArray_real_T *H_dot)
{
  int32_T i0;
  int32_T loop_ub;
  emxArray_real_T *H_qi;
  emxArray_real_T *unusedU0;
  emxArray_real_T *H_dot_qi;
  emxArray_real_T *b_q;
  emxArray_real_T *b_qd;
  int32_T i;
  int32_T i1;
  int32_T i2;
  int32_T iv0[2];
  int32_T b_loop_ub;
  emlrtStack st;
  st.prev = sp;
  st.tls = sp->tls;
  emlrtHeapReferenceStackEnterFcnR2012b(sp);

  /* get number of q's to evaluate H_dot on */
  i0 = H->size[0] * H->size[1] * H->size[2];
  if (!(N >= 0.0)) {
    emlrtNonNegativeCheckR2012b(N, &b_emlrtDCI, sp);
  }

  if (N != static_cast<int32_T>(muDoubleScalarFloor(N))) {
    emlrtIntegerCheckR2012b(N, &emlrtDCI, sp);
  }

  H->size[0] = static_cast<int32_T>(N);
  if (N != static_cast<int32_T>(muDoubleScalarFloor(N))) {
    emlrtIntegerCheckR2012b(N, &c_emlrtDCI, sp);
  }

  H->size[1] = static_cast<int32_T>(N);
  H->size[2] = q->size[1];
  emxEnsureCapacity_real_T(sp, H, i0, &emlrtRTEI);
  if (N != static_cast<int32_T>(muDoubleScalarFloor(N))) {
    emlrtIntegerCheckR2012b(N, &f_emlrtDCI, sp);
  }

  loop_ub = static_cast<int32_T>(N) * static_cast<int32_T>(N) * q->size[1];
  for (i0 = 0; i0 < loop_ub; i0++) {
    H->data[i0] = 0.0;
  }

  /*      dHdq = zeros(N,N,N,qpoints); */
  i0 = H_dot->size[0] * H_dot->size[1] * H_dot->size[2];
  if (N != static_cast<int32_T>(muDoubleScalarFloor(N))) {
    emlrtIntegerCheckR2012b(N, &d_emlrtDCI, sp);
  }

  H_dot->size[0] = static_cast<int32_T>(N);
  if (N != static_cast<int32_T>(muDoubleScalarFloor(N))) {
    emlrtIntegerCheckR2012b(N, &e_emlrtDCI, sp);
  }

  H_dot->size[1] = static_cast<int32_T>(N);
  H_dot->size[2] = q->size[1];
  emxEnsureCapacity_real_T(sp, H_dot, i0, &b_emlrtRTEI);
  if (N != static_cast<int32_T>(muDoubleScalarFloor(N))) {
    emlrtIntegerCheckR2012b(N, &g_emlrtDCI, sp);
  }

  loop_ub = static_cast<int32_T>(N) * static_cast<int32_T>(N) * q->size[1];
  for (i0 = 0; i0 < loop_ub; i0++) {
    H_dot->data[i0] = 0.0;
  }

  /* loop through them and obtain H_dot for each of them  */
  i0 = q->size[1];
  emxInit_real_T(sp, &H_qi, 2, &e_emlrtRTEI, true);
  emxInit_real_T(sp, &unusedU0, 3, &e_emlrtRTEI, true);
  emxInit_real_T(sp, &H_dot_qi, 2, &e_emlrtRTEI, true);
  emxInit_real_T(sp, &b_q, 1, &c_emlrtRTEI, true);
  emxInit_real_T(sp, &b_qd, 1, &d_emlrtRTEI, true);
  for (i = 0; i < i0; i++) {
    loop_ub = q->size[0];
    i1 = q->size[1];
    i2 = 1 + i;
    if ((i2 < 1) || (i2 > i1)) {
      emlrtDynamicBoundsCheckR2012b(i2, 1, i1, &emlrtBCI, sp);
    }

    i1 = b_q->size[0];
    b_q->size[0] = loop_ub;
    emxEnsureCapacity_real_T(sp, b_q, i1, &c_emlrtRTEI);
    for (i1 = 0; i1 < loop_ub; i1++) {
      b_q->data[i1] = q->data[i1 + q->size[0] * (i2 - 1)];
    }

    loop_ub = qd->size[0];
    i1 = qd->size[1];
    i2 = 1 + i;
    if ((i2 < 1) || (i2 > i1)) {
      emlrtDynamicBoundsCheckR2012b(i2, 1, i1, &b_emlrtBCI, sp);
    }

    i1 = b_qd->size[0];
    b_qd->size[0] = loop_ub;
    emxEnsureCapacity_real_T(sp, b_qd, i1, &d_emlrtRTEI);
    for (i1 = 0; i1 < loop_ub; i1++) {
      b_qd->data[i1] = qd->data[i1 + qd->size[0] * (i2 - 1)];
    }

    st.site = &emlrtRSI;
    getD_dot_crb_coder_qi(&st, N, jtype, Xtree, parent, b_I, transmissionInertia,
                          b_q, b_qd, H_qi, unusedU0, H_dot_qi);
    i1 = H->size[2];
    i2 = 1 + i;
    if ((i2 < 1) || (i2 > i1)) {
      emlrtDynamicBoundsCheckR2012b(i2, 1, i1, &c_emlrtBCI, sp);
    }

    i1 = H->size[0];
    i2 = H->size[1];
    iv0[0] = i1;
    iv0[1] = i2;
    emlrtSubAssignSizeCheckR2012b(&iv0[0], 2, &(*(int32_T (*)[2])H_qi->size)[0],
      2, &emlrtECI, sp);
    loop_ub = H_qi->size[1];
    for (i1 = 0; i1 < loop_ub; i1++) {
      b_loop_ub = H_qi->size[0];
      for (i2 = 0; i2 < b_loop_ub; i2++) {
        H->data[(i2 + H->size[0] * i1) + H->size[0] * H->size[1] * i] =
          H_qi->data[i2 + H_qi->size[0] * i1];
      }
    }

    i1 = H_dot->size[2];
    i2 = 1 + i;
    if ((i2 < 1) || (i2 > i1)) {
      emlrtDynamicBoundsCheckR2012b(i2, 1, i1, &d_emlrtBCI, sp);
    }

    i1 = H_dot->size[0];
    i2 = H_dot->size[1];
    iv0[0] = i1;
    iv0[1] = i2;
    emlrtSubAssignSizeCheckR2012b(&iv0[0], 2, &(*(int32_T (*)[2])H_dot_qi->size)
      [0], 2, &b_emlrtECI, sp);
    loop_ub = H_dot_qi->size[1];
    for (i1 = 0; i1 < loop_ub; i1++) {
      b_loop_ub = H_dot_qi->size[0];
      for (i2 = 0; i2 < b_loop_ub; i2++) {
        H_dot->data[(i2 + H_dot->size[0] * i1) + H_dot->size[0] * H_dot->size[1]
          * i] = H_dot_qi->data[i2 + H_dot_qi->size[0] * i1];
      }
    }

    if (*emlrtBreakCheckR2012bFlagVar != 0) {
      emlrtBreakCheckR2012b(sp);
    }
  }

  emxFree_real_T(&b_qd);
  emxFree_real_T(&b_q);
  emxFree_real_T(&H_dot_qi);
  emxFree_real_T(&unusedU0);
  emxFree_real_T(&H_qi);
  emlrtHeapReferenceStackLeaveFcnR2012b(sp);
}

/* End of code generation (getD_dot_crb_coder.cpp) */
