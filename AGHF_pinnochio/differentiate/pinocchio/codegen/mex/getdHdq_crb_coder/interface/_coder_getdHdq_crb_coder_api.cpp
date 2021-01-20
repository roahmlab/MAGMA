/*
 * Academic License - for use in teaching, academic research, and meeting
 * course requirements at degree granting institutions only.  Not for
 * government, commercial, or other organizational use.
 *
 * _coder_getdHdq_crb_coder_api.cpp
 *
 * Code generation for function '_coder_getdHdq_crb_coder_api'
 *
 */

/* Include files */
#include "rt_nonfinite.h"
#include "getdHdq_crb_coder.h"
#include "_coder_getdHdq_crb_coder_api.h"
#include "getdHdq_crb_coder_emxutil.h"
#include "getdHdq_crb_coder_data.h"

/* Variable Definitions */
static emlrtRTEInfo q_emlrtRTEI = { 1, /* lineNo */
  1,                                   /* colNo */
  "_coder_getdHdq_crb_coder_api",      /* fName */
  ""                                   /* pName */
};

/* Function Declarations */
static real_T b_emlrt_marshallIn(const emlrtStack *sp, const mxArray *u, const
  emlrtMsgIdentifier *parentId);
static const mxArray *b_emlrt_marshallOut(const emxArray_real_T *u);
static void c_emlrt_marshallIn(const emlrtStack *sp, const mxArray *jtype, const
  char_T *identifier, emxArray_cell_wrap_0 *y);
static void d_emlrt_marshallIn(const emlrtStack *sp, const mxArray *u, const
  emlrtMsgIdentifier *parentId, emxArray_cell_wrap_0 *y);
static void e_emlrt_marshallIn(const emlrtStack *sp, const mxArray *u, const
  emlrtMsgIdentifier *parentId, emxArray_char_T *y);
static real_T emlrt_marshallIn(const emlrtStack *sp, const mxArray *N, const
  char_T *identifier);
static const mxArray *emlrt_marshallOut(const emxArray_real_T *u);
static void f_emlrt_marshallIn(const emlrtStack *sp, const mxArray *Xtree, const
  char_T *identifier, emxArray_cell_wrap_1 *y);
static void g_emlrt_marshallIn(const emlrtStack *sp, const mxArray *u, const
  emlrtMsgIdentifier *parentId, emxArray_cell_wrap_1 *y);
static void h_emlrt_marshallIn(const emlrtStack *sp, const mxArray *u, const
  emlrtMsgIdentifier *parentId, real_T y[36]);
static void i_emlrt_marshallIn(const emlrtStack *sp, const mxArray *parent,
  const char_T *identifier, emxArray_real_T *y);
static void j_emlrt_marshallIn(const emlrtStack *sp, const mxArray *u, const
  emlrtMsgIdentifier *parentId, emxArray_real_T *y);
static void k_emlrt_marshallIn(const emlrtStack *sp, const mxArray
  *transmissionInertia, const char_T *identifier, emxArray_real_T *y);
static void l_emlrt_marshallIn(const emlrtStack *sp, const mxArray *u, const
  emlrtMsgIdentifier *parentId, emxArray_real_T *y);
static void m_emlrt_marshallIn(const emlrtStack *sp, const mxArray *q, const
  char_T *identifier, emxArray_real_T *y);
static void n_emlrt_marshallIn(const emlrtStack *sp, const mxArray *u, const
  emlrtMsgIdentifier *parentId, emxArray_real_T *y);
static real_T o_emlrt_marshallIn(const emlrtStack *sp, const mxArray *src, const
  emlrtMsgIdentifier *msgId);
static void p_emlrt_marshallIn(const emlrtStack *sp, const mxArray *src, const
  emlrtMsgIdentifier *msgId, emxArray_char_T *ret);
static void q_emlrt_marshallIn(const emlrtStack *sp, const mxArray *src, const
  emlrtMsgIdentifier *msgId, real_T ret[36]);
static void r_emlrt_marshallIn(const emlrtStack *sp, const mxArray *src, const
  emlrtMsgIdentifier *msgId, emxArray_real_T *ret);
static void s_emlrt_marshallIn(const emlrtStack *sp, const mxArray *src, const
  emlrtMsgIdentifier *msgId, emxArray_real_T *ret);

/* Function Definitions */
static real_T b_emlrt_marshallIn(const emlrtStack *sp, const mxArray *u, const
  emlrtMsgIdentifier *parentId)
{
  real_T y;
  y = o_emlrt_marshallIn(sp, emlrtAlias(u), parentId);
  emlrtDestroyArray(&u);
  return y;
}

static const mxArray *b_emlrt_marshallOut(const emxArray_real_T *u)
{
  const mxArray *y;
  const mxArray *m3;
  static const int32_T iv23[3] = { 0, 0, 0 };

  y = NULL;
  m3 = emlrtCreateNumericArray(3, iv23, mxDOUBLE_CLASS, mxREAL);
  emlrtMxSetData((mxArray *)m3, &u->data[0]);
  emlrtSetDimensions((mxArray *)m3, u->size, 3);
  emlrtAssign(&y, m3);
  return y;
}

static void c_emlrt_marshallIn(const emlrtStack *sp, const mxArray *jtype, const
  char_T *identifier, emxArray_cell_wrap_0 *y)
{
  emlrtMsgIdentifier thisId;
  thisId.fIdentifier = const_cast<const char *>(identifier);
  thisId.fParent = NULL;
  thisId.bParentIsCell = false;
  d_emlrt_marshallIn(sp, emlrtAlias(jtype), &thisId, y);
  emlrtDestroyArray(&jtype);
}

static void d_emlrt_marshallIn(const emlrtStack *sp, const mxArray *u, const
  emlrtMsgIdentifier *parentId, emxArray_cell_wrap_0 *y)
{
  emlrtMsgIdentifier thisId;
  int32_T iv19[2];
  static const boolean_T bv0[2] = { false, true };

  int32_T sizes[2];
  int32_T i7;
  char_T str[11];
  thisId.fParent = parentId;
  thisId.bParentIsCell = true;
  iv19[0] = 1;
  iv19[1] = -1;
  emlrtCheckVsCell(sp, parentId, u, 2U, iv19, *(boolean_T (*)[2])&bv0[0], sizes);
  i7 = y->size[0] * y->size[1];
  y->size[0] = sizes[0];
  y->size[1] = sizes[1];
  emxEnsureCapacity_cell_wrap_0(sp, y, i7, (emlrtRTEInfo *)NULL);
  for (i7 = 0; i7 < sizes[1]; i7++) {
    sprintf(&str[0], "%d", i7 + 1);
    thisId.fIdentifier = &str[0];
    e_emlrt_marshallIn(sp, emlrtAlias(emlrtGetCell(sp, parentId, u, i7)),
                       &thisId, y->data[i7].f1);
  }

  emlrtDestroyArray(&u);
}

static void e_emlrt_marshallIn(const emlrtStack *sp, const mxArray *u, const
  emlrtMsgIdentifier *parentId, emxArray_char_T *y)
{
  p_emlrt_marshallIn(sp, emlrtAlias(u), parentId, y);
  emlrtDestroyArray(&u);
}

static real_T emlrt_marshallIn(const emlrtStack *sp, const mxArray *N, const
  char_T *identifier)
{
  real_T y;
  emlrtMsgIdentifier thisId;
  thisId.fIdentifier = const_cast<const char *>(identifier);
  thisId.fParent = NULL;
  thisId.bParentIsCell = false;
  y = b_emlrt_marshallIn(sp, emlrtAlias(N), &thisId);
  emlrtDestroyArray(&N);
  return y;
}

static const mxArray *emlrt_marshallOut(const emxArray_real_T *u)
{
  const mxArray *y;
  const mxArray *m2;
  static const int32_T iv22[2] = { 0, 0 };

  y = NULL;
  m2 = emlrtCreateNumericArray(2, iv22, mxDOUBLE_CLASS, mxREAL);
  emlrtMxSetData((mxArray *)m2, &u->data[0]);
  emlrtSetDimensions((mxArray *)m2, u->size, 2);
  emlrtAssign(&y, m2);
  return y;
}

static void f_emlrt_marshallIn(const emlrtStack *sp, const mxArray *Xtree, const
  char_T *identifier, emxArray_cell_wrap_1 *y)
{
  emlrtMsgIdentifier thisId;
  thisId.fIdentifier = const_cast<const char *>(identifier);
  thisId.fParent = NULL;
  thisId.bParentIsCell = false;
  g_emlrt_marshallIn(sp, emlrtAlias(Xtree), &thisId, y);
  emlrtDestroyArray(&Xtree);
}

static void g_emlrt_marshallIn(const emlrtStack *sp, const mxArray *u, const
  emlrtMsgIdentifier *parentId, emxArray_cell_wrap_1 *y)
{
  emlrtMsgIdentifier thisId;
  int32_T iv20[2];
  static const boolean_T bv1[2] = { false, true };

  int32_T sizes[2];
  int32_T i8;
  char_T str[11];
  thisId.fParent = parentId;
  thisId.bParentIsCell = true;
  iv20[0] = 1;
  iv20[1] = -1;
  emlrtCheckVsCell(sp, parentId, u, 2U, iv20, *(boolean_T (*)[2])&bv1[0], sizes);
  i8 = y->size[0] * y->size[1];
  y->size[0] = sizes[0];
  y->size[1] = sizes[1];
  emxEnsureCapacity_cell_wrap_1(sp, y, i8, (emlrtRTEInfo *)NULL);
  for (i8 = 0; i8 < sizes[1]; i8++) {
    sprintf(&str[0], "%d", i8 + 1);
    thisId.fIdentifier = &str[0];
    h_emlrt_marshallIn(sp, emlrtAlias(emlrtGetCell(sp, parentId, u, i8)),
                       &thisId, y->data[i8].f1);
  }

  emlrtDestroyArray(&u);
}

static void h_emlrt_marshallIn(const emlrtStack *sp, const mxArray *u, const
  emlrtMsgIdentifier *parentId, real_T y[36])
{
  q_emlrt_marshallIn(sp, emlrtAlias(u), parentId, y);
  emlrtDestroyArray(&u);
}

static void i_emlrt_marshallIn(const emlrtStack *sp, const mxArray *parent,
  const char_T *identifier, emxArray_real_T *y)
{
  emlrtMsgIdentifier thisId;
  thisId.fIdentifier = const_cast<const char *>(identifier);
  thisId.fParent = NULL;
  thisId.bParentIsCell = false;
  j_emlrt_marshallIn(sp, emlrtAlias(parent), &thisId, y);
  emlrtDestroyArray(&parent);
}

static void j_emlrt_marshallIn(const emlrtStack *sp, const mxArray *u, const
  emlrtMsgIdentifier *parentId, emxArray_real_T *y)
{
  r_emlrt_marshallIn(sp, emlrtAlias(u), parentId, y);
  emlrtDestroyArray(&u);
}

static void k_emlrt_marshallIn(const emlrtStack *sp, const mxArray
  *transmissionInertia, const char_T *identifier, emxArray_real_T *y)
{
  emlrtMsgIdentifier thisId;
  thisId.fIdentifier = const_cast<const char *>(identifier);
  thisId.fParent = NULL;
  thisId.bParentIsCell = false;
  l_emlrt_marshallIn(sp, emlrtAlias(transmissionInertia), &thisId, y);
  emlrtDestroyArray(&transmissionInertia);
}

static void l_emlrt_marshallIn(const emlrtStack *sp, const mxArray *u, const
  emlrtMsgIdentifier *parentId, emxArray_real_T *y)
{
  emlrtMsgIdentifier thisId;
  int32_T iv21[2];
  static const boolean_T bv2[2] = { false, true };

  int32_T sizes[2];
  int32_T i9;
  char_T str[11];
  thisId.fParent = parentId;
  thisId.bParentIsCell = true;
  iv21[0] = 1;
  iv21[1] = -1;
  emlrtCheckVsCell(sp, parentId, u, 2U, iv21, *(boolean_T (*)[2])&bv2[0], sizes);
  i9 = y->size[0] * y->size[1];
  y->size[0] = sizes[0];
  y->size[1] = sizes[1];
  emxEnsureCapacity_real_T(sp, y, i9, (emlrtRTEInfo *)NULL);
  for (i9 = 0; i9 < sizes[1]; i9++) {
    sprintf(&str[0], "%d", i9 + 1);
    thisId.fIdentifier = &str[0];
    y->data[i9] = b_emlrt_marshallIn(sp, emlrtAlias(emlrtGetCell(sp, parentId, u,
      i9)), &thisId);
  }

  emlrtDestroyArray(&u);
}

static void m_emlrt_marshallIn(const emlrtStack *sp, const mxArray *q, const
  char_T *identifier, emxArray_real_T *y)
{
  emlrtMsgIdentifier thisId;
  thisId.fIdentifier = const_cast<const char *>(identifier);
  thisId.fParent = NULL;
  thisId.bParentIsCell = false;
  n_emlrt_marshallIn(sp, emlrtAlias(q), &thisId, y);
  emlrtDestroyArray(&q);
}

static void n_emlrt_marshallIn(const emlrtStack *sp, const mxArray *u, const
  emlrtMsgIdentifier *parentId, emxArray_real_T *y)
{
  s_emlrt_marshallIn(sp, emlrtAlias(u), parentId, y);
  emlrtDestroyArray(&u);
}

static real_T o_emlrt_marshallIn(const emlrtStack *sp, const mxArray *src, const
  emlrtMsgIdentifier *msgId)
{
  real_T ret;
  static const int32_T dims = 0;
  emlrtCheckBuiltInR2012b(sp, (const emlrtMsgIdentifier *)msgId, src, "double",
    false, 0U, (int32_T *)&dims);
  ret = *(real_T *)emlrtMxGetData(src);
  emlrtDestroyArray(&src);
  return ret;
}

static void p_emlrt_marshallIn(const emlrtStack *sp, const mxArray *src, const
  emlrtMsgIdentifier *msgId, emxArray_char_T *ret)
{
  static const int32_T dims[2] = { 1, -1 };

  const boolean_T bv3[2] = { false, true };

  int32_T iv24[2];
  int32_T i10;
  emlrtCheckVsBuiltInR2012b(sp, (const emlrtMsgIdentifier *)msgId, src, "char",
    false, 2U, *(int32_T (*)[2])&dims[0], (boolean_T *)&bv3[0], iv24);
  i10 = ret->size[0] * ret->size[1];
  ret->size[0] = iv24[0];
  ret->size[1] = iv24[1];
  emxEnsureCapacity_char_T(sp, ret, i10, (emlrtRTEInfo *)NULL);
  emlrtImportArrayR2015b(sp, src, ret->data, 1, false);
  emlrtDestroyArray(&src);
}

static void q_emlrt_marshallIn(const emlrtStack *sp, const mxArray *src, const
  emlrtMsgIdentifier *msgId, real_T ret[36])
{
  static const int32_T dims[2] = { 6, 6 };

  real_T (*r0)[36];
  int32_T i11;
  emlrtCheckBuiltInR2012b(sp, (const emlrtMsgIdentifier *)msgId, src, "double",
    false, 2U, *(int32_T (*)[2])&dims[0]);
  r0 = (real_T (*)[36])emlrtMxGetData(src);
  for (i11 = 0; i11 < 36; i11++) {
    ret[i11] = (*r0)[i11];
  }

  emlrtDestroyArray(&src);
}

static void r_emlrt_marshallIn(const emlrtStack *sp, const mxArray *src, const
  emlrtMsgIdentifier *msgId, emxArray_real_T *ret)
{
  static const int32_T dims[2] = { 1, -1 };

  const boolean_T bv4[2] = { false, true };

  int32_T iv25[2];
  int32_T i12;
  emlrtCheckVsBuiltInR2012b(sp, (const emlrtMsgIdentifier *)msgId, src, "double",
    false, 2U, *(int32_T (*)[2])&dims[0], (boolean_T *)&bv4[0], iv25);
  ret->allocatedSize = iv25[0] * iv25[1];
  i12 = ret->size[0] * ret->size[1];
  ret->size[0] = iv25[0];
  ret->size[1] = iv25[1];
  emxEnsureCapacity_real_T(sp, ret, i12, (emlrtRTEInfo *)NULL);
  ret->data = (real_T *)emlrtMxGetData(src);
  ret->canFreeData = false;
  emlrtDestroyArray(&src);
}

static void s_emlrt_marshallIn(const emlrtStack *sp, const mxArray *src, const
  emlrtMsgIdentifier *msgId, emxArray_real_T *ret)
{
  static const int32_T dims[2] = { -1, -1 };

  const boolean_T bv5[2] = { true, true };

  int32_T iv26[2];
  int32_T i13;
  emlrtCheckVsBuiltInR2012b(sp, (const emlrtMsgIdentifier *)msgId, src, "double",
    false, 2U, *(int32_T (*)[2])&dims[0], (boolean_T *)&bv5[0], iv26);
  ret->allocatedSize = iv26[0] * iv26[1];
  i13 = ret->size[0] * ret->size[1];
  ret->size[0] = iv26[0];
  ret->size[1] = iv26[1];
  emxEnsureCapacity_real_T(sp, ret, i13, (emlrtRTEInfo *)NULL);
  ret->data = (real_T *)emlrtMxGetData(src);
  ret->canFreeData = false;
  emlrtDestroyArray(&src);
}

void getdHdq_crb_coder_api(const mxArray * const prhs[8], int32_T nlhs, const
  mxArray *plhs[2])
{
  emxArray_cell_wrap_0 *jtype;
  emxArray_cell_wrap_1 *Xtree;
  emxArray_real_T *parent;
  emxArray_cell_wrap_1 *b_I;
  emxArray_real_T *transmissionInertia;
  emxArray_real_T *q;
  emxArray_real_T *qd;
  emxArray_real_T *H;
  emxArray_real_T *dHdq;
  real_T N;
  emlrtStack st = { NULL,              /* site */
    NULL,                              /* tls */
    NULL                               /* prev */
  };

  st.tls = emlrtRootTLSGlobal;
  emlrtHeapReferenceStackEnterFcnR2012b(&st);
  emxInit_cell_wrap_0(&st, &jtype, 2, &q_emlrtRTEI, true);
  emxInit_cell_wrap_1(&st, &Xtree, 2, &q_emlrtRTEI, true);
  emxInit_real_T(&st, &parent, 2, &q_emlrtRTEI, true);
  emxInit_cell_wrap_1(&st, &b_I, 2, &q_emlrtRTEI, true);
  emxInit_real_T(&st, &transmissionInertia, 2, &q_emlrtRTEI, true);
  emxInit_real_T(&st, &q, 2, &q_emlrtRTEI, true);
  emxInit_real_T(&st, &qd, 2, &q_emlrtRTEI, true);
  emxInit_real_T(&st, &H, 2, &q_emlrtRTEI, true);
  emxInit_real_T(&st, &dHdq, 3, &q_emlrtRTEI, true);

  /* Marshall function inputs */
  N = emlrt_marshallIn(&st, emlrtAliasP(prhs[0]), "N");
  c_emlrt_marshallIn(&st, emlrtAliasP(prhs[1]), "jtype", jtype);
  f_emlrt_marshallIn(&st, emlrtAliasP(prhs[2]), "Xtree", Xtree);
  parent->canFreeData = false;
  i_emlrt_marshallIn(&st, emlrtAlias(prhs[3]), "parent", parent);
  f_emlrt_marshallIn(&st, emlrtAliasP(prhs[4]), "I", b_I);
  k_emlrt_marshallIn(&st, emlrtAliasP(prhs[5]), "transmissionInertia",
                     transmissionInertia);
  q->canFreeData = false;
  m_emlrt_marshallIn(&st, emlrtAlias(prhs[6]), "q", q);
  qd->canFreeData = false;
  m_emlrt_marshallIn(&st, emlrtAlias(prhs[7]), "qd", qd);

  /* Invoke the target function */
  getdHdq_crb_coder(&st, N, jtype, Xtree, parent, b_I, transmissionInertia, q,
                    qd, H, dHdq);

  /* Marshall function outputs */
  H->canFreeData = false;
  plhs[0] = emlrt_marshallOut(H);
  emxFree_real_T(&H);
  emxFree_real_T(&qd);
  emxFree_real_T(&q);
  emxFree_real_T(&transmissionInertia);
  emxFree_cell_wrap_1(&b_I);
  emxFree_real_T(&parent);
  emxFree_cell_wrap_1(&Xtree);
  emxFree_cell_wrap_0(&jtype);
  if (nlhs > 1) {
    dHdq->canFreeData = false;
    plhs[1] = b_emlrt_marshallOut(dHdq);
  }

  emxFree_real_T(&dHdq);
  emlrtHeapReferenceStackLeaveFcnR2012b(&st);
}

/* End of code generation (_coder_getdHdq_crb_coder_api.cpp) */
