/*
 * Academic License - for use in teaching, academic research, and meeting
 * course requirements at degree granting institutions only.  Not for
 * government, commercial, or other organizational use.
 *
 * getD_dot_crb_coder.h
 *
 * Code generation for function 'getD_dot_crb_coder'
 *
 */

#ifndef GETD_DOT_CRB_CODER_H
#define GETD_DOT_CRB_CODER_H

/* Include files */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "tmwtypes.h"
#include "mex.h"
#include "emlrt.h"
#include "rtwtypes.h"
#include "getD_dot_crb_coder_types.h"

/* Function Declarations */
extern void getD_dot_crb_coder(const emlrtStack *sp, real_T N, const
  emxArray_cell_wrap_0 *jtype, const emxArray_cell_wrap_1 *Xtree, const
  emxArray_real_T *parent, const emxArray_cell_wrap_1 *b_I, const
  emxArray_real_T *transmissionInertia, const emxArray_real_T *q, const
  emxArray_real_T *qd, emxArray_real_T *H, emxArray_real_T *H_dot);

#endif

/* End of code generation (getD_dot_crb_coder.h) */
