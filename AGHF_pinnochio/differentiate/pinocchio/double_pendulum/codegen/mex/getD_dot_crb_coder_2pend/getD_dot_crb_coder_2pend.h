/*
 * Academic License - for use in teaching, academic research, and meeting
 * course requirements at degree granting institutions only.  Not for
 * government, commercial, or other organizational use.
 *
 * getD_dot_crb_coder_2pend.h
 *
 * Code generation for function 'getD_dot_crb_coder_2pend'
 *
 */

#pragma once

/* Include files */
#include "getD_dot_crb_coder_2pend_types.h"
#include "rtwtypes.h"
#include "emlrt.h"
#include "mex.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* Function Declarations */
void getD_dot_crb_coder_2pend(const emlrtStack *sp, real_T N,
                              const cell_wrap_0 jtype[2],
                              const cell_wrap_1 Xtree[2],
                              const real_T parent[2], const cell_wrap_1 b_I[2],
                              const real_T transmissionInertia[2],
                              const real_T q[200], const real_T qd[200],
                              emxArray_real_T *H, emxArray_real_T *H_dot);

/* End of code generation (getD_dot_crb_coder_2pend.h) */
