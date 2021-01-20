/*
 * Academic License - for use in teaching, academic research, and meeting
 * course requirements at degree granting institutions only.  Not for
 * government, commercial, or other organizational use.
 *
 * d_jcalc.h
 *
 * Code generation for function 'd_jcalc'
 *
 */

#ifndef D_JCALC_H
#define D_JCALC_H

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
extern void d_jcalc(const emlrtStack *sp, const emxArray_char_T *jtyp, real_T q,
                    real_T Xj[36], real_T dXjdq[36], real_T ddXjddq[36], real_T
                    S[6]);

#endif

/* End of code generation (d_jcalc.h) */
