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

#pragma once

/* Include files */
#include "rtwtypes.h"
#include "emlrt.h"
#include "mex.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* Function Declarations */
void d_jcalc(const emlrtStack *sp, const char_T jtyp[2], real_T q,
             real_T Xj[36], real_T dXjdq[36], real_T ddXjddq[36], real_T S[6]);

/* End of code generation (d_jcalc.h) */
