//
// Academic License - for use in teaching, academic research, and meeting
// course requirements at degree granting institutions only.  Not for
// government, commercial, or other organizational use.
//
// d_jcalc.h
//
// Code generation for function 'd_jcalc'
//

#ifndef D_JCALC_H
#define D_JCALC_H

// Include files
#include "rtwtypes.h"
#include <cstddef>
#include <cstdlib>

// Function Declarations
void d_jcalc(const char jtyp[2], double q, double Xj[36], double dXjdq[36],
             double ddXjddq[36], double S[6]);

#endif
// End of code generation (d_jcalc.h)
