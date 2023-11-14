/*
 * Academic License - for use in teaching, academic research, and meeting
 * course requirements at degree granting institutions only.  Not for
 * government, commercial, or other organizational use.
 *
 * getD_dot_crb_coder_2pend.c
 *
 * Code generation for function 'getD_dot_crb_coder_2pend'
 *
 */

/* Include files */
#include "getD_dot_crb_coder_2pend.h"
#include "d_jcalc.h"
#include "getD_dot_crb_coder_2pend_data.h"
#include "getD_dot_crb_coder_2pend_emxutil.h"
#include "getD_dot_crb_coder_2pend_qi.h"
#include "getD_dot_crb_coder_2pend_types.h"
#include "rt_nonfinite.h"
#include "mwmathutil.h"
#include <string.h>

/* Variable Definitions */
static emlrtRSInfo emlrtRSI = {
    12,                         /* lineNo */
    "getD_dot_crb_coder_2pend", /* fcnName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend.m" /* pathName */
};

static emlrtRSInfo b_emlrtRSI = {
    57,                            /* lineNo */
    "getD_dot_crb_coder_2pend_qi", /* fcnName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m" /* pathName */
};

static emlrtECInfo emlrtECI = {
    -1,                         /* nDims */
    13,                         /* lineNo */
    9,                          /* colNo */
    "getD_dot_crb_coder_2pend", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend.m" /* pName */
};

static emlrtECInfo b_emlrtECI = {
    -1,                         /* nDims */
    14,                         /* lineNo */
    9,                          /* colNo */
    "getD_dot_crb_coder_2pend", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend.m" /* pName */
};

static emlrtRTEInfo emlrtRTEI = {
    24,                            /* lineNo */
    9,                             /* colNo */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m" /* pName */
};

static emlrtRTEInfo b_emlrtRTEI = {
    38,                            /* lineNo */
    9,                             /* colNo */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m" /* pName */
};

static emlrtBCInfo emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    61,                            /* lineNo */
    12,                            /* colNo */
    "S",                           /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtBCInfo b_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    70,                            /* lineNo */
    28,                            /* colNo */
    "S",                           /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtBCInfo c_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    70,                            /* lineNo */
    15,                            /* colNo */
    "dvdx{i}",                     /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtDCInfo emlrtDCI = {
    73,                            /* lineNo */
    21,                            /* colNo */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    1                                                          /* checkKind */
};

static emlrtRTEInfo c_emlrtRTEI = {
    76,                            /* lineNo */
    13,                            /* colNo */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m" /* pName */
};

static emlrtDCInfo b_emlrtDCI = {
    78,                            /* lineNo */
    36,                            /* colNo */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    1                                                          /* checkKind */
};

static emlrtDCInfo c_emlrtDCI = {
    78,                            /* lineNo */
    61,                            /* colNo */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    1                                                          /* checkKind */
};

static emlrtBCInfo d_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    78,                            /* lineNo */
    74,                            /* colNo */
    "dvdx{parent(i)}",             /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtBCInfo e_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    78,                            /* lineNo */
    19,                            /* colNo */
    "dvdx{i}",                     /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtDCInfo d_emlrtDCI = {
    79,                            /* lineNo */
    40,                            /* colNo */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    1                                                          /* checkKind */
};

static emlrtBCInfo f_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    79,                            /* lineNo */
    53,                            /* colNo */
    "dvdx{parent(i)}",             /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtBCInfo g_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    79,                            /* lineNo */
    66,                            /* colNo */
    "S",                           /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtBCInfo h_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    79,                            /* lineNo */
    19,                            /* colNo */
    "dvdx{i}",                     /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtDCInfo e_emlrtDCI = {
    81,                            /* lineNo */
    36,                            /* colNo */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    1                                                          /* checkKind */
};

static emlrtBCInfo i_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    81,                            /* lineNo */
    49,                            /* colNo */
    "dvdx{parent(i)}",             /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtDCInfo f_emlrtDCI = {
    82,                            /* lineNo */
    40,                            /* colNo */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    1                                                          /* checkKind */
};

static emlrtBCInfo j_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    82,                            /* lineNo */
    53,                            /* colNo */
    "dvdx{parent(i)}",             /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtRTEInfo d_emlrtRTEI = {
    97,                            /* lineNo */
    9,                             /* colNo */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m" /* pName */
};

static emlrtRTEInfo e_emlrtRTEI = {
    103,                           /* lineNo */
    9,                             /* colNo */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m" /* pName */
};

static emlrtRTEInfo f_emlrtRTEI = {
    108,                           /* lineNo */
    13,                            /* colNo */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m" /* pName */
};

static emlrtDCInfo g_emlrtDCI = {
    110,                           /* lineNo */
    45,                            /* colNo */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    1                                                          /* checkKind */
};

static emlrtBCInfo k_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    110,                           /* lineNo */
    60,                            /* colNo */
    "dICdq{parent(i)}",            /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtBCInfo l_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    110,                           /* lineNo */
    112,                           /* colNo */
    "dICdq{i}",                    /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtDCInfo h_emlrtDCI = {
    110,                           /* lineNo */
    19,                            /* colNo */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    1                                                          /* checkKind */
};

static emlrtBCInfo m_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    110,                           /* lineNo */
    34,                            /* colNo */
    "dICdq{parent(i)}",            /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtDCInfo i_emlrtDCI = {
    112,                           /* lineNo */
    45,                            /* colNo */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    1                                                          /* checkKind */
};

static emlrtBCInfo n_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    112,                           /* lineNo */
    60,                            /* colNo */
    "dICdq{parent(i)}",            /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtBCInfo o_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    112,                           /* lineNo */
    86,                            /* colNo */
    "dICdq{i}",                    /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtDCInfo j_emlrtDCI = {
    112,                           /* lineNo */
    19,                            /* colNo */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    1                                                          /* checkKind */
};

static emlrtBCInfo p_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    112,                           /* lineNo */
    34,                            /* colNo */
    "dICdq{parent(i)}",            /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtRTEInfo g_emlrtRTEI = {
    123,                           /* lineNo */
    9,                             /* colNo */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m" /* pName */
};

static emlrtBCInfo q_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    124,                           /* lineNo */
    20,                            /* colNo */
    "S",                           /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtRTEInfo h_emlrtRTEI = {
    129,                           /* lineNo */
    11,                            /* colNo */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m" /* pName */
};

static emlrtBCInfo r_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    130,                           /* lineNo */
    31,                            /* colNo */
    "dICdq{i}",                    /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtBCInfo s_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    130,                           /* lineNo */
    40,                            /* colNo */
    "S",                           /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtBCInfo t_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    135,                           /* lineNo */
    16,                            /* colNo */
    "S",                           /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtRTEInfo i_emlrtRTEI = {
    138,                           /* lineNo */
    11,                            /* colNo */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m" /* pName */
};

static emlrtBCInfo u_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    139,                           /* lineNo */
    23,                            /* colNo */
    "S",                           /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtBCInfo v_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    139,                           /* lineNo */
    37,                            /* colNo */
    "dfhdq",                       /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtRTEInfo j_emlrtRTEI = {
    145,                           /* lineNo */
    13,                            /* colNo */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m" /* pName */
};

static emlrtBCInfo w_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    147,                           /* lineNo */
    58,                            /* colNo */
    "dfhdq",                       /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtBCInfo x_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    147,                           /* lineNo */
    17,                            /* colNo */
    "dfhdq",                       /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtBCInfo y_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    149,                           /* lineNo */
    40,                            /* colNo */
    "dfhdq",                       /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtDCInfo k_emlrtDCI = {
    156,                           /* lineNo */
    18,                            /* colNo */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    1                                                          /* checkKind */
};

static emlrtBCInfo ab_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    156,                           /* lineNo */
    18,                            /* colNo */
    "S",                           /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtRTEInfo k_emlrtRTEI = {
    160,                           /* lineNo */
    13,                            /* colNo */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m" /* pName */
};

static emlrtBCInfo bb_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    161,                           /* lineNo */
    25,                            /* colNo */
    "S",                           /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtBCInfo cb_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    161,                           /* lineNo */
    39,                            /* colNo */
    "dfhdq",                       /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtRTEInfo l_emlrtRTEI = {
    171,                           /* lineNo */
    10,                            /* colNo */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m" /* pName */
};

static emlrtBCInfo db_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    172,                           /* lineNo */
    25,                            /* colNo */
    "dHdq",                        /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtBCInfo eb_emlrtBCI = {
    1,                             /* iFirst */
    2,                             /* iLast */
    172,                           /* lineNo */
    32,                            /* colNo */
    "qd",                          /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtECInfo c_emlrtECI = {
    1,                             /* nDims */
    173,                           /* lineNo */
    13,                            /* colNo */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m" /* pName */
};

static emlrtECInfo d_emlrtECI = {
    2,                             /* nDims */
    173,                           /* lineNo */
    13,                            /* colNo */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m" /* pName */
};

static emlrtBCInfo fb_emlrtBCI = {
    0,                             /* iFirst */
    1,                             /* iLast */
    56,                            /* lineNo */
    14,                            /* colNo */
    "jtype",                       /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtBCInfo gb_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    105,                           /* lineNo */
    41,                            /* colNo */
    "Xup",                         /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtBCInfo hb_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    73,                            /* lineNo */
    16,                            /* colNo */
    "Xup",                         /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtBCInfo ib_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    73,                            /* lineNo */
    21,                            /* colNo */
    "v",                           /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtBCInfo jb_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    70,                            /* lineNo */
    10,                            /* colNo */
    "dvdx",                        /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtBCInfo kb_emlrtBCI = {
    0,                             /* iFirst */
    1,                             /* iLast */
    124,                           /* lineNo */
    11,                            /* colNo */
    "IC",                          /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtBCInfo lb_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    112,                           /* lineNo */
    45,                            /* colNo */
    "dICdq",                       /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtBCInfo mb_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    110,                           /* lineNo */
    45,                            /* colNo */
    "dICdq",                       /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtBCInfo nb_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    112,                           /* lineNo */
    79,                            /* colNo */
    "dICdq",                       /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtBCInfo ob_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    110,                           /* lineNo */
    72,                            /* colNo */
    "dXupdq",                      /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtBCInfo pb_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    112,                           /* lineNo */
    69,                            /* colNo */
    "Xup",                         /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtBCInfo qb_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    81,                            /* lineNo */
    36,                            /* colNo */
    "dvdx",                        /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtBCInfo rb_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    78,                            /* lineNo */
    61,                            /* colNo */
    "dvdx",                        /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtBCInfo sb_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    110,                           /* lineNo */
    105,                           /* colNo */
    "dICdq",                       /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtBCInfo tb_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    110,                           /* lineNo */
    95,                            /* colNo */
    "Xup",                         /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtBCInfo ub_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    81,                            /* lineNo */
    28,                            /* colNo */
    "Xup",                         /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtBCInfo vb_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    78,                            /* lineNo */
    14,                            /* colNo */
    "dvdx",                        /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtBCInfo wb_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    78,                            /* lineNo */
    31,                            /* colNo */
    "dXupdq",                      /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtBCInfo xb_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    78,                            /* lineNo */
    36,                            /* colNo */
    "v",                           /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtBCInfo yb_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    78,                            /* lineNo */
    53,                            /* colNo */
    "Xup",                         /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtBCInfo ac_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    112,                           /* lineNo */
    19,                            /* colNo */
    "dICdq",                       /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtBCInfo bc_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    112,                           /* lineNo */
    93,                            /* colNo */
    "Xup",                         /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtBCInfo cc_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    82,                            /* lineNo */
    40,                            /* colNo */
    "dvdx",                        /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtBCInfo dc_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    79,                            /* lineNo */
    40,                            /* colNo */
    "dvdx",                        /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtBCInfo ec_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    82,                            /* lineNo */
    32,                            /* colNo */
    "Xup",                         /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtBCInfo fc_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    79,                            /* lineNo */
    14,                            /* colNo */
    "dvdx",                        /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtBCInfo gc_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    79,                            /* lineNo */
    32,                            /* colNo */
    "Xup",                         /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtBCInfo hc_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    130,                           /* lineNo */
    24,                            /* colNo */
    "dICdq",                       /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtBCInfo ic_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    110,                           /* lineNo */
    19,                            /* colNo */
    "dICdq",                       /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtBCInfo jc_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    110,                           /* lineNo */
    86,                            /* colNo */
    "Xup",                         /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtBCInfo kc_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    110,                           /* lineNo */
    119,                           /* colNo */
    "Xup",                         /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtBCInfo lc_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    110,                           /* lineNo */
    145,                           /* colNo */
    "dXupdq",                      /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtBCInfo mc_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    154,                           /* lineNo */
    14,                            /* colNo */
    "Xup",                         /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtBCInfo nc_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    149,                           /* lineNo */
    26,                            /* colNo */
    "Xup",                         /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtBCInfo oc_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    147,                           /* lineNo */
    29,                            /* colNo */
    "dXupdq",                      /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtBCInfo pc_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    147,                           /* lineNo */
    44,                            /* colNo */
    "Xup",                         /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtBCInfo qc_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    81,                            /* lineNo */
    19,                            /* colNo */
    "dvdx{i}",                     /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtBCInfo rc_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    81,                            /* lineNo */
    14,                            /* colNo */
    "dvdx",                        /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtBCInfo sc_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    130,                           /* lineNo */
    13,                            /* colNo */
    "dfhdq",                       /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtBCInfo tc_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    82,                            /* lineNo */
    19,                            /* colNo */
    "dvdx{i}",                     /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtBCInfo uc_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    82,                            /* lineNo */
    14,                            /* colNo */
    "dvdx",                        /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtBCInfo vc_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    149,                           /* lineNo */
    17,                            /* colNo */
    "dfhdq",                       /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtBCInfo wc_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    57,                            /* lineNo */
    29,                            /* colNo */
    "S",                           /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtDCInfo l_emlrtDCI = {
    17,                            /* lineNo */
    19,                            /* colNo */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    1                                                          /* checkKind */
};

static emlrtBCInfo xc_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    29,                            /* lineNo */
    10,                            /* colNo */
    "dvdx",                        /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtBCInfo yc_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    30,                            /* lineNo */
    12,                            /* colNo */
    "dfvpdx",                      /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtBCInfo ad_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    98,                            /* lineNo */
    11,                            /* colNo */
    "dICdq",                       /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtDCInfo m_emlrtDCI = {
    169,                           /* lineNo */
    15,                            /* colNo */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    1                                                          /* checkKind */
};

static emlrtDCInfo n_emlrtDCI = {
    169,                           /* lineNo */
    17,                            /* colNo */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    1                                                          /* checkKind */
};

static emlrtDCInfo o_emlrtDCI = {
    14,                            /* lineNo */
    14,                            /* colNo */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    1                                                          /* checkKind */
};

static emlrtDCInfo p_emlrtDCI = {
    6,                          /* lineNo */
    15,                         /* colNo */
    "getD_dot_crb_coder_2pend", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend.m", /* pName */
    1                                                       /* checkKind */
};

static emlrtDCInfo q_emlrtDCI = {
    6,                          /* lineNo */
    15,                         /* colNo */
    "getD_dot_crb_coder_2pend", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend.m", /* pName */
    4                                                       /* checkKind */
};

static emlrtDCInfo r_emlrtDCI = {
    6,                          /* lineNo */
    17,                         /* colNo */
    "getD_dot_crb_coder_2pend", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend.m", /* pName */
    1                                                       /* checkKind */
};

static emlrtDCInfo s_emlrtDCI = {
    8,                          /* lineNo */
    19,                         /* colNo */
    "getD_dot_crb_coder_2pend", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend.m", /* pName */
    1                                                       /* checkKind */
};

static emlrtDCInfo t_emlrtDCI = {
    8,                          /* lineNo */
    21,                         /* colNo */
    "getD_dot_crb_coder_2pend", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend.m", /* pName */
    1                                                       /* checkKind */
};

static emlrtDCInfo u_emlrtDCI = {
    17,                            /* lineNo */
    1,                             /* colNo */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    1                                                          /* checkKind */
};

static emlrtBCInfo bd_emlrtBCI = {
    -1,                         /* iFirst */
    -1,                         /* iLast */
    12,                         /* lineNo */
    9,                          /* colNo */
    "dvdx",                     /* aName */
    "getD_dot_crb_coder_2pend", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend.m", /* pName */
    0                                                       /* checkKind */
};

static emlrtBCInfo cd_emlrtBCI = {
    -1,                         /* iFirst */
    -1,                         /* iLast */
    12,                         /* lineNo */
    9,                          /* colNo */
    "dfvpdx",                   /* aName */
    "getD_dot_crb_coder_2pend", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend.m", /* pName */
    0                                                       /* checkKind */
};

static emlrtBCInfo dd_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    25,                            /* lineNo */
    5,                             /* colNo */
    "Xup",                         /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtBCInfo ed_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    26,                            /* lineNo */
    5,                             /* colNo */
    "v",                           /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtBCInfo fd_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    27,                            /* lineNo */
    5,                             /* colNo */
    "fvp",                         /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtBCInfo gd_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    28,                            /* lineNo */
    5,                             /* colNo */
    "dXupdq",                      /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtDCInfo v_emlrtDCI = {
    29,                            /* lineNo */
    21,                            /* colNo */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    1                                                          /* checkKind */
};

static emlrtBCInfo hd_emlrtBCI = {
    -1,                         /* iFirst */
    -1,                         /* iLast */
    12,                         /* lineNo */
    9,                          /* colNo */
    "dICdq",                    /* aName */
    "getD_dot_crb_coder_2pend", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend.m", /* pName */
    0                                                       /* checkKind */
};

static emlrtBCInfo id_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    29,                            /* lineNo */
    5,                             /* colNo */
    "dvdx",                        /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtDCInfo w_emlrtDCI = {
    30,                            /* lineNo */
    23,                            /* colNo */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    1                                                          /* checkKind */
};

static emlrtDCInfo x_emlrtDCI = {
    98,                            /* lineNo */
    22,                            /* colNo */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    1                                                          /* checkKind */
};

static emlrtDCInfo y_emlrtDCI = {
    120,                           /* lineNo */
    11,                            /* colNo */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    1                                                          /* checkKind */
};

static emlrtBCInfo jd_emlrtBCI = {
    1,                             /* iFirst */
    2,                             /* iLast */
    104,                           /* lineNo */
    13,                            /* colNo */
    "parent",                      /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtBCInfo kd_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    30,                            /* lineNo */
    5,                             /* colNo */
    "dfvpdx",                      /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtBCInfo ld_emlrtBCI = {
    0,                             /* iFirst */
    1,                             /* iLast */
    105,                           /* lineNo */
    21,                            /* colNo */
    "IC",                          /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtDCInfo ab_emlrtDCI = {
    105,                           /* lineNo */
    21,                            /* colNo */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    1                                                          /* checkKind */
};

static emlrtBCInfo md_emlrtBCI = {
    0,                             /* iFirst */
    1,                             /* iLast */
    105,                           /* lineNo */
    5,                             /* colNo */
    "IC",                          /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    3                                                          /* checkKind */
};

static emlrtDCInfo bb_emlrtDCI = {
    105,                           /* lineNo */
    5,                             /* colNo */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    1                                                          /* checkKind */
};

static emlrtDCInfo cb_emlrtDCI = {
    121,                           /* lineNo */
    14,                            /* colNo */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    1                                                          /* checkKind */
};

static emlrtBCInfo nd_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    62,                            /* lineNo */
    3,                             /* colNo */
    "Xup",                         /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtBCInfo od_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    65,                            /* lineNo */
    3,                             /* colNo */
    "dXupdq",                      /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtBCInfo pd_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    98,                            /* lineNo */
    5,                             /* colNo */
    "dICdq",                       /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtBCInfo qd_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    69,                            /* lineNo */
    5,                             /* colNo */
    "v",                           /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtBCInfo rd_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    73,                            /* lineNo */
    5,                             /* colNo */
    "v",                           /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtBCInfo sd_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    70,                            /* lineNo */
    5,                             /* colNo */
    "dvdx",                        /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtDCInfo db_emlrtDCI = {
    127,                           /* lineNo */
    17,                            /* colNo */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    1                                                          /* checkKind */
};

static emlrtBCInfo td_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    112,                           /* lineNo */
    13,                            /* colNo */
    "dICdq",                       /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtDCInfo eb_emlrtDCI = {
    169,                           /* lineNo */
    1,                             /* colNo */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    1                                                          /* checkKind */
};

static emlrtBCInfo ud_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    81,                            /* lineNo */
    9,                             /* colNo */
    "dvdx",                        /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtBCInfo vd_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    78,                            /* lineNo */
    9,                             /* colNo */
    "dvdx",                        /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtBCInfo wd_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    110,                           /* lineNo */
    13,                            /* colNo */
    "dICdq",                       /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtBCInfo xd_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    82,                            /* lineNo */
    9,                             /* colNo */
    "dvdx",                        /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtBCInfo yd_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    79,                            /* lineNo */
    9,                             /* colNo */
    "dvdx",                        /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtBCInfo ae_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    135,                           /* lineNo */
    5,                             /* colNo */
    "H",                           /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtBCInfo be_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    135,                           /* lineNo */
    7,                             /* colNo */
    "H",                           /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtBCInfo ce_emlrtBCI = {
    1,                             /* iFirst */
    2,                             /* iLast */
    143,                           /* lineNo */
    16,                            /* colNo */
    "parent",                      /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtBCInfo de_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    139,                           /* lineNo */
    10,                            /* colNo */
    "dHdq",                        /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtBCInfo ee_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    139,                           /* lineNo */
    12,                            /* colNo */
    "dHdq",                        /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtBCInfo fe_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    139,                           /* lineNo */
    14,                            /* colNo */
    "dHdq",                        /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtBCInfo ge_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    156,                           /* lineNo */
    7,                             /* colNo */
    "H",                           /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtBCInfo he_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    156,                           /* lineNo */
    9,                             /* colNo */
    "H",                           /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtBCInfo ie_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    157,                           /* lineNo */
    16,                            /* colNo */
    "H",                           /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtBCInfo je_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    157,                           /* lineNo */
    18,                            /* colNo */
    "H",                           /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtBCInfo ke_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    157,                           /* lineNo */
    7,                             /* colNo */
    "H",                           /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtBCInfo le_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    157,                           /* lineNo */
    9,                             /* colNo */
    "H",                           /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtBCInfo me_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    161,                           /* lineNo */
    12,                            /* colNo */
    "dHdq",                        /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtBCInfo ne_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    161,                           /* lineNo */
    14,                            /* colNo */
    "dHdq",                        /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtBCInfo oe_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    161,                           /* lineNo */
    16,                            /* colNo */
    "dHdq",                        /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtBCInfo pe_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    162,                           /* lineNo */
    26,                            /* colNo */
    "dHdq",                        /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtBCInfo qe_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    162,                           /* lineNo */
    28,                            /* colNo */
    "dHdq",                        /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtBCInfo re_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    162,                           /* lineNo */
    30,                            /* colNo */
    "dHdq",                        /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtBCInfo se_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    162,                           /* lineNo */
    12,                            /* colNo */
    "dHdq",                        /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtBCInfo te_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    162,                           /* lineNo */
    14,                            /* colNo */
    "dHdq",                        /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtBCInfo ue_emlrtBCI = {
    -1,                            /* iFirst */
    -1,                            /* iLast */
    162,                           /* lineNo */
    16,                            /* colNo */
    "dHdq",                        /* aName */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m", /* pName */
    0                                                          /* checkKind */
};

static emlrtRTEInfo m_emlrtRTEI = {
    6,                          /* lineNo */
    9,                          /* colNo */
    "getD_dot_crb_coder_2pend", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend.m" /* pName */
};

static emlrtRTEInfo n_emlrtRTEI = {
    8,                          /* lineNo */
    13,                         /* colNo */
    "getD_dot_crb_coder_2pend", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend.m" /* pName */
};

static emlrtRTEInfo o_emlrtRTEI = {
    17,                            /* lineNo */
    1,                             /* colNo */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m" /* pName */
};

static emlrtRTEInfo p_emlrtRTEI = {
    12,                         /* lineNo */
    9,                          /* colNo */
    "getD_dot_crb_coder_2pend", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend.m" /* pName */
};

static emlrtRTEInfo q_emlrtRTEI = {
    95,                            /* lineNo */
    16,                            /* colNo */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m" /* pName */
};

static emlrtRTEInfo r_emlrtRTEI = {
    29,                            /* lineNo */
    5,                             /* colNo */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m" /* pName */
};

static emlrtRTEInfo s_emlrtRTEI = {
    120,                           /* lineNo */
    1,                             /* colNo */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m" /* pName */
};

static emlrtRTEInfo t_emlrtRTEI = {
    98,                            /* lineNo */
    5,                             /* colNo */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m" /* pName */
};

static emlrtRTEInfo u_emlrtRTEI = {
    30,                            /* lineNo */
    5,                             /* colNo */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m" /* pName */
};

static emlrtRTEInfo v_emlrtRTEI = {
    121,                           /* lineNo */
    1,                             /* colNo */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m" /* pName */
};

static emlrtRTEInfo w_emlrtRTEI = {
    169,                           /* lineNo */
    1,                             /* colNo */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m" /* pName */
};

static emlrtRTEInfo x_emlrtRTEI = {
    127,                           /* lineNo */
    3,                             /* colNo */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m" /* pName */
};

static emlrtRTEInfo y_emlrtRTEI = {
    172,                           /* lineNo */
    5,                             /* colNo */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m" /* pName */
};

static emlrtRTEInfo ab_emlrtRTEI = {
    1,                          /* lineNo */
    22,                         /* colNo */
    "getD_dot_crb_coder_2pend", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend.m" /* pName */
};

static emlrtRTEInfo bb_emlrtRTEI = {
    14,                            /* lineNo */
    1,                             /* colNo */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m" /* pName */
};

static emlrtRTEInfo cb_emlrtRTEI = {
    15,                            /* lineNo */
    1,                             /* colNo */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m" /* pName */
};

static emlrtRTEInfo db_emlrtRTEI = {
    16,                            /* lineNo */
    1,                             /* colNo */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m" /* pName */
};

static emlrtRTEInfo eb_emlrtRTEI = {
    20,                            /* lineNo */
    1,                             /* colNo */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m" /* pName */
};

static emlrtRTEInfo fb_emlrtRTEI = {
    21,                            /* lineNo */
    1,                             /* colNo */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m" /* pName */
};

static emlrtRTEInfo gb_emlrtRTEI = {
    22,                            /* lineNo */
    1,                             /* colNo */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m" /* pName */
};

static emlrtRTEInfo hb_emlrtRTEI = {
    95,                            /* lineNo */
    1,                             /* colNo */
    "getD_dot_crb_coder_2pend_qi", /* fName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m" /* pName */
};

static emlrtRSInfo e_emlrtRSI = {
    173,                           /* lineNo */
    "getD_dot_crb_coder_2pend_qi", /* fcnName */
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/double_pendulum/getD_dot_crb_coder_2pend_qi.m" /* pathName */
};

/* Function Definitions */
void getD_dot_crb_coder_2pend(const emlrtStack *sp, real_T N,
                              const cell_wrap_0 jtype[2],
                              const cell_wrap_1 Xtree[2],
                              const real_T parent[2], const cell_wrap_1 b_I[2],
                              const real_T transmissionInertia[2],
                              const real_T q[200], const real_T qd[200],
                              emxArray_real_T *H, emxArray_real_T *H_dot)
{
  cell_wrap_1 IC[2];
  cell_wrap_1 *Xup_data;
  cell_wrap_1 *dXupdq_data;
  cell_wrap_2 *fvp_data;
  cell_wrap_2 *v_data;
  cell_wrap_3 *dfvpdx_data;
  cell_wrap_3 *dvdx_data;
  cell_wrap_4 *dICdq_data;
  emlrtStack b_st;
  emlrtStack st;
  emxArray_cell_wrap_1 *Xup;
  emxArray_cell_wrap_1 *dXupdq;
  emxArray_cell_wrap_2 *fvp;
  emxArray_cell_wrap_2 *v;
  emxArray_cell_wrap_3 *dfvpdx;
  emxArray_cell_wrap_3 *dvdx;
  emxArray_cell_wrap_4 *dICdq;
  emxArray_real_T *H_dot_qi;
  emxArray_real_T *H_qi;
  emxArray_real_T *S;
  emxArray_real_T *a__1;
  emxArray_real_T *dHdq_q_i;
  emxArray_real_T *dfhdq;
  real_T *H_data;
  real_T *H_dot_data;
  real_T *H_qi_data;
  real_T *S_data;
  real_T *a__1_data;
  real_T *dfhdq_data;
  int32_T b_H[2];
  int32_T b_i;
  int32_T b_loop_ub_tmp;
  int32_T c_i;
  int32_T d_i;
  int32_T i;
  int32_T i1;
  int32_T i2;
  int32_T i3;
  int32_T i4;
  int32_T i5;
  int32_T j;
  int32_T k;
  int32_T loop_ub;
  int32_T loop_ub_tmp;
  int32_T unnamed_idx_1_tmp;
  st.prev = sp;
  st.tls = sp->tls;
  b_st.prev = &st;
  b_st.tls = st.tls;
  emlrtHeapReferenceStackEnterFcnR2012b((emlrtConstCTX)sp);
  /* get number of q's to evaluate H_dot on */
  if (!(N >= 0.0)) {
    emlrtNonNegativeCheckR2012b(N, &q_emlrtDCI, (emlrtConstCTX)sp);
  }
  i = (int32_T)muDoubleScalarFloor(N);
  if (N != i) {
    emlrtIntegerCheckR2012b(N, &p_emlrtDCI, (emlrtConstCTX)sp);
  }
  i1 = H->size[0] * H->size[1] * H->size[2];
  H->size[0] = (int32_T)N;
  emxEnsureCapacity_real_T(sp, H, i1, &m_emlrtRTEI);
  if (N != i) {
    emlrtIntegerCheckR2012b(N, &r_emlrtDCI, (emlrtConstCTX)sp);
  }
  unnamed_idx_1_tmp = (int32_T)N;
  i1 = H->size[0] * H->size[1] * H->size[2];
  H->size[1] = unnamed_idx_1_tmp;
  H->size[2] = 100;
  emxEnsureCapacity_real_T(sp, H, i1, &m_emlrtRTEI);
  H_data = H->data;
  /*      dHdq = zeros(N,N,N,qpoints); */
  if (unnamed_idx_1_tmp != i) {
    emlrtIntegerCheckR2012b(N, &s_emlrtDCI, (emlrtConstCTX)sp);
  }
  i1 = H_dot->size[0] * H_dot->size[1] * H_dot->size[2];
  H_dot->size[0] = unnamed_idx_1_tmp;
  emxEnsureCapacity_real_T(sp, H_dot, i1, &n_emlrtRTEI);
  if (unnamed_idx_1_tmp != i) {
    emlrtIntegerCheckR2012b(N, &t_emlrtDCI, (emlrtConstCTX)sp);
  }
  i1 = H_dot->size[0] * H_dot->size[1] * H_dot->size[2];
  H_dot->size[1] = unnamed_idx_1_tmp;
  H_dot->size[2] = 100;
  emxEnsureCapacity_real_T(sp, H_dot, i1, &n_emlrtRTEI);
  H_dot_data = H_dot->data;
  /* loop through them and obtain H_dot for each of them  */
  emxInit_real_T(sp, &a__1, 3, &ab_emlrtRTEI, true);
  emxInit_real_T(sp, &H_qi, 2, &ab_emlrtRTEI, true);
  emxInit_real_T(sp, &H_dot_qi, 2, &ab_emlrtRTEI, true);
  emxInit_cell_wrap_1(sp, &Xup, &bb_emlrtRTEI);
  emxInit_cell_wrap_2(sp, &v, &cb_emlrtRTEI);
  emxInit_cell_wrap_2(sp, &fvp, &db_emlrtRTEI);
  emxInit_real_T(sp, &S, 2, &o_emlrtRTEI, true);
  emxInit_cell_wrap_1(sp, &dXupdq, &eb_emlrtRTEI);
  emxInit_cell_wrap_3(sp, &dvdx, &fb_emlrtRTEI);
  emxInit_cell_wrap_3(sp, &dfvpdx, &gb_emlrtRTEI);
  emxInit_cell_wrap_4(sp, &dICdq, &hb_emlrtRTEI);
  emxInit_real_T(sp, &dfhdq, 2, &x_emlrtRTEI, true);
  emxInit_real_T(sp, &dHdq_q_i, 2, &y_emlrtRTEI, true);
  loop_ub_tmp = 6 * unnamed_idx_1_tmp;
  b_loop_ub_tmp = unnamed_idx_1_tmp * unnamed_idx_1_tmp;
  loop_ub = b_loop_ub_tmp * unnamed_idx_1_tmp;
  for (b_i = 0; b_i < 100; b_i++) {
    real_T XJ[36];
    real_T dXJdq[36];
    real_T ddXJddq[36];
    real_T b_Xup[6];
    real_T b_dXupdq[6];
    real_T vJ[6];
    real_T b_j;
    real_T b_qd;
    real_T d;
    real_T d1;
    int32_T c_loop_ub_tmp;
    st.site = &emlrtRSI;
    /*  get_gravity(model);%get_gravity(model); */
    /*  variables that need to be differentiated: */
    /*  1. Xup (Xup{i} -> q{i}) */
    /*  2. fvp (fvp{i} -> q{1:i}, qd{1:i}) */
    /*  3. IC  (IC{i}  -> q{1:i}) */
    if (unnamed_idx_1_tmp != i) {
      emlrtIntegerCheckR2012b(N, &o_emlrtDCI, &st);
    }
    i1 = S->size[0] * S->size[1];
    S->size[0] = 6;
    emxEnsureCapacity_real_T(&st, S, i1, &o_emlrtRTEI);
    if (unnamed_idx_1_tmp != i) {
      emlrtIntegerCheckR2012b(N, &l_emlrtDCI, &st);
    }
    i1 = S->size[0] * S->size[1];
    S->size[1] = unnamed_idx_1_tmp;
    emxEnsureCapacity_real_T(&st, S, i1, &o_emlrtRTEI);
    S_data = S->data;
    if (unnamed_idx_1_tmp != i) {
      emlrtIntegerCheckR2012b(N, &u_emlrtDCI, &st);
    }
    for (i1 = 0; i1 < loop_ub_tmp; i1++) {
      S_data[i1] = 0.0;
    }
    i1 = dvdx->size[0] * dvdx->size[1];
    dvdx->size[0] = 1;
    dvdx->size[1] = unnamed_idx_1_tmp;
    emxEnsureCapacity_cell_wrap_3(&st, dvdx, i1, &p_emlrtRTEI);
    dvdx_data = dvdx->data;
    for (i1 = 0; i1 < unnamed_idx_1_tmp; i1++) {
      if (i1 > dvdx->size[1] - 1) {
        emlrtDynamicBoundsCheckR2012b(i1, 0, dvdx->size[1] - 1, &bd_emlrtBCI,
                                      &st);
      }
      i2 = dvdx_data[i1].f1->size[0] * dvdx_data[i1].f1->size[1];
      dvdx_data[i1].f1->size[0] = 6;
      emxEnsureCapacity_real_T(&st, dvdx_data[i1].f1, i2, &p_emlrtRTEI);
      if (i1 > dvdx->size[1] - 1) {
        emlrtDynamicBoundsCheckR2012b(i1, 0, dvdx->size[1] - 1, &bd_emlrtBCI,
                                      &st);
      }
      dvdx_data[i1].f1->size[1] = 0;
      if (*emlrtBreakCheckR2012bFlagVar != 0) {
        emlrtBreakCheckR2012b(&st);
      }
    }
    i1 = dfvpdx->size[0] * dfvpdx->size[1];
    dfvpdx->size[0] = 1;
    dfvpdx->size[1] = unnamed_idx_1_tmp;
    emxEnsureCapacity_cell_wrap_3(&st, dfvpdx, i1, &p_emlrtRTEI);
    dfvpdx_data = dfvpdx->data;
    for (i1 = 0; i1 < unnamed_idx_1_tmp; i1++) {
      if (i1 > dfvpdx->size[1] - 1) {
        emlrtDynamicBoundsCheckR2012b(i1, 0, dfvpdx->size[1] - 1, &cd_emlrtBCI,
                                      &st);
      }
      i2 = dfvpdx_data[i1].f1->size[0] * dfvpdx_data[i1].f1->size[1];
      dfvpdx_data[i1].f1->size[0] = 6;
      emxEnsureCapacity_real_T(&st, dfvpdx_data[i1].f1, i2, &p_emlrtRTEI);
      if (i1 > dfvpdx->size[1] - 1) {
        emlrtDynamicBoundsCheckR2012b(i1, 0, dfvpdx->size[1] - 1, &cd_emlrtBCI,
                                      &st);
      }
      dfvpdx_data[i1].f1->size[1] = 0;
      if (*emlrtBreakCheckR2012bFlagVar != 0) {
        emlrtBreakCheckR2012b(&st);
      }
    }
    emlrtForLoopVectorCheckR2021a(1.0, 1.0, N, mxDOUBLE_CLASS, (int32_T)N,
                                  &emlrtRTEI, &st);
    i1 = Xup->size[0] * Xup->size[1];
    Xup->size[0] = 1;
    Xup->size[1] = unnamed_idx_1_tmp;
    emxEnsureCapacity_cell_wrap_1(&st, Xup, i1, &q_emlrtRTEI);
    Xup_data = Xup->data;
    i1 = v->size[0] * v->size[1];
    v->size[0] = 1;
    v->size[1] = unnamed_idx_1_tmp;
    emxEnsureCapacity_cell_wrap_2(&st, v, i1, &q_emlrtRTEI);
    v_data = v->data;
    i1 = fvp->size[0] * fvp->size[1];
    fvp->size[0] = 1;
    fvp->size[1] = unnamed_idx_1_tmp;
    emxEnsureCapacity_cell_wrap_2(&st, fvp, i1, &q_emlrtRTEI);
    fvp_data = fvp->data;
    i1 = dXupdq->size[0] * dXupdq->size[1];
    dXupdq->size[0] = 1;
    dXupdq->size[1] = unnamed_idx_1_tmp;
    emxEnsureCapacity_cell_wrap_1(&st, dXupdq, i1, &q_emlrtRTEI);
    dXupdq_data = dXupdq->data;
    i1 = dvdx->size[0] * dvdx->size[1];
    dvdx->size[0] = 1;
    dvdx->size[1] = unnamed_idx_1_tmp;
    emxEnsureCapacity_cell_wrap_3(&st, dvdx, i1, &q_emlrtRTEI);
    dvdx_data = dvdx->data;
    i1 = dfvpdx->size[0] * dfvpdx->size[1];
    dfvpdx->size[0] = 1;
    dfvpdx->size[1] = unnamed_idx_1_tmp;
    emxEnsureCapacity_cell_wrap_3(&st, dfvpdx, i1, &q_emlrtRTEI);
    dfvpdx_data = dfvpdx->data;
    for (c_i = 0; c_i < unnamed_idx_1_tmp; c_i++) {
      uint32_T unnamed_idx_1;
      for (i1 = 0; i1 < 36; i1++) {
        if (c_i > Xup->size[1] - 1) {
          emlrtDynamicBoundsCheckR2012b(c_i, 0, Xup->size[1] - 1, &dd_emlrtBCI,
                                        &st);
        }
        Xup_data[c_i].f1[i1] = 0.0;
      }
      for (i1 = 0; i1 < 6; i1++) {
        if (c_i > v->size[1] - 1) {
          emlrtDynamicBoundsCheckR2012b(c_i, 0, v->size[1] - 1, &ed_emlrtBCI,
                                        &st);
        }
        v_data[c_i].f1[i1] = 0.0;
      }
      for (i1 = 0; i1 < 6; i1++) {
        if (c_i > fvp->size[1] - 1) {
          emlrtDynamicBoundsCheckR2012b(c_i, 0, fvp->size[1] - 1, &fd_emlrtBCI,
                                        &st);
        }
        fvp_data[c_i].f1[i1] = 0.0;
      }
      for (i1 = 0; i1 < 36; i1++) {
        if (c_i > dXupdq->size[1] - 1) {
          emlrtDynamicBoundsCheckR2012b(c_i, 0, dXupdq->size[1] - 1,
                                        &gd_emlrtBCI, &st);
        }
        dXupdq_data[c_i].f1[i1] = 0.0;
      }
      unnamed_idx_1 = 2U * (uint32_T)N;
      if ((real_T)unnamed_idx_1 != (int32_T)unnamed_idx_1) {
        emlrtIntegerCheckR2012b(unnamed_idx_1, &v_emlrtDCI, &st);
      }
      if (c_i > dvdx->size[1] - 1) {
        emlrtDynamicBoundsCheckR2012b(c_i, 0, dvdx->size[1] - 1, &xc_emlrtBCI,
                                      &st);
      }
      i1 = dvdx_data[c_i].f1->size[0] * dvdx_data[c_i].f1->size[1];
      dvdx_data[c_i].f1->size[0] = 6;
      emxEnsureCapacity_real_T(&st, dvdx_data[c_i].f1, i1, &r_emlrtRTEI);
      if (c_i > dvdx->size[1] - 1) {
        emlrtDynamicBoundsCheckR2012b(c_i, 0, dvdx->size[1] - 1, &xc_emlrtBCI,
                                      &st);
      }
      i1 = dvdx_data[c_i].f1->size[0] * dvdx_data[c_i].f1->size[1];
      dvdx_data[c_i].f1->size[1] = (int32_T)unnamed_idx_1;
      emxEnsureCapacity_real_T(&st, dvdx_data[c_i].f1, i1, &r_emlrtRTEI);
      if (c_i > dvdx->size[1] - 1) {
        emlrtDynamicBoundsCheckR2012b(c_i, 0, dvdx->size[1] - 1, &xc_emlrtBCI,
                                      &st);
      }
      c_loop_ub_tmp = 6 * (int32_T)unnamed_idx_1;
      for (i1 = 0; i1 < c_loop_ub_tmp; i1++) {
        if (c_i > dvdx->size[1] - 1) {
          emlrtDynamicBoundsCheckR2012b(c_i, 0, dvdx->size[1] - 1, &id_emlrtBCI,
                                        &st);
        }
        dvdx_data[c_i].f1->data[i1] = 0.0;
      }
      if ((real_T)unnamed_idx_1 != (int32_T)unnamed_idx_1) {
        emlrtIntegerCheckR2012b(unnamed_idx_1, &w_emlrtDCI, &st);
      }
      if (c_i > dfvpdx->size[1] - 1) {
        emlrtDynamicBoundsCheckR2012b(c_i, 0, dfvpdx->size[1] - 1, &yc_emlrtBCI,
                                      &st);
      }
      i1 = dfvpdx_data[c_i].f1->size[0] * dfvpdx_data[c_i].f1->size[1];
      dfvpdx_data[c_i].f1->size[0] = 6;
      emxEnsureCapacity_real_T(&st, dfvpdx_data[c_i].f1, i1, &u_emlrtRTEI);
      if (c_i > dfvpdx->size[1] - 1) {
        emlrtDynamicBoundsCheckR2012b(c_i, 0, dfvpdx->size[1] - 1, &yc_emlrtBCI,
                                      &st);
      }
      i1 = dfvpdx_data[c_i].f1->size[0] * dfvpdx_data[c_i].f1->size[1];
      dfvpdx_data[c_i].f1->size[1] = (int32_T)unnamed_idx_1;
      emxEnsureCapacity_real_T(&st, dfvpdx_data[c_i].f1, i1, &u_emlrtRTEI);
      if (c_i > dfvpdx->size[1] - 1) {
        emlrtDynamicBoundsCheckR2012b(c_i, 0, dfvpdx->size[1] - 1, &yc_emlrtBCI,
                                      &st);
      }
      for (i1 = 0; i1 < c_loop_ub_tmp; i1++) {
        if (c_i > dfvpdx->size[1] - 1) {
          emlrtDynamicBoundsCheckR2012b(c_i, 0, dfvpdx->size[1] - 1,
                                        &kd_emlrtBCI, &st);
        }
        dfvpdx_data[c_i].f1->data[i1] = 0.0;
      }
      if (*emlrtBreakCheckR2012bFlagVar != 0) {
        emlrtBreakCheckR2012b(&st);
      }
    }
    emlrtForLoopVectorCheckR2021a(1.0, 1.0, N, mxDOUBLE_CLASS, (int32_T)N,
                                  &b_emlrtRTEI, &st);
    for (c_i = 0; c_i < unnamed_idx_1_tmp; c_i++) {
      /*      switch jtype{i} */
      /*        case 'x' */
      /*          jt = 'Rx'; */
      /*        case 'y' */
      /*          jt = 'Ry'; */
      /*        case 'z' */
      /*          jt = 'Rz'; */
      /*        case 'a' */
      /*          jt = '-Rx'; */
      /*        case 'b' */
      /*          jt = '-Ry'; */
      /*        case 'c' */
      /*          jt = '-Rz'; */
      /*        otherwise */
      /*          error('Unrecognized joint type!'); */
      /*      end */
      if (c_i > 1) {
        emlrtDynamicBoundsCheckR2012b(c_i, 0, 1, &fb_emlrtBCI, &st);
      }
      if (c_i + 1 > S->size[1]) {
        emlrtDynamicBoundsCheckR2012b(c_i + 1, 1, S->size[1], &wc_emlrtBCI,
                                      &st);
      }
      b_st.site = &b_emlrtRSI;
      d_jcalc(&b_st, jtype[c_i].f1, q[c_i + (b_i << 1)], XJ, dXJdq, ddXJddq,
              *(real_T(*)[6]) & S_data[6 * c_i]);
      if (c_i + 1 > S->size[1]) {
        emlrtDynamicBoundsCheckR2012b(c_i + 1, 1, S->size[1], &emlrtBCI, &st);
      }
      b_qd = qd[c_i + (b_i << 1)];
      for (i1 = 0; i1 < 6; i1++) {
        vJ[i1] = S_data[i1 + 6 * c_i] * b_qd;
      }
      for (i1 = 0; i1 < 6; i1++) {
        for (i2 = 0; i2 < 6; i2++) {
          if (c_i > Xup->size[1] - 1) {
            emlrtDynamicBoundsCheckR2012b(c_i, 0, Xup->size[1] - 1,
                                          &nd_emlrtBCI, &st);
          }
          i3 = i1 + 6 * i2;
          Xup_data[c_i].f1[i3] = 0.0;
          for (i4 = 0; i4 < 6; i4++) {
            if (c_i > Xup->size[1] - 1) {
              emlrtDynamicBoundsCheckR2012b(c_i, 0, Xup->size[1] - 1,
                                            &nd_emlrtBCI, &st);
            }
            Xup_data[c_i].f1[i3] +=
                XJ[i1 + 6 * i4] * Xtree[c_i].f1[i4 + 6 * i2];
          }
        }
      }
      for (i1 = 0; i1 < 6; i1++) {
        for (i2 = 0; i2 < 6; i2++) {
          if (c_i > dXupdq->size[1] - 1) {
            emlrtDynamicBoundsCheckR2012b(c_i, 0, dXupdq->size[1] - 1,
                                          &od_emlrtBCI, &st);
          }
          i3 = i1 + 6 * i2;
          dXupdq_data[c_i].f1[i3] = 0.0;
          for (i4 = 0; i4 < 6; i4++) {
            if (c_i > dXupdq->size[1] - 1) {
              emlrtDynamicBoundsCheckR2012b(c_i, 0, dXupdq->size[1] - 1,
                                            &od_emlrtBCI, &st);
            }
            dXupdq_data[c_i].f1[i3] +=
                dXJdq[i1 + 6 * i4] * Xtree[c_i].f1[i4 + 6 * i2];
          }
        }
      }
      d = parent[c_i];
      if (d == 0.0) {
        for (i1 = 0; i1 < 6; i1++) {
          if (c_i > v->size[1] - 1) {
            emlrtDynamicBoundsCheckR2012b(c_i, 0, v->size[1] - 1, &qd_emlrtBCI,
                                          &st);
          }
          v_data[c_i].f1[i1] = vJ[i1];
        }
        if (c_i + 1 > S->size[1]) {
          emlrtDynamicBoundsCheckR2012b(c_i + 1, 1, S->size[1], &b_emlrtBCI,
                                        &st);
        }
        if (c_i > dvdx->size[1] - 1) {
          emlrtDynamicBoundsCheckR2012b(c_i, 0, dvdx->size[1] - 1, &jb_emlrtBCI,
                                        &st);
        }
        i1 = dvdx_data[c_i].f1->size[1];
        d_i = (c_i + unnamed_idx_1_tmp) + 1;
        if ((d_i < 1) || (d_i > i1)) {
          emlrtDynamicBoundsCheckR2012b(d_i, 1, i1, &c_emlrtBCI, &st);
        }
        for (i1 = 0; i1 < 6; i1++) {
          if (c_i > dvdx->size[1] - 1) {
            emlrtDynamicBoundsCheckR2012b(c_i, 0, dvdx->size[1] - 1,
                                          &sd_emlrtBCI, &st);
          }
          dvdx_data[c_i].f1->data[i1 + 6 * (d_i - 1)] = S_data[i1 + 6 * c_i];
        }
      } else {
        if (c_i > Xup->size[1] - 1) {
          emlrtDynamicBoundsCheckR2012b(c_i, 0, Xup->size[1] - 1, &hb_emlrtBCI,
                                        &st);
        }
        i1 = (int32_T)muDoubleScalarFloor(d);
        if (d != i1) {
          emlrtIntegerCheckR2012b(d, &emlrtDCI, &st);
        }
        i2 = (int32_T)d - 1;
        if ((i2 < 0) || (i2 > v->size[1] - 1)) {
          emlrtDynamicBoundsCheckR2012b(i2, 0, v->size[1] - 1, &ib_emlrtBCI,
                                        &st);
        }
        for (i3 = 0; i3 < 6; i3++) {
          d = 0.0;
          for (i4 = 0; i4 < 6; i4++) {
            d += Xup_data[c_i].f1[i3 + 6 * i4] * v_data[i2].f1[i4];
          }
          b_Xup[i3] = d + vJ[i3];
        }
        for (i3 = 0; i3 < 6; i3++) {
          if (c_i > v->size[1] - 1) {
            emlrtDynamicBoundsCheckR2012b(c_i, 0, v->size[1] - 1, &rd_emlrtBCI,
                                          &st);
          }
          v_data[c_i].f1[i3] = b_Xup[i3];
        }
        emlrtForLoopVectorCheckR2021a(1.0, 1.0, N, mxDOUBLE_CLASS, (int32_T)N,
                                      &c_emlrtRTEI, &st);
        for (k = 0; k < unnamed_idx_1_tmp; k++) {
          if ((uint32_T)k + 1U == (uint32_T)(c_i + 1)) {
            d = parent[c_i];
            if (d != i1) {
              emlrtIntegerCheckR2012b(d, &c_emlrtDCI, &st);
            }
            if (i2 > dvdx->size[1] - 1) {
              emlrtDynamicBoundsCheckR2012b(i2, 0, dvdx->size[1] - 1,
                                            &rb_emlrtBCI, &st);
            }
            if (c_i > dXupdq->size[1] - 1) {
              emlrtDynamicBoundsCheckR2012b(c_i, 0, dXupdq->size[1] - 1,
                                            &wb_emlrtBCI, &st);
            }
            i3 = (int32_T)d;
            if (i3 != i1) {
              emlrtIntegerCheckR2012b(d, &b_emlrtDCI, &st);
            }
            if (i2 > v->size[1] - 1) {
              emlrtDynamicBoundsCheckR2012b(i2, 0, v->size[1] - 1, &xb_emlrtBCI,
                                            &st);
            }
            if (c_i > Xup->size[1] - 1) {
              emlrtDynamicBoundsCheckR2012b(c_i, 0, Xup->size[1] - 1,
                                            &yb_emlrtBCI, &st);
            }
            i3 = dvdx_data[i3 - 1].f1->size[1];
            if (k + 1 > i3) {
              emlrtDynamicBoundsCheckR2012b(k + 1, 1, i3, &d_emlrtBCI, &st);
            }
            d = parent[c_i];
            for (i3 = 0; i3 < 6; i3++) {
              b_qd = 0.0;
              d1 = 0.0;
              for (i4 = 0; i4 < 6; i4++) {
                i5 = i3 + 6 * i4;
                b_qd += dXupdq_data[c_i].f1[i5] * v_data[(int32_T)d - 1].f1[i4];
                d1 += Xup_data[c_i].f1[i5] *
                      dvdx_data[(int32_T)d - 1].f1->data[i4 + 6 * k];
              }
              b_Xup[i3] = d1;
              b_dXupdq[i3] = b_qd;
            }
            if (c_i > dvdx->size[1] - 1) {
              emlrtDynamicBoundsCheckR2012b(c_i, 0, dvdx->size[1] - 1,
                                            &vb_emlrtBCI, &st);
            }
            i3 = dvdx_data[c_i].f1->size[1];
            if ((int32_T)((uint32_T)k + 1U) > i3) {
              emlrtDynamicBoundsCheckR2012b((int32_T)((uint32_T)k + 1U), 1, i3,
                                            &e_emlrtBCI, &st);
            }
            for (i3 = 0; i3 < 6; i3++) {
              if (c_i > dvdx->size[1] - 1) {
                emlrtDynamicBoundsCheckR2012b(c_i, 0, dvdx->size[1] - 1,
                                              &vd_emlrtBCI, &st);
              }
              dvdx_data[c_i].f1->data[i3 + 6 * k] = b_dXupdq[i3] + b_Xup[i3];
            }
            d = parent[c_i];
            if (d != i1) {
              emlrtIntegerCheckR2012b(d, &d_emlrtDCI, &st);
            }
            if (i2 > dvdx->size[1] - 1) {
              emlrtDynamicBoundsCheckR2012b(i2, 0, dvdx->size[1] - 1,
                                            &dc_emlrtBCI, &st);
            }
            if (c_i > Xup->size[1] - 1) {
              emlrtDynamicBoundsCheckR2012b(c_i, 0, Xup->size[1] - 1,
                                            &gc_emlrtBCI, &st);
            }
            i3 = dvdx_data[(int32_T)d - 1].f1->size[1];
            c_loop_ub_tmp = (k + (int32_T)N) + 1;
            if ((c_loop_ub_tmp < 1) || (c_loop_ub_tmp > i3)) {
              emlrtDynamicBoundsCheckR2012b(c_loop_ub_tmp, 1, i3, &f_emlrtBCI,
                                            &st);
            }
            for (i3 = 0; i3 < 6; i3++) {
              vJ[i3] = dvdx_data[i2].f1->data[i3 + 6 * (c_loop_ub_tmp - 1)];
            }
            if (c_i + 1 > S->size[1]) {
              emlrtDynamicBoundsCheckR2012b(c_i + 1, 1, S->size[1], &g_emlrtBCI,
                                            &st);
            }
            if (c_i > dvdx->size[1] - 1) {
              emlrtDynamicBoundsCheckR2012b(c_i, 0, dvdx->size[1] - 1,
                                            &fc_emlrtBCI, &st);
            }
            i3 = dvdx_data[c_i].f1->size[1];
            c_loop_ub_tmp = (k + (int32_T)N) + 1;
            if ((c_loop_ub_tmp < 1) || (c_loop_ub_tmp > i3)) {
              emlrtDynamicBoundsCheckR2012b(c_loop_ub_tmp, 1, i3, &h_emlrtBCI,
                                            &st);
            }
            for (i3 = 0; i3 < 6; i3++) {
              d = 0.0;
              for (i4 = 0; i4 < 6; i4++) {
                d += Xup_data[c_i].f1[i3 + 6 * i4] * vJ[i4];
              }
              if (c_i > dvdx->size[1] - 1) {
                emlrtDynamicBoundsCheckR2012b(c_i, 0, dvdx->size[1] - 1,
                                              &yd_emlrtBCI, &st);
              }
              dvdx_data[c_i].f1->data[i3 + 6 * (c_loop_ub_tmp - 1)] =
                  d + S_data[i3 + 6 * c_i];
            }
          } else {
            d = parent[c_i];
            if (d != i1) {
              emlrtIntegerCheckR2012b(d, &e_emlrtDCI, &st);
            }
            if (i2 > dvdx->size[1] - 1) {
              emlrtDynamicBoundsCheckR2012b(i2, 0, dvdx->size[1] - 1,
                                            &qb_emlrtBCI, &st);
            }
            if (c_i > Xup->size[1] - 1) {
              emlrtDynamicBoundsCheckR2012b(c_i, 0, Xup->size[1] - 1,
                                            &ub_emlrtBCI, &st);
            }
            i3 = (int32_T)d;
            i4 = dvdx_data[i3 - 1].f1->size[1];
            if (k + 1 > i4) {
              emlrtDynamicBoundsCheckR2012b(k + 1, 1, i4, &i_emlrtBCI, &st);
            }
            if (c_i > dvdx->size[1] - 1) {
              emlrtDynamicBoundsCheckR2012b(c_i, 0, dvdx->size[1] - 1,
                                            &rc_emlrtBCI, &st);
            }
            i4 = dvdx_data[c_i].f1->size[1];
            if ((int32_T)((uint32_T)k + 1U) > i4) {
              emlrtDynamicBoundsCheckR2012b((int32_T)((uint32_T)k + 1U), 1, i4,
                                            &qc_emlrtBCI, &st);
            }
            for (i4 = 0; i4 < 6; i4++) {
              b_qd = 0.0;
              for (i5 = 0; i5 < 6; i5++) {
                b_qd += Xup_data[c_i].f1[i4 + 6 * i5] *
                        dvdx_data[i2].f1->data[i5 + 6 * k];
              }
              b_Xup[i4] = b_qd;
            }
            for (i4 = 0; i4 < 6; i4++) {
              if (c_i > dvdx->size[1] - 1) {
                emlrtDynamicBoundsCheckR2012b(c_i, 0, dvdx->size[1] - 1,
                                              &ud_emlrtBCI, &st);
              }
              dvdx_data[c_i].f1->data[i4 + 6 * k] = b_Xup[i4];
            }
            if (i3 != i1) {
              emlrtIntegerCheckR2012b(d, &f_emlrtDCI, &st);
            }
            if (i2 > dvdx->size[1] - 1) {
              emlrtDynamicBoundsCheckR2012b(i2, 0, dvdx->size[1] - 1,
                                            &cc_emlrtBCI, &st);
            }
            if (c_i > Xup->size[1] - 1) {
              emlrtDynamicBoundsCheckR2012b(c_i, 0, Xup->size[1] - 1,
                                            &ec_emlrtBCI, &st);
            }
            i3 = dvdx_data[i3 - 1].f1->size[1];
            c_loop_ub_tmp = (k + unnamed_idx_1_tmp) + 1;
            if ((c_loop_ub_tmp < 1) || (c_loop_ub_tmp > i3)) {
              emlrtDynamicBoundsCheckR2012b(c_loop_ub_tmp, 1, i3, &j_emlrtBCI,
                                            &st);
            }
            for (i3 = 0; i3 < 6; i3++) {
              vJ[i3] = dvdx_data[i2].f1->data[i3 + 6 * (c_loop_ub_tmp - 1)];
            }
            if (c_i > dvdx->size[1] - 1) {
              emlrtDynamicBoundsCheckR2012b(c_i, 0, dvdx->size[1] - 1,
                                            &uc_emlrtBCI, &st);
            }
            i3 = dvdx_data[c_i].f1->size[1];
            if (c_loop_ub_tmp > i3) {
              emlrtDynamicBoundsCheckR2012b(c_loop_ub_tmp, 1, i3, &tc_emlrtBCI,
                                            &st);
            }
            for (i3 = 0; i3 < 6; i3++) {
              if (c_i > dvdx->size[1] - 1) {
                emlrtDynamicBoundsCheckR2012b(c_i, 0, dvdx->size[1] - 1,
                                              &xd_emlrtBCI, &st);
              }
              i4 = i3 + 6 * (c_loop_ub_tmp - 1);
              dvdx_data[c_i].f1->data[i4] = 0.0;
              for (i5 = 0; i5 < 6; i5++) {
                if (c_i > dvdx->size[1] - 1) {
                  emlrtDynamicBoundsCheckR2012b(c_i, 0, dvdx->size[1] - 1,
                                                &xd_emlrtBCI, &st);
                }
                dvdx_data[c_i].f1->data[i4] +=
                    Xup_data[c_i].f1[i3 + 6 * i5] * vJ[i5];
              }
            }
          }
          if (*emlrtBreakCheckR2012bFlagVar != 0) {
            emlrtBreakCheckR2012b(&st);
          }
        }
      }
      if (*emlrtBreakCheckR2012bFlagVar != 0) {
        emlrtBreakCheckR2012b(&st);
      }
    }
    memcpy(&IC[0], &b_I[0], 2U * sizeof(cell_wrap_1));
    /*  composite inertia calculation */
    i1 = dICdq->size[0] * dICdq->size[1];
    dICdq->size[0] = 1;
    dICdq->size[1] = unnamed_idx_1_tmp;
    emxEnsureCapacity_cell_wrap_4(&st, dICdq, i1, &p_emlrtRTEI);
    dICdq_data = dICdq->data;
    for (i1 = 0; i1 < unnamed_idx_1_tmp; i1++) {
      if (i1 > dICdq->size[1] - 1) {
        emlrtDynamicBoundsCheckR2012b(i1, 0, dICdq->size[1] - 1, &hd_emlrtBCI,
                                      &st);
      }
      i2 = dICdq_data[i1].f1->size[0] * dICdq_data[i1].f1->size[1] *
           dICdq_data[i1].f1->size[2];
      dICdq_data[i1].f1->size[0] = 6;
      emxEnsureCapacity_real_T(&st, dICdq_data[i1].f1, i2, &p_emlrtRTEI);
      if (i1 > dICdq->size[1] - 1) {
        emlrtDynamicBoundsCheckR2012b(i1, 0, dICdq->size[1] - 1, &hd_emlrtBCI,
                                      &st);
      }
      i2 = dICdq_data[i1].f1->size[0] * dICdq_data[i1].f1->size[1] *
           dICdq_data[i1].f1->size[2];
      dICdq_data[i1].f1->size[1] = 6;
      emxEnsureCapacity_real_T(&st, dICdq_data[i1].f1, i2, &p_emlrtRTEI);
      if (i1 > dICdq->size[1] - 1) {
        emlrtDynamicBoundsCheckR2012b(i1, 0, dICdq->size[1] - 1, &hd_emlrtBCI,
                                      &st);
      }
      dICdq_data[i1].f1->size[2] = 0;
      if (*emlrtBreakCheckR2012bFlagVar != 0) {
        emlrtBreakCheckR2012b(&st);
      }
    }
    emlrtForLoopVectorCheckR2021a(N, -1.0, 1.0, mxDOUBLE_CLASS, (int32_T)N,
                                  &d_emlrtRTEI, &st);
    i1 = dICdq->size[0] * dICdq->size[1];
    dICdq->size[0] = 1;
    dICdq->size[1] = unnamed_idx_1_tmp;
    emxEnsureCapacity_cell_wrap_4(&st, dICdq, i1, &q_emlrtRTEI);
    dICdq_data = dICdq->data;
    for (c_i = 0; c_i < unnamed_idx_1_tmp; c_i++) {
      if (unnamed_idx_1_tmp != i) {
        emlrtIntegerCheckR2012b(N, &x_emlrtDCI, &st);
      }
      i1 = unnamed_idx_1_tmp - c_i;
      if ((i1 - 1 < 0) || (i1 - 1 > dICdq->size[1] - 1)) {
        emlrtDynamicBoundsCheckR2012b(i1 - 1, 0, dICdq->size[1] - 1,
                                      &ad_emlrtBCI, &st);
      }
      i2 = dICdq_data[i1 - 1].f1->size[0] * dICdq_data[i1 - 1].f1->size[1] *
           dICdq_data[i1 - 1].f1->size[2];
      dICdq_data[i1 - 1].f1->size[0] = 6;
      emxEnsureCapacity_real_T(&st, dICdq_data[i1 - 1].f1, i2, &t_emlrtRTEI);
      if ((i1 - 1 < 0) || (i1 - 1 > dICdq->size[1] - 1)) {
        emlrtDynamicBoundsCheckR2012b(i1 - 1, 0, dICdq->size[1] - 1,
                                      &ad_emlrtBCI, &st);
      }
      i2 = dICdq_data[i1 - 1].f1->size[0] * dICdq_data[i1 - 1].f1->size[1] *
           dICdq_data[i1 - 1].f1->size[2];
      dICdq_data[i1 - 1].f1->size[1] = 6;
      emxEnsureCapacity_real_T(&st, dICdq_data[i1 - 1].f1, i2, &t_emlrtRTEI);
      if ((i1 - 1 < 0) || (i1 - 1 > dICdq->size[1] - 1)) {
        emlrtDynamicBoundsCheckR2012b(i1 - 1, 0, dICdq->size[1] - 1,
                                      &ad_emlrtBCI, &st);
      }
      i2 = dICdq_data[i1 - 1].f1->size[0] * dICdq_data[i1 - 1].f1->size[1] *
           dICdq_data[i1 - 1].f1->size[2];
      dICdq_data[i1 - 1].f1->size[2] = unnamed_idx_1_tmp;
      emxEnsureCapacity_real_T(&st, dICdq_data[i1 - 1].f1, i2, &t_emlrtRTEI);
      if ((i1 - 1 < 0) || (i1 - 1 > dICdq->size[1] - 1)) {
        emlrtDynamicBoundsCheckR2012b(i1 - 1, 0, dICdq->size[1] - 1,
                                      &ad_emlrtBCI, &st);
      }
      if ((i1 - 1 < 0) || (i1 - 1 > dICdq->size[1] - 1)) {
        emlrtDynamicBoundsCheckR2012b(i1 - 1, 0, dICdq->size[1] - 1,
                                      &ad_emlrtBCI, &st);
      }
      if ((i1 - 1 < 0) || (i1 - 1 > dICdq->size[1] - 1)) {
        emlrtDynamicBoundsCheckR2012b(i1 - 1, 0, dICdq->size[1] - 1,
                                      &ad_emlrtBCI, &st);
      }
      k = 36 * unnamed_idx_1_tmp;
      for (i2 = 0; i2 < k; i2++) {
        if ((i1 - 1 < 0) || (i1 - 1 > dICdq->size[1] - 1)) {
          emlrtDynamicBoundsCheckR2012b(i1 - 1, 0, dICdq->size[1] - 1,
                                        &pd_emlrtBCI, &st);
        }
        dICdq_data[i1 - 1].f1->data[i2] = 0.0;
      }
      if (*emlrtBreakCheckR2012bFlagVar != 0) {
        emlrtBreakCheckR2012b(&st);
      }
    }
    emlrtForLoopVectorCheckR2021a(N, -1.0, 1.0, mxDOUBLE_CLASS, (int32_T)N,
                                  &e_emlrtRTEI, &st);
    for (c_i = 0; c_i < unnamed_idx_1_tmp; c_i++) {
      d_i = unnamed_idx_1_tmp - c_i;
      if ((d_i < 1) || (d_i > 2)) {
        emlrtDynamicBoundsCheckR2012b(d_i, 1, 2, &jd_emlrtBCI, &st);
      }
      d = parent[d_i - 1];
      if (d != 0.0) {
        if ((d_i - 1 < 0) || (d_i - 1 > Xup->size[1] - 1)) {
          emlrtDynamicBoundsCheckR2012b(d_i - 1, 0, Xup->size[1] - 1,
                                        &gb_emlrtBCI, &st);
        }
        for (i1 = 0; i1 < 6; i1++) {
          for (i2 = 0; i2 < 6; i2++) {
            b_qd = 0.0;
            for (i3 = 0; i3 < 6; i3++) {
              b_qd += Xup_data[d_i - 1].f1[i3 + 6 * i1] *
                      IC[d_i - 1].f1[i3 + 6 * i2];
            }
            dXJdq[i1 + 6 * i2] = b_qd;
          }
        }
        i1 = (int32_T)muDoubleScalarFloor(d);
        i2 = (int32_T)d - 1;
        for (i3 = 0; i3 < 6; i3++) {
          for (i4 = 0; i4 < 6; i4++) {
            b_qd = 0.0;
            for (i5 = 0; i5 < 6; i5++) {
              b_qd += dXJdq[i3 + 6 * i5] * Xup_data[d_i - 1].f1[i5 + 6 * i4];
            }
            if (d != i1) {
              emlrtIntegerCheckR2012b(parent[d_i - 1], &ab_emlrtDCI, &st);
            }
            if ((i2 < 0.0) || (i2 > 1.0)) {
              emlrtDynamicBoundsCheckR2012b((int32_T)d - 1, 0, 1, &ld_emlrtBCI,
                                            &st);
            }
            if ((int32_T)d != i1) {
              emlrtIntegerCheckR2012b(parent[d_i - 1], &bb_emlrtDCI, &st);
            }
            if ((i2 < 0.0) || (i2 > 1.0)) {
              emlrtDynamicBoundsCheckR2012b((int32_T)d - 1, 0, 1, &md_emlrtBCI,
                                            &st);
            }
            i5 = i3 + 6 * i4;
            IC[(int32_T)d - 1].f1[i5] = IC[i2].f1[i5] + b_qd;
          }
        }
        emlrtForLoopVectorCheckR2021a(N, -1.0, 1.0, mxDOUBLE_CLASS, (int32_T)N,
                                      &f_emlrtRTEI, &st);
        for (j = 0; j < unnamed_idx_1_tmp; j++) {
          b_j = N - (real_T)j;
          i1 = (int32_T)b_j;
          if (d_i == i1) {
            i2 = (int32_T)muDoubleScalarFloor(parent[d_i - 1]);
            if (d != i2) {
              emlrtIntegerCheckR2012b(parent[d_i - 1], &g_emlrtDCI, &st);
            }
            i3 = (int32_T)parent[d_i - 1] - 1;
            if ((i3 < 0) || (i3 > dICdq->size[1] - 1)) {
              emlrtDynamicBoundsCheckR2012b(i3, 0, dICdq->size[1] - 1,
                                            &mb_emlrtBCI, &st);
            }
            if ((d_i - 1 < 0) || (d_i - 1 > dXupdq->size[1] - 1)) {
              emlrtDynamicBoundsCheckR2012b(d_i - 1, 0, dXupdq->size[1] - 1,
                                            &ob_emlrtBCI, &st);
            }
            if ((d_i - 1 < 0) || (d_i - 1 > dICdq->size[1] - 1)) {
              emlrtDynamicBoundsCheckR2012b(d_i - 1, 0, dICdq->size[1] - 1,
                                            &sb_emlrtBCI, &st);
            }
            if ((d_i - 1 < 0) || (d_i - 1 > Xup->size[1] - 1)) {
              emlrtDynamicBoundsCheckR2012b(d_i - 1, 0, Xup->size[1] - 1,
                                            &tb_emlrtBCI, &st);
            }
            if ((int32_T)d != i2) {
              emlrtIntegerCheckR2012b(parent[d_i - 1], &h_emlrtDCI, &st);
            }
            if ((d_i - 1 < 0) || (d_i - 1 > Xup->size[1] - 1)) {
              emlrtDynamicBoundsCheckR2012b(d_i - 1, 0, Xup->size[1] - 1,
                                            &jc_emlrtBCI, &st);
            }
            i2 = dICdq_data[d_i - 1].f1->size[2];
            if ((b_j < 1.0) || (i1 > i2)) {
              emlrtDynamicBoundsCheckR2012b((int32_T)b_j, 1, i2, &l_emlrtBCI,
                                            &st);
            }
            if ((d_i - 1 < 0) || (d_i - 1 > Xup->size[1] - 1)) {
              emlrtDynamicBoundsCheckR2012b(d_i - 1, 0, Xup->size[1] - 1,
                                            &kc_emlrtBCI, &st);
            }
            if ((d_i - 1 < 0) || (d_i - 1 > dXupdq->size[1] - 1)) {
              emlrtDynamicBoundsCheckR2012b(d_i - 1, 0, dXupdq->size[1] - 1,
                                            &lc_emlrtBCI, &st);
            }
            i2 = dICdq_data[i3].f1->size[2];
            if ((b_j < 1.0) || (i1 > i2)) {
              emlrtDynamicBoundsCheckR2012b((int32_T)b_j, 1, i2, &k_emlrtBCI,
                                            &st);
            }
            for (i2 = 0; i2 < 6; i2++) {
              for (i4 = 0; i4 < 6; i4++) {
                b_qd = 0.0;
                d1 = 0.0;
                for (i5 = 0; i5 < 6; i5++) {
                  c_loop_ub_tmp = i5 + 6 * i2;
                  k = i5 + 6 * i4;
                  b_qd += dXupdq_data[d_i - 1].f1[c_loop_ub_tmp] *
                          IC[d_i - 1].f1[k];
                  d1 +=
                      Xup_data[d_i - 1].f1[c_loop_ub_tmp] *
                      dICdq_data[d_i - 1].f1->data[k + 36 * ((int32_T)b_j - 1)];
                }
                c_loop_ub_tmp = i2 + 6 * i4;
                dXJdq[c_loop_ub_tmp] = d1;
                XJ[c_loop_ub_tmp] = b_qd;
              }
              for (i4 = 0; i4 < 6; i4++) {
                b_qd = 0.0;
                for (i5 = 0; i5 < 6; i5++) {
                  b_qd += XJ[i2 + 6 * i5] * Xup_data[d_i - 1].f1[i5 + 6 * i4];
                }
                c_loop_ub_tmp = i2 + 6 * i4;
                ddXJddq[c_loop_ub_tmp] =
                    dICdq_data[i3]
                        .f1->data[c_loop_ub_tmp + 36 * ((int32_T)b_j - 1)] +
                    b_qd;
              }
              for (i4 = 0; i4 < 6; i4++) {
                b_qd = 0.0;
                for (i5 = 0; i5 < 6; i5++) {
                  b_qd +=
                      dXJdq[i2 + 6 * i5] * Xup_data[d_i - 1].f1[i5 + 6 * i4];
                }
                XJ[i2 + 6 * i4] = b_qd;
              }
              for (i4 = 0; i4 < 6; i4++) {
                b_qd = 0.0;
                for (i5 = 0; i5 < 6; i5++) {
                  b_qd += Xup_data[d_i - 1].f1[i5 + 6 * i2] *
                          IC[d_i - 1].f1[i5 + 6 * i4];
                }
                dXJdq[i2 + 6 * i4] = b_qd;
              }
            }
            if ((i3 < 0) || (i3 > dICdq->size[1] - 1)) {
              emlrtDynamicBoundsCheckR2012b(i3, 0, dICdq->size[1] - 1,
                                            &ic_emlrtBCI, &st);
            }
            i2 = dICdq_data[i3].f1->size[2];
            if ((b_j < 1.0) || (i1 > i2)) {
              emlrtDynamicBoundsCheckR2012b((int32_T)b_j, 1, i2, &m_emlrtBCI,
                                            &st);
            }
            for (i1 = 0; i1 < 6; i1++) {
              for (i2 = 0; i2 < 6; i2++) {
                b_qd = 0.0;
                for (i4 = 0; i4 < 6; i4++) {
                  b_qd +=
                      dXJdq[i1 + 6 * i4] * dXupdq_data[d_i - 1].f1[i4 + 6 * i2];
                }
                if ((i3 < 0) || (i3 > dICdq->size[1] - 1)) {
                  emlrtDynamicBoundsCheckR2012b(i3, 0, dICdq->size[1] - 1,
                                                &wd_emlrtBCI, &st);
                }
                i4 = i1 + 6 * i2;
                dICdq_data[i3].f1->data[i4 + 36 * ((int32_T)b_j - 1)] =
                    (ddXJddq[i4] + XJ[i4]) + b_qd;
              }
            }
          } else {
            i2 = (int32_T)muDoubleScalarFloor(d);
            if (d != i2) {
              emlrtIntegerCheckR2012b(parent[d_i - 1], &i_emlrtDCI, &st);
            }
            if (((int32_T)d - 1 < 0) || ((int32_T)d - 1 > dICdq->size[1] - 1)) {
              emlrtDynamicBoundsCheckR2012b(
                  (int32_T)d - 1, 0, dICdq->size[1] - 1, &lb_emlrtBCI, &st);
            }
            if ((d_i - 1 < 0) || (d_i - 1 > dICdq->size[1] - 1)) {
              emlrtDynamicBoundsCheckR2012b(d_i - 1, 0, dICdq->size[1] - 1,
                                            &nb_emlrtBCI, &st);
            }
            if ((d_i - 1 < 0) || (d_i - 1 > Xup->size[1] - 1)) {
              emlrtDynamicBoundsCheckR2012b(d_i - 1, 0, Xup->size[1] - 1,
                                            &pb_emlrtBCI, &st);
            }
            if ((int32_T)d != i2) {
              emlrtIntegerCheckR2012b(parent[d_i - 1], &j_emlrtDCI, &st);
            }
            i2 = dICdq_data[d_i - 1].f1->size[2];
            if ((b_j < 1.0) || (i1 > i2)) {
              emlrtDynamicBoundsCheckR2012b((int32_T)b_j, 1, i2, &o_emlrtBCI,
                                            &st);
            }
            if ((d_i - 1 < 0) || (d_i - 1 > Xup->size[1] - 1)) {
              emlrtDynamicBoundsCheckR2012b(d_i - 1, 0, Xup->size[1] - 1,
                                            &bc_emlrtBCI, &st);
            }
            i2 = dICdq_data[(int32_T)d - 1].f1->size[2];
            if ((b_j < 1.0) || (i1 > i2)) {
              emlrtDynamicBoundsCheckR2012b((int32_T)b_j, 1, i2, &n_emlrtBCI,
                                            &st);
            }
            for (i2 = 0; i2 < 6; i2++) {
              for (i3 = 0; i3 < 6; i3++) {
                b_qd = 0.0;
                for (i4 = 0; i4 < 6; i4++) {
                  b_qd += Xup_data[d_i - 1].f1[i4 + 6 * i2] *
                          dICdq_data[d_i - 1]
                              .f1->data[(i4 + 6 * i3) + 36 * (i1 - 1)];
                }
                dXJdq[i2 + 6 * i3] = b_qd;
              }
            }
            if (((int32_T)d - 1 < 0) || ((int32_T)d - 1 > dICdq->size[1] - 1)) {
              emlrtDynamicBoundsCheckR2012b(
                  (int32_T)d - 1, 0, dICdq->size[1] - 1, &ac_emlrtBCI, &st);
            }
            i2 = dICdq_data[(int32_T)d - 1].f1->size[2];
            if ((b_j < 1.0) || (i1 > i2)) {
              emlrtDynamicBoundsCheckR2012b((int32_T)b_j, 1, i2, &p_emlrtBCI,
                                            &st);
            }
            for (i1 = 0; i1 < 6; i1++) {
              for (i2 = 0; i2 < 6; i2++) {
                b_qd = 0.0;
                for (i3 = 0; i3 < 6; i3++) {
                  b_qd +=
                      dXJdq[i1 + 6 * i3] * Xup_data[d_i - 1].f1[i3 + 6 * i2];
                }
                c_loop_ub_tmp = i1 + 6 * i2;
                ddXJddq[c_loop_ub_tmp] =
                    dICdq_data[(int32_T)d - 1]
                        .f1->data[c_loop_ub_tmp + 36 * ((int32_T)b_j - 1)] +
                    b_qd;
              }
            }
            for (i1 = 0; i1 < 6; i1++) {
              for (i2 = 0; i2 < 6; i2++) {
                if (((int32_T)d - 1 < 0) ||
                    ((int32_T)d - 1 > dICdq->size[1] - 1)) {
                  emlrtDynamicBoundsCheckR2012b(
                      (int32_T)d - 1, 0, dICdq->size[1] - 1, &td_emlrtBCI, &st);
                }
                i3 = i2 + 6 * i1;
                dICdq_data[(int32_T)d - 1]
                    .f1->data[i3 + 36 * ((int32_T)b_j - 1)] = ddXJddq[i3];
              }
            }
          }
          if (*emlrtBreakCheckR2012bFlagVar != 0) {
            emlrtBreakCheckR2012b(&st);
          }
        }
      }
      if (*emlrtBreakCheckR2012bFlagVar != 0) {
        emlrtBreakCheckR2012b(&st);
      }
    }
    if (unnamed_idx_1_tmp != i) {
      emlrtIntegerCheckR2012b(N, &y_emlrtDCI, &st);
    }
    i1 = H_qi->size[0] * H_qi->size[1];
    H_qi->size[0] = unnamed_idx_1_tmp;
    H_qi->size[1] = unnamed_idx_1_tmp;
    emxEnsureCapacity_real_T(&st, H_qi, i1, &s_emlrtRTEI);
    H_qi_data = H_qi->data;
    for (i1 = 0; i1 < b_loop_ub_tmp; i1++) {
      H_qi_data[i1] = 0.0;
    }
    if (unnamed_idx_1_tmp != i) {
      emlrtIntegerCheckR2012b(N, &cb_emlrtDCI, &st);
    }
    i1 = a__1->size[0] * a__1->size[1] * a__1->size[2];
    a__1->size[0] = unnamed_idx_1_tmp;
    a__1->size[1] = unnamed_idx_1_tmp;
    a__1->size[2] = unnamed_idx_1_tmp;
    emxEnsureCapacity_real_T(&st, a__1, i1, &v_emlrtRTEI);
    a__1_data = a__1->data;
    for (i1 = 0; i1 < loop_ub; i1++) {
      a__1_data[i1] = 0.0;
    }
    emlrtForLoopVectorCheckR2021a(1.0, 1.0, N, mxDOUBLE_CLASS, (int32_T)N,
                                  &g_emlrtRTEI, &st);
    for (c_i = 0; c_i < unnamed_idx_1_tmp; c_i++) {
      if (c_i > 1) {
        emlrtDynamicBoundsCheckR2012b(c_i, 0, 1, &kb_emlrtBCI, &st);
      }
      if (c_i + 1 > S->size[1]) {
        emlrtDynamicBoundsCheckR2012b(c_i + 1, 1, S->size[1], &q_emlrtBCI, &st);
      }
      for (i1 = 0; i1 < 6; i1++) {
        d = 0.0;
        for (i2 = 0; i2 < 6; i2++) {
          d += IC[c_i].f1[i1 + 6 * i2] * S_data[i2 + 6 * c_i];
        }
        vJ[i1] = d;
      }
      if (unnamed_idx_1_tmp != i) {
        emlrtIntegerCheckR2012b(N, &db_emlrtDCI, &st);
      }
      i1 = dfhdq->size[0] * dfhdq->size[1];
      dfhdq->size[0] = 6;
      dfhdq->size[1] = unnamed_idx_1_tmp;
      emxEnsureCapacity_real_T(&st, dfhdq, i1, &x_emlrtRTEI);
      dfhdq_data = dfhdq->data;
      for (i1 = 0; i1 < loop_ub_tmp; i1++) {
        dfhdq_data[i1] = 0.0;
      }
      emlrtForLoopVectorCheckR2021a(1.0, 1.0, N, mxDOUBLE_CLASS, (int32_T)N,
                                    &h_emlrtRTEI, &st);
      for (k = 0; k < unnamed_idx_1_tmp; k++) {
        if (c_i > dICdq->size[1] - 1) {
          emlrtDynamicBoundsCheckR2012b(c_i, 0, dICdq->size[1] - 1,
                                        &hc_emlrtBCI, &st);
        }
        i1 = dICdq_data[c_i].f1->size[2];
        if (k + 1 > i1) {
          emlrtDynamicBoundsCheckR2012b(k + 1, 1, i1, &r_emlrtBCI, &st);
        }
        if (c_i + 1 > S->size[1]) {
          emlrtDynamicBoundsCheckR2012b(c_i + 1, 1, S->size[1], &s_emlrtBCI,
                                        &st);
        }
        if ((int32_T)((uint32_T)k + 1U) > dfhdq->size[1]) {
          emlrtDynamicBoundsCheckR2012b((int32_T)((uint32_T)k + 1U), 1,
                                        dfhdq->size[1], &sc_emlrtBCI, &st);
        }
        for (i1 = 0; i1 < 6; i1++) {
          i2 = i1 + 6 * k;
          dfhdq_data[i2] = 0.0;
          for (i3 = 0; i3 < 6; i3++) {
            dfhdq_data[i2] += dICdq_data[c_i].f1->data[(i1 + 6 * i3) + 36 * k] *
                              S_data[i3 + 6 * c_i];
          }
        }
        if (*emlrtBreakCheckR2012bFlagVar != 0) {
          emlrtBreakCheckR2012b(&st);
        }
      }
      if (c_i + 1 > S->size[1]) {
        emlrtDynamicBoundsCheckR2012b(c_i + 1, 1, S->size[1], &t_emlrtBCI, &st);
      }
      b_qd = 0.0;
      for (i1 = 0; i1 < 6; i1++) {
        b_qd += S_data[i1 + 6 * c_i] * vJ[i1];
      }
      if (c_i + 1 > H_qi->size[0]) {
        emlrtDynamicBoundsCheckR2012b(c_i + 1, 1, H_qi->size[0], &ae_emlrtBCI,
                                      &st);
      }
      if (c_i + 1 > H_qi->size[1]) {
        emlrtDynamicBoundsCheckR2012b(c_i + 1, 1, H_qi->size[1], &be_emlrtBCI,
                                      &st);
      }
      H_qi_data[c_i + H_qi->size[0] * c_i] = b_qd + transmissionInertia[c_i];
      emlrtForLoopVectorCheckR2021a(1.0, 1.0, N, mxDOUBLE_CLASS, (int32_T)N,
                                    &i_emlrtRTEI, &st);
      for (k = 0; k < unnamed_idx_1_tmp; k++) {
        if (c_i + 1 > S->size[1]) {
          emlrtDynamicBoundsCheckR2012b(c_i + 1, 1, S->size[1], &u_emlrtBCI,
                                        &st);
        }
        if (k + 1 > dfhdq->size[1]) {
          emlrtDynamicBoundsCheckR2012b(k + 1, 1, dfhdq->size[1], &v_emlrtBCI,
                                        &st);
        }
        b_qd = 0.0;
        for (i1 = 0; i1 < 6; i1++) {
          b_qd += S_data[i1 + 6 * c_i] * dfhdq_data[i1 + 6 * k];
        }
        if (c_i + 1 > a__1->size[0]) {
          emlrtDynamicBoundsCheckR2012b(c_i + 1, 1, a__1->size[0], &de_emlrtBCI,
                                        &st);
        }
        if (c_i + 1 > a__1->size[1]) {
          emlrtDynamicBoundsCheckR2012b(c_i + 1, 1, a__1->size[1], &ee_emlrtBCI,
                                        &st);
        }
        if ((int32_T)((uint32_T)k + 1U) > a__1->size[2]) {
          emlrtDynamicBoundsCheckR2012b((int32_T)((uint32_T)k + 1U), 1,
                                        a__1->size[2], &fe_emlrtBCI, &st);
        }
        a__1_data[(c_i + a__1->size[0] * c_i) +
                  a__1->size[0] * a__1->size[1] * k] = b_qd;
        if (*emlrtBreakCheckR2012bFlagVar != 0) {
          emlrtBreakCheckR2012b(&st);
        }
      }
      b_j = (real_T)c_i + 1.0;
      int32_T exitg1;
      do {
        exitg1 = 0;
        if (*emlrtBreakCheckR2012bFlagVar != 0) {
          emlrtBreakCheckR2012b(&st);
        }
        if (((int32_T)b_j < 1) || ((int32_T)b_j > 2)) {
          emlrtDynamicBoundsCheckR2012b((int32_T)b_j, 1, 2, &ce_emlrtBCI, &st);
        }
        d = parent[(int32_T)b_j - 1];
        if (d > 0.0) {
          emlrtForLoopVectorCheckR2021a(1.0, 1.0, N, mxDOUBLE_CLASS, (int32_T)N,
                                        &j_emlrtRTEI, &st);
          for (k = 0; k < unnamed_idx_1_tmp; k++) {
            if ((uint32_T)k + 1U == (uint32_T)b_j) {
              if (((int32_T)b_j - 1 < 0) ||
                  ((int32_T)b_j - 1 > dXupdq->size[1] - 1)) {
                emlrtDynamicBoundsCheckR2012b((int32_T)b_j - 1, 0,
                                              dXupdq->size[1] - 1, &oc_emlrtBCI,
                                              &st);
              }
              if (((int32_T)b_j - 1 < 0) ||
                  ((int32_T)b_j - 1 > Xup->size[1] - 1)) {
                emlrtDynamicBoundsCheckR2012b(
                    (int32_T)b_j - 1, 0, Xup->size[1] - 1, &pc_emlrtBCI, &st);
              }
              if (k + 1 > dfhdq->size[1]) {
                emlrtDynamicBoundsCheckR2012b(k + 1, 1, dfhdq->size[1],
                                              &w_emlrtBCI, &st);
              }
              for (i1 = 0; i1 < 6; i1++) {
                b_qd = 0.0;
                d1 = 0.0;
                for (i2 = 0; i2 < 6; i2++) {
                  i3 = i2 + 6 * i1;
                  b_qd += dXupdq_data[(int32_T)b_j - 1].f1[i3] * vJ[i2];
                  d1 += Xup_data[(int32_T)b_j - 1].f1[i3] *
                        dfhdq_data[i2 + 6 * k];
                }
                b_Xup[i1] = d1;
                b_dXupdq[i1] = b_qd;
              }
              if ((int32_T)((uint32_T)k + 1U) > dfhdq->size[1]) {
                emlrtDynamicBoundsCheckR2012b((int32_T)((uint32_T)k + 1U), 1,
                                              dfhdq->size[1], &x_emlrtBCI, &st);
              }
              for (i1 = 0; i1 < 6; i1++) {
                dfhdq_data[i1 + 6 * k] = b_dXupdq[i1] + b_Xup[i1];
              }
            } else {
              if (((int32_T)b_j - 1 < 0) ||
                  ((int32_T)b_j - 1 > Xup->size[1] - 1)) {
                emlrtDynamicBoundsCheckR2012b(
                    (int32_T)b_j - 1, 0, Xup->size[1] - 1, &nc_emlrtBCI, &st);
              }
              if (k + 1 > dfhdq->size[1]) {
                emlrtDynamicBoundsCheckR2012b(k + 1, 1, dfhdq->size[1],
                                              &y_emlrtBCI, &st);
              }
              if ((int32_T)((uint32_T)k + 1U) > dfhdq->size[1]) {
                emlrtDynamicBoundsCheckR2012b((int32_T)((uint32_T)k + 1U), 1,
                                              dfhdq->size[1], &vc_emlrtBCI,
                                              &st);
              }
              for (i1 = 0; i1 < 6; i1++) {
                b_qd = 0.0;
                for (i2 = 0; i2 < 6; i2++) {
                  b_qd += Xup_data[(int32_T)b_j - 1].f1[i2 + 6 * i1] *
                          dfhdq_data[i2 + 6 * k];
                }
                b_Xup[i1] = b_qd;
              }
              for (i1 = 0; i1 < 6; i1++) {
                dfhdq_data[i1 + 6 * k] = b_Xup[i1];
              }
            }
            if (*emlrtBreakCheckR2012bFlagVar != 0) {
              emlrtBreakCheckR2012b(&st);
            }
          }
          if (((int32_T)b_j - 1 < 0) || ((int32_T)b_j - 1 > Xup->size[1] - 1)) {
            emlrtDynamicBoundsCheckR2012b((int32_T)b_j - 1, 0, Xup->size[1] - 1,
                                          &mc_emlrtBCI, &st);
          }
          for (i1 = 0; i1 < 6; i1++) {
            b_qd = 0.0;
            for (i2 = 0; i2 < 6; i2++) {
              b_qd += Xup_data[(int32_T)b_j - 1].f1[i2 + 6 * i1] * vJ[i2];
            }
            b_Xup[i1] = b_qd;
          }
          for (i1 = 0; i1 < 6; i1++) {
            vJ[i1] = b_Xup[i1];
          }
          b_j = d;
          if (d != (int32_T)muDoubleScalarFloor(d)) {
            emlrtIntegerCheckR2012b(d, &k_emlrtDCI, &st);
          }
          if (((int32_T)d < 1) || ((int32_T)d > S->size[1])) {
            emlrtDynamicBoundsCheckR2012b((int32_T)d, 1, S->size[1],
                                          &ab_emlrtBCI, &st);
          }
          b_qd = 0.0;
          for (i1 = 0; i1 < 6; i1++) {
            b_qd += S_data[i1 + 6 * ((int32_T)d - 1)] * vJ[i1];
          }
          if (c_i + 1 > H_qi->size[0]) {
            emlrtDynamicBoundsCheckR2012b(c_i + 1, 1, H_qi->size[0],
                                          &ge_emlrtBCI, &st);
          }
          if (((int32_T)d < 1) || ((int32_T)d > H_qi->size[1])) {
            emlrtDynamicBoundsCheckR2012b((int32_T)d, 1, H_qi->size[1],
                                          &he_emlrtBCI, &st);
          }
          H_qi_data[c_i + H_qi->size[0] * ((int32_T)d - 1)] = b_qd;
          if (c_i + 1 > H_qi->size[0]) {
            emlrtDynamicBoundsCheckR2012b(c_i + 1, 1, H_qi->size[0],
                                          &ie_emlrtBCI, &st);
          }
          if (((int32_T)d < 1) || ((int32_T)d > H_qi->size[1])) {
            emlrtDynamicBoundsCheckR2012b((int32_T)d, 1, H_qi->size[1],
                                          &je_emlrtBCI, &st);
          }
          if (((int32_T)d < 1) || ((int32_T)d > H_qi->size[0])) {
            emlrtDynamicBoundsCheckR2012b((int32_T)d, 1, H_qi->size[0],
                                          &ke_emlrtBCI, &st);
          }
          if (c_i + 1 > H_qi->size[1]) {
            emlrtDynamicBoundsCheckR2012b(c_i + 1, 1, H_qi->size[1],
                                          &le_emlrtBCI, &st);
          }
          H_qi_data[((int32_T)d + H_qi->size[0] * c_i) - 1] =
              H_qi_data[c_i + H_qi->size[0] * ((int32_T)d - 1)];
          emlrtForLoopVectorCheckR2021a(1.0, 1.0, N, mxDOUBLE_CLASS, (int32_T)N,
                                        &k_emlrtRTEI, &st);
          for (k = 0; k < unnamed_idx_1_tmp; k++) {
            if (((int32_T)d < 1) || ((int32_T)d > S->size[1])) {
              emlrtDynamicBoundsCheckR2012b((int32_T)d, 1, S->size[1],
                                            &bb_emlrtBCI, &st);
            }
            if (k + 1 > dfhdq->size[1]) {
              emlrtDynamicBoundsCheckR2012b(k + 1, 1, dfhdq->size[1],
                                            &cb_emlrtBCI, &st);
            }
            b_qd = 0.0;
            for (i1 = 0; i1 < 6; i1++) {
              b_qd +=
                  S_data[i1 + 6 * ((int32_T)d - 1)] * dfhdq_data[i1 + 6 * k];
            }
            if (c_i + 1 > a__1->size[0]) {
              emlrtDynamicBoundsCheckR2012b(c_i + 1, 1, a__1->size[0],
                                            &me_emlrtBCI, &st);
            }
            if (((int32_T)d < 1) || ((int32_T)d > a__1->size[1])) {
              emlrtDynamicBoundsCheckR2012b((int32_T)d, 1, a__1->size[1],
                                            &ne_emlrtBCI, &st);
            }
            if ((int32_T)((uint32_T)k + 1U) > a__1->size[2]) {
              emlrtDynamicBoundsCheckR2012b((int32_T)((uint32_T)k + 1U), 1,
                                            a__1->size[2], &oe_emlrtBCI, &st);
            }
            a__1_data[(c_i + a__1->size[0] * ((int32_T)d - 1)) +
                      a__1->size[0] * a__1->size[1] * k] = b_qd;
            if (c_i + 1 > a__1->size[0]) {
              emlrtDynamicBoundsCheckR2012b(c_i + 1, 1, a__1->size[0],
                                            &pe_emlrtBCI, &st);
            }
            if (((int32_T)d < 1) || ((int32_T)d > a__1->size[1])) {
              emlrtDynamicBoundsCheckR2012b((int32_T)d, 1, a__1->size[1],
                                            &qe_emlrtBCI, &st);
            }
            if ((int32_T)((uint32_T)k + 1U) > a__1->size[2]) {
              emlrtDynamicBoundsCheckR2012b((int32_T)((uint32_T)k + 1U), 1,
                                            a__1->size[2], &re_emlrtBCI, &st);
            }
            if (((int32_T)d < 1) || ((int32_T)d > a__1->size[0])) {
              emlrtDynamicBoundsCheckR2012b((int32_T)d, 1, a__1->size[0],
                                            &se_emlrtBCI, &st);
            }
            if (c_i + 1 > a__1->size[1]) {
              emlrtDynamicBoundsCheckR2012b(c_i + 1, 1, a__1->size[1],
                                            &te_emlrtBCI, &st);
            }
            if ((int32_T)((uint32_T)k + 1U) > a__1->size[2]) {
              emlrtDynamicBoundsCheckR2012b((int32_T)((uint32_T)k + 1U), 1,
                                            a__1->size[2], &ue_emlrtBCI, &st);
            }
            a__1_data[(((int32_T)d + a__1->size[0] * c_i) +
                       a__1->size[0] * a__1->size[1] * k) -
                      1] = a__1_data[(c_i + a__1->size[0] * ((int32_T)d - 1)) +
                                     a__1->size[0] * a__1->size[1] * k];
            if (*emlrtBreakCheckR2012bFlagVar != 0) {
              emlrtBreakCheckR2012b(&st);
            }
          }
          if (*emlrtBreakCheckR2012bFlagVar != 0) {
            emlrtBreakCheckR2012b(&st);
          }
        } else {
          exitg1 = 1;
        }
      } while (exitg1 == 0);
    }
    if (unnamed_idx_1_tmp != i) {
      emlrtIntegerCheckR2012b(N, &m_emlrtDCI, &st);
    }
    i1 = H_dot_qi->size[0] * H_dot_qi->size[1];
    H_dot_qi->size[0] = unnamed_idx_1_tmp;
    emxEnsureCapacity_real_T(&st, H_dot_qi, i1, &w_emlrtRTEI);
    if (unnamed_idx_1_tmp != i) {
      emlrtIntegerCheckR2012b(N, &n_emlrtDCI, &st);
    }
    i1 = H_dot_qi->size[0] * H_dot_qi->size[1];
    H_dot_qi->size[1] = unnamed_idx_1_tmp;
    emxEnsureCapacity_real_T(&st, H_dot_qi, i1, &w_emlrtRTEI);
    S_data = H_dot_qi->data;
    if (unnamed_idx_1_tmp != i) {
      emlrtIntegerCheckR2012b(N, &eb_emlrtDCI, &st);
    }
    for (i1 = 0; i1 < b_loop_ub_tmp; i1++) {
      S_data[i1] = 0.0;
    }
    emlrtForLoopVectorCheckR2021a(1.0, 1.0, N, mxDOUBLE_CLASS, (int32_T)N,
                                  &l_emlrtRTEI, &st);
    for (d_i = 0; d_i < unnamed_idx_1_tmp; d_i++) {
      if (d_i + 1 > a__1->size[2]) {
        emlrtDynamicBoundsCheckR2012b(d_i + 1, 1, a__1->size[2], &db_emlrtBCI,
                                      &st);
      }
      if (d_i + 1 > 2) {
        emlrtDynamicBoundsCheckR2012b(d_i + 1, 1, 2, &eb_emlrtBCI, &st);
      }
      b_qd = qd[d_i + (b_i << 1)];
      i1 = dHdq_q_i->size[0] * dHdq_q_i->size[1];
      dHdq_q_i->size[0] = a__1->size[0];
      k = a__1->size[1];
      dHdq_q_i->size[1] = a__1->size[1];
      emxEnsureCapacity_real_T(&st, dHdq_q_i, i1, &y_emlrtRTEI);
      dfhdq_data = dHdq_q_i->data;
      for (i1 = 0; i1 < k; i1++) {
        c_loop_ub_tmp = a__1->size[0];
        for (i2 = 0; i2 < c_loop_ub_tmp; i2++) {
          dfhdq_data[i2 + dHdq_q_i->size[0] * i1] =
              a__1_data[(i2 + a__1->size[0] * i1) +
                        a__1->size[0] * a__1->size[1] * d_i] *
              b_qd;
        }
      }
      if ((H_dot_qi->size[0] != dHdq_q_i->size[0]) &&
          ((H_dot_qi->size[0] != 1) && (dHdq_q_i->size[0] != 1))) {
        emlrtDimSizeImpxCheckR2021b(H_dot_qi->size[0], dHdq_q_i->size[0],
                                    &c_emlrtECI, &st);
      }
      if ((H_dot_qi->size[1] != dHdq_q_i->size[1]) &&
          ((H_dot_qi->size[1] != 1) && (dHdq_q_i->size[1] != 1))) {
        emlrtDimSizeImpxCheckR2021b(H_dot_qi->size[1], dHdq_q_i->size[1],
                                    &d_emlrtECI, &st);
      }
      if ((H_dot_qi->size[0] == dHdq_q_i->size[0]) &&
          (H_dot_qi->size[1] == dHdq_q_i->size[1])) {
        k = H_dot_qi->size[0] * H_dot_qi->size[1];
        for (i1 = 0; i1 < k; i1++) {
          S_data[i1] += dfhdq_data[i1];
        }
      } else {
        b_st.site = &e_emlrtRSI;
        plus(&b_st, H_dot_qi, dHdq_q_i);
        S_data = H_dot_qi->data;
      }
      if (*emlrtBreakCheckR2012bFlagVar != 0) {
        emlrtBreakCheckR2012b(&st);
      }
    }
    b_H[0] = H->size[0];
    b_H[1] = H->size[1];
    emlrtSubAssignSizeCheckR2012b(&b_H[0], 2, &H_qi->size[0], 2, &emlrtECI,
                                  (emlrtCTX)sp);
    k = H_qi->size[1];
    for (i1 = 0; i1 < k; i1++) {
      c_loop_ub_tmp = H_qi->size[0];
      for (i2 = 0; i2 < c_loop_ub_tmp; i2++) {
        H_data[(i2 + H->size[0] * i1) + H->size[0] * H->size[1] * b_i] =
            H_qi_data[i2 + H_qi->size[0] * i1];
      }
    }
    b_H[0] = H_dot->size[0];
    b_H[1] = H_dot->size[1];
    emlrtSubAssignSizeCheckR2012b(&b_H[0], 2, &H_dot_qi->size[0], 2,
                                  &b_emlrtECI, (emlrtCTX)sp);
    k = H_dot_qi->size[1];
    for (i1 = 0; i1 < k; i1++) {
      c_loop_ub_tmp = H_dot_qi->size[0];
      for (i2 = 0; i2 < c_loop_ub_tmp; i2++) {
        H_dot_data[(i2 + H_dot->size[0] * i1) +
                   H_dot->size[0] * H_dot->size[1] * b_i] =
            S_data[i2 + H_dot_qi->size[0] * i1];
      }
    }
    if (*emlrtBreakCheckR2012bFlagVar != 0) {
      emlrtBreakCheckR2012b((emlrtConstCTX)sp);
    }
  }
  emxFree_real_T(sp, &dHdq_q_i);
  emxFree_real_T(sp, &dfhdq);
  emxFree_cell_wrap_4(sp, &dICdq);
  emxFree_cell_wrap_3(sp, &dfvpdx);
  emxFree_cell_wrap_3(sp, &dvdx);
  emxFree_cell_wrap_1(sp, &dXupdq);
  emxFree_real_T(sp, &S);
  emxFree_cell_wrap_2(sp, &fvp);
  emxFree_cell_wrap_2(sp, &v);
  emxFree_cell_wrap_1(sp, &Xup);
  emxFree_real_T(sp, &H_dot_qi);
  emxFree_real_T(sp, &H_qi);
  emxFree_real_T(sp, &a__1);
  emlrtHeapReferenceStackLeaveFcnR2012b((emlrtConstCTX)sp);
}

/* End of code generation (getD_dot_crb_coder_2pend.c) */
