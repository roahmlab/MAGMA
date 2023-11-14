//
// Academic License - for use in teaching, academic research, and meeting
// course requirements at degree granting institutions only.  Not for
// government, commercial, or other organizational use.
//
// getD_dot_crb_coder.cpp
//
// Code generation for function 'getD_dot_crb_coder'
//

// Include files
#include "getD_dot_crb_coder.h"
#include "d_jcalc.h"
#include "getD_dot_crb_coder_2pend_qi.h"
#include "getD_dot_crb_coder_data.h"
#include "getD_dot_crb_coder_types.h"
#include "rt_nonfinite.h"
#include "coder_array.h"
#include "mwmathutil.h"

// Type Definitions
struct cell_wrap_3 {
  real_T f1[6];
};

struct cell_wrap_4 {
  coder::array<real_T, 2U> f1;
};

struct cell_wrap_5 {
  coder::array<real_T, 3U> f1;
};

// Variable Definitions
static emlrtRSInfo emlrtRSI{
    12,                   // lineNo
    "getD_dot_crb_coder", // fcnName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder.m" // pathName
};

static emlrtRSInfo b_emlrtRSI{
    57,                            // lineNo
    "getD_dot_crb_coder_2pend_qi", // fcnName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m" // pathName
};

static emlrtBCInfo emlrtBCI{
    -1,                   // iFirst
    -1,                   // iLast
    12,                   // lineNo
    110,                  // colNo
    "q",                  // aName
    "getD_dot_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder.m", // pName
    0                                       // checkKind
};

static emlrtBCInfo b_emlrtBCI{
    -1,                   // iFirst
    -1,                   // iLast
    12,                   // lineNo
    119,                  // colNo
    "qd",                 // aName
    "getD_dot_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder.m", // pName
    0                                       // checkKind
};

static emlrtBCInfo c_emlrtBCI{
    -1,                   // iFirst
    -1,                   // iLast
    13,                   // lineNo
    15,                   // colNo
    "H",                  // aName
    "getD_dot_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder.m", // pName
    0                                       // checkKind
};

static emlrtECInfo emlrtECI{
    -1,                   // nDims
    13,                   // lineNo
    9,                    // colNo
    "getD_dot_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder.m" // pName
};

static emlrtBCInfo d_emlrtBCI{
    -1,                   // iFirst
    -1,                   // iLast
    14,                   // lineNo
    19,                   // colNo
    "H_dot",              // aName
    "getD_dot_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder.m", // pName
    0                                       // checkKind
};

static emlrtECInfo b_emlrtECI{
    -1,                   // nDims
    14,                   // lineNo
    9,                    // colNo
    "getD_dot_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder.m" // pName
};

static emlrtRTEInfo emlrtRTEI{
    24,                            // lineNo
    9,                             // colNo
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m" // pName
};

static emlrtRTEInfo b_emlrtRTEI{
    38,                            // lineNo
    9,                             // colNo
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m" // pName
};

static emlrtBCInfo e_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    61,                            // lineNo
    12,                            // colNo
    "S",                           // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo f_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    61,                            // lineNo
    18,                            // colNo
    "qd",                          // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo g_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    70,                            // lineNo
    28,                            // colNo
    "S",                           // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo h_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    70,                            // lineNo
    15,                            // colNo
    "dvdx{i}",                     // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtDCInfo emlrtDCI{
    73,                            // lineNo
    21,                            // colNo
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    1                                                // checkKind
};

static emlrtRTEInfo c_emlrtRTEI{
    76,                            // lineNo
    13,                            // colNo
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m" // pName
};

static emlrtDCInfo b_emlrtDCI{
    78,                            // lineNo
    36,                            // colNo
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    1                                                // checkKind
};

static emlrtDCInfo c_emlrtDCI{
    78,                            // lineNo
    61,                            // colNo
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    1                                                // checkKind
};

static emlrtBCInfo i_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    78,                            // lineNo
    74,                            // colNo
    "dvdx{parent(i)}",             // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo j_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    78,                            // lineNo
    19,                            // colNo
    "dvdx{i}",                     // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtDCInfo d_emlrtDCI{
    79,                            // lineNo
    40,                            // colNo
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    1                                                // checkKind
};

static emlrtBCInfo k_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    79,                            // lineNo
    53,                            // colNo
    "dvdx{parent(i)}",             // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo l_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    79,                            // lineNo
    66,                            // colNo
    "S",                           // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo m_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    79,                            // lineNo
    19,                            // colNo
    "dvdx{i}",                     // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtDCInfo e_emlrtDCI{
    81,                            // lineNo
    36,                            // colNo
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    1                                                // checkKind
};

static emlrtBCInfo n_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    81,                            // lineNo
    49,                            // colNo
    "dvdx{parent(i)}",             // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtDCInfo f_emlrtDCI{
    82,                            // lineNo
    40,                            // colNo
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    1                                                // checkKind
};

static emlrtBCInfo o_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    82,                            // lineNo
    53,                            // colNo
    "dvdx{parent(i)}",             // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtRTEInfo d_emlrtRTEI{
    97,                            // lineNo
    9,                             // colNo
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m" // pName
};

static emlrtRTEInfo e_emlrtRTEI{
    103,                           // lineNo
    9,                             // colNo
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m" // pName
};

static emlrtRTEInfo f_emlrtRTEI{
    108,                           // lineNo
    13,                            // colNo
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m" // pName
};

static emlrtDCInfo g_emlrtDCI{
    110,                           // lineNo
    45,                            // colNo
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    1                                                // checkKind
};

static emlrtBCInfo p_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    110,                           // lineNo
    60,                            // colNo
    "dICdq{parent(i)}",            // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo q_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    110,                           // lineNo
    112,                           // colNo
    "dICdq{i}",                    // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtDCInfo h_emlrtDCI{
    110,                           // lineNo
    19,                            // colNo
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    1                                                // checkKind
};

static emlrtBCInfo r_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    110,                           // lineNo
    34,                            // colNo
    "dICdq{parent(i)}",            // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtDCInfo i_emlrtDCI{
    112,                           // lineNo
    45,                            // colNo
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    1                                                // checkKind
};

static emlrtBCInfo s_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    112,                           // lineNo
    60,                            // colNo
    "dICdq{parent(i)}",            // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo t_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    112,                           // lineNo
    86,                            // colNo
    "dICdq{i}",                    // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtDCInfo j_emlrtDCI{
    112,                           // lineNo
    19,                            // colNo
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    1                                                // checkKind
};

static emlrtBCInfo u_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    112,                           // lineNo
    34,                            // colNo
    "dICdq{parent(i)}",            // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtRTEInfo g_emlrtRTEI{
    123,                           // lineNo
    9,                             // colNo
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m" // pName
};

static emlrtBCInfo v_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    124,                           // lineNo
    20,                            // colNo
    "S",                           // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtRTEInfo h_emlrtRTEI{
    129,                           // lineNo
    11,                            // colNo
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m" // pName
};

static emlrtBCInfo w_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    130,                           // lineNo
    31,                            // colNo
    "dICdq{i}",                    // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo x_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    130,                           // lineNo
    40,                            // colNo
    "S",                           // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo y_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    135,                           // lineNo
    16,                            // colNo
    "S",                           // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtRTEInfo i_emlrtRTEI{
    138,                           // lineNo
    11,                            // colNo
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m" // pName
};

static emlrtBCInfo ab_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    139,                           // lineNo
    23,                            // colNo
    "S",                           // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo bb_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    139,                           // lineNo
    37,                            // colNo
    "dfhdq",                       // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtRTEInfo j_emlrtRTEI{
    145,                           // lineNo
    13,                            // colNo
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m" // pName
};

static emlrtBCInfo cb_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    147,                           // lineNo
    58,                            // colNo
    "dfhdq",                       // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo db_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    147,                           // lineNo
    17,                            // colNo
    "dfhdq",                       // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo eb_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    149,                           // lineNo
    40,                            // colNo
    "dfhdq",                       // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtDCInfo k_emlrtDCI{
    156,                           // lineNo
    18,                            // colNo
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    1                                                // checkKind
};

static emlrtBCInfo fb_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    156,                           // lineNo
    18,                            // colNo
    "S",                           // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo gb_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    135,                           // lineNo
    5,                             // colNo
    "H",                           // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo hb_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    135,                           // lineNo
    7,                             // colNo
    "H",                           // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtECInfo c_emlrtECI{
    -1,                            // nDims
    135,                           // lineNo
    3,                             // colNo
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m" // pName
};

static emlrtBCInfo ib_emlrtBCI{
    -1,                                       // iFirst
    -1,                                       // iLast
    135,                                      // lineNo
    3,                                        // colNo
    "S(:,i)\' * fh + transmissionInertia{i}", // aName
    "getD_dot_crb_coder_2pend_qi",            // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtRTEInfo k_emlrtRTEI{
    160,                           // lineNo
    13,                            // colNo
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m" // pName
};

static emlrtBCInfo jb_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    161,                           // lineNo
    25,                            // colNo
    "S",                           // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo kb_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    161,                           // lineNo
    39,                            // colNo
    "dfhdq",                       // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtRTEInfo l_emlrtRTEI{
    171,                           // lineNo
    10,                            // colNo
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m" // pName
};

static emlrtBCInfo lb_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    172,                           // lineNo
    25,                            // colNo
    "dHdq",                        // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo mb_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    172,                           // lineNo
    32,                            // colNo
    "qd",                          // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtECInfo d_emlrtECI{
    1,                             // nDims
    173,                           // lineNo
    13,                            // colNo
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m" // pName
};

static emlrtECInfo e_emlrtECI{
    2,                             // nDims
    173,                           // lineNo
    13,                            // colNo
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m" // pName
};

static emlrtBCInfo nb_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    56,                            // lineNo
    14,                            // colNo
    "jtype",                       // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo ob_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    105,                           // lineNo
    41,                            // colNo
    "Xup",                         // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo pb_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    62,                            // lineNo
    23,                            // colNo
    "Xtree",                       // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo qb_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    105,                           // lineNo
    48,                            // colNo
    "IC",                          // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo rb_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    105,                           // lineNo
    55,                            // colNo
    "Xup",                         // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo sb_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    65,                            // lineNo
    29,                            // colNo
    "Xtree",                       // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo tb_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    73,                            // lineNo
    16,                            // colNo
    "Xup",                         // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo ub_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    73,                            // lineNo
    21,                            // colNo
    "v",                           // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo vb_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    70,                            // lineNo
    10,                            // colNo
    "dvdx",                        // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo wb_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    124,                           // lineNo
    11,                            // colNo
    "IC",                          // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo xb_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    112,                           // lineNo
    45,                            // colNo
    "dICdq",                       // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo yb_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    110,                           // lineNo
    45,                            // colNo
    "dICdq",                       // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo ac_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    112,                           // lineNo
    79,                            // colNo
    "dICdq",                       // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo bc_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    110,                           // lineNo
    72,                            // colNo
    "dXupdq",                      // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo cc_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    112,                           // lineNo
    69,                            // colNo
    "Xup",                         // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo dc_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    81,                            // lineNo
    36,                            // colNo
    "dvdx",                        // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo ec_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    78,                            // lineNo
    61,                            // colNo
    "dvdx",                        // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo fc_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    110,                           // lineNo
    105,                           // colNo
    "dICdq",                       // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo gc_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    110,                           // lineNo
    95,                            // colNo
    "Xup",                         // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo hc_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    81,                            // lineNo
    28,                            // colNo
    "Xup",                         // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo ic_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    78,                            // lineNo
    14,                            // colNo
    "dvdx",                        // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo jc_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    78,                            // lineNo
    31,                            // colNo
    "dXupdq",                      // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo kc_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    78,                            // lineNo
    36,                            // colNo
    "v",                           // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo lc_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    78,                            // lineNo
    53,                            // colNo
    "Xup",                         // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo mc_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    112,                           // lineNo
    19,                            // colNo
    "dICdq",                       // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo nc_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    112,                           // lineNo
    93,                            // colNo
    "Xup",                         // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo oc_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    82,                            // lineNo
    40,                            // colNo
    "dvdx",                        // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo pc_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    79,                            // lineNo
    40,                            // colNo
    "dvdx",                        // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo qc_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    82,                            // lineNo
    32,                            // colNo
    "Xup",                         // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo rc_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    79,                            // lineNo
    14,                            // colNo
    "dvdx",                        // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo sc_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    79,                            // lineNo
    32,                            // colNo
    "Xup",                         // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo tc_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    130,                           // lineNo
    24,                            // colNo
    "dICdq",                       // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo uc_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    110,                           // lineNo
    19,                            // colNo
    "dICdq",                       // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo vc_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    110,                           // lineNo
    79,                            // colNo
    "IC",                          // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo wc_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    110,                           // lineNo
    86,                            // colNo
    "Xup",                         // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo xc_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    110,                           // lineNo
    119,                           // colNo
    "Xup",                         // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo yc_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    110,                           // lineNo
    135,                           // colNo
    "IC",                          // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo ad_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    110,                           // lineNo
    145,                           // colNo
    "dXupdq",                      // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo bd_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    135,                           // lineNo
    47,                            // colNo
    "transmissionInertia",         // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo cd_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    154,                           // lineNo
    14,                            // colNo
    "Xup",                         // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo dd_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    149,                           // lineNo
    26,                            // colNo
    "Xup",                         // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo ed_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    147,                           // lineNo
    29,                            // colNo
    "dXupdq",                      // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo fd_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    147,                           // lineNo
    44,                            // colNo
    "Xup",                         // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo gd_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    81,                            // lineNo
    19,                            // colNo
    "dvdx{i}",                     // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo hd_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    81,                            // lineNo
    14,                            // colNo
    "dvdx",                        // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo id_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    130,                           // lineNo
    13,                            // colNo
    "dfhdq",                       // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo jd_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    82,                            // lineNo
    19,                            // colNo
    "dvdx{i}",                     // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo kd_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    82,                            // lineNo
    14,                            // colNo
    "dvdx",                        // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo ld_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    149,                           // lineNo
    17,                            // colNo
    "dfhdq",                       // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo md_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    57,                            // lineNo
    29,                            // colNo
    "S",                           // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtDCInfo l_emlrtDCI{
    17,                            // lineNo
    19,                            // colNo
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    1                                                // checkKind
};

static emlrtBCInfo nd_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    29,                            // lineNo
    10,                            // colNo
    "dvdx",                        // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo od_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    30,                            // lineNo
    12,                            // colNo
    "dfvpdx",                      // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo pd_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    98,                            // lineNo
    11,                            // colNo
    "dICdq",                       // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtDCInfo m_emlrtDCI{
    169,                           // lineNo
    15,                            // colNo
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    1                                                // checkKind
};

static emlrtDCInfo n_emlrtDCI{
    169,                           // lineNo
    17,                            // colNo
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    1                                                // checkKind
};

static emlrtDCInfo o_emlrtDCI{
    14,                            // lineNo
    14,                            // colNo
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    1                                                // checkKind
};

static emlrtDCInfo p_emlrtDCI{
    6,                    // lineNo
    15,                   // colNo
    "getD_dot_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder.m", // pName
    1                                       // checkKind
};

static emlrtDCInfo q_emlrtDCI{
    6,                    // lineNo
    15,                   // colNo
    "getD_dot_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder.m", // pName
    4                                       // checkKind
};

static emlrtDCInfo r_emlrtDCI{
    6,                    // lineNo
    17,                   // colNo
    "getD_dot_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder.m", // pName
    1                                       // checkKind
};

static emlrtDCInfo s_emlrtDCI{
    8,                    // lineNo
    19,                   // colNo
    "getD_dot_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder.m", // pName
    1                                       // checkKind
};

static emlrtDCInfo t_emlrtDCI{
    8,                    // lineNo
    21,                   // colNo
    "getD_dot_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder.m", // pName
    1                                       // checkKind
};

static emlrtDCInfo u_emlrtDCI{
    17,                            // lineNo
    1,                             // colNo
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    1                                                // checkKind
};

static emlrtBCInfo qd_emlrtBCI{
    -1,                   // iFirst
    -1,                   // iLast
    12,                   // lineNo
    9,                    // colNo
    "dvdx",               // aName
    "getD_dot_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder.m", // pName
    0                                       // checkKind
};

static emlrtBCInfo rd_emlrtBCI{
    -1,                   // iFirst
    -1,                   // iLast
    12,                   // lineNo
    9,                    // colNo
    "dfvpdx",             // aName
    "getD_dot_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder.m", // pName
    0                                       // checkKind
};

static emlrtBCInfo sd_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    25,                            // lineNo
    5,                             // colNo
    "Xup",                         // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo td_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    26,                            // lineNo
    5,                             // colNo
    "v",                           // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo ud_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    27,                            // lineNo
    5,                             // colNo
    "fvp",                         // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo vd_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    28,                            // lineNo
    5,                             // colNo
    "dXupdq",                      // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtDCInfo v_emlrtDCI{
    29,                            // lineNo
    21,                            // colNo
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    1                                                // checkKind
};

static emlrtBCInfo wd_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    29,                            // lineNo
    5,                             // colNo
    "dvdx",                        // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo xd_emlrtBCI{
    -1,                   // iFirst
    -1,                   // iLast
    12,                   // lineNo
    9,                    // colNo
    "dICdq",              // aName
    "getD_dot_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder.m", // pName
    0                                       // checkKind
};

static emlrtDCInfo w_emlrtDCI{
    30,                            // lineNo
    23,                            // colNo
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    1                                                // checkKind
};

static emlrtDCInfo x_emlrtDCI{
    98,                            // lineNo
    22,                            // colNo
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    1                                                // checkKind
};

static emlrtBCInfo yd_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    57,                            // lineNo
    51,                            // colNo
    "q",                           // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo ae_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    30,                            // lineNo
    5,                             // colNo
    "dfvpdx",                      // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtDCInfo y_emlrtDCI{
    120,                           // lineNo
    11,                            // colNo
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    1                                                // checkKind
};

static emlrtBCInfo be_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    104,                           // lineNo
    13,                            // colNo
    "parent",                      // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo ce_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    62,                            // lineNo
    3,                             // colNo
    "Xup",                         // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo de_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    65,                            // lineNo
    3,                             // colNo
    "dXupdq",                      // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtDCInfo ab_emlrtDCI{
    121,                           // lineNo
    14,                            // colNo
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    1                                                // checkKind
};

static emlrtBCInfo ee_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    68,                            // lineNo
    13,                            // colNo
    "parent",                      // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo fe_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    105,                           // lineNo
    21,                            // colNo
    "IC",                          // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtDCInfo bb_emlrtDCI{
    105,                           // lineNo
    21,                            // colNo
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    1                                                // checkKind
};

static emlrtBCInfo ge_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    105,                           // lineNo
    21,                            // colNo
    "parent",                      // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo he_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    69,                            // lineNo
    5,                             // colNo
    "v",                           // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo ie_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    105,                           // lineNo
    5,                             // colNo
    "IC",                          // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtDCInfo cb_emlrtDCI{
    105,                           // lineNo
    5,                             // colNo
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    1                                                // checkKind
};

static emlrtBCInfo je_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    105,                           // lineNo
    5,                             // colNo
    "parent",                      // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo ke_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    98,                            // lineNo
    5,                             // colNo
    "dICdq",                       // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo le_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    73,                            // lineNo
    28,                            // colNo
    "parent",                      // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo me_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    73,                            // lineNo
    5,                             // colNo
    "v",                           // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo ne_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    70,                            // lineNo
    5,                             // colNo
    "dvdx",                        // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo oe_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    112,                           // lineNo
    52,                            // colNo
    "parent",                      // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo pe_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    110,                           // lineNo
    52,                            // colNo
    "parent",                      // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo qe_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    81,                            // lineNo
    43,                            // colNo
    "parent",                      // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo re_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    78,                            // lineNo
    68,                            // colNo
    "parent",                      // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo se_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    112,                           // lineNo
    26,                            // colNo
    "parent",                      // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo te_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    78,                            // lineNo
    43,                            // colNo
    "parent",                      // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo ue_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    110,                           // lineNo
    26,                            // colNo
    "parent",                      // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtDCInfo db_emlrtDCI{
    127,                           // lineNo
    17,                            // colNo
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    1                                                // checkKind
};

static emlrtDCInfo eb_emlrtDCI{
    169,                           // lineNo
    1,                             // colNo
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    1                                                // checkKind
};

static emlrtBCInfo ve_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    81,                            // lineNo
    9,                             // colNo
    "dvdx",                        // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo we_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    82,                            // lineNo
    47,                            // colNo
    "parent",                      // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo xe_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    78,                            // lineNo
    9,                             // colNo
    "dvdx",                        // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo ye_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    79,                            // lineNo
    47,                            // colNo
    "parent",                      // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo af_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    112,                           // lineNo
    13,                            // colNo
    "dICdq",                       // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo bf_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    82,                            // lineNo
    9,                             // colNo
    "dvdx",                        // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo cf_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    79,                            // lineNo
    9,                             // colNo
    "dvdx",                        // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo df_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    110,                           // lineNo
    13,                            // colNo
    "dICdq",                       // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo ef_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    143,                           // lineNo
    16,                            // colNo
    "parent",                      // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo ff_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    139,                           // lineNo
    10,                            // colNo
    "dHdq",                        // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo gf_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    139,                           // lineNo
    12,                            // colNo
    "dHdq",                        // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo hf_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    139,                           // lineNo
    14,                            // colNo
    "dHdq",                        // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo if_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    155,                           // lineNo
    16,                            // colNo
    "parent",                      // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo jf_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    156,                           // lineNo
    7,                             // colNo
    "H",                           // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo kf_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    156,                           // lineNo
    9,                             // colNo
    "H",                           // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo lf_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    157,                           // lineNo
    16,                            // colNo
    "H",                           // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo mf_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    157,                           // lineNo
    18,                            // colNo
    "H",                           // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo nf_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    157,                           // lineNo
    7,                             // colNo
    "H",                           // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo of_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    157,                           // lineNo
    9,                             // colNo
    "H",                           // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo pf_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    161,                           // lineNo
    12,                            // colNo
    "dHdq",                        // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo qf_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    161,                           // lineNo
    14,                            // colNo
    "dHdq",                        // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo rf_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    161,                           // lineNo
    16,                            // colNo
    "dHdq",                        // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo sf_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    162,                           // lineNo
    26,                            // colNo
    "dHdq",                        // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo tf_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    162,                           // lineNo
    28,                            // colNo
    "dHdq",                        // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo uf_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    162,                           // lineNo
    30,                            // colNo
    "dHdq",                        // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo vf_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    162,                           // lineNo
    12,                            // colNo
    "dHdq",                        // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo wf_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    162,                           // lineNo
    14,                            // colNo
    "dHdq",                        // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtBCInfo xf_emlrtBCI{
    -1,                            // iFirst
    -1,                            // iLast
    162,                           // lineNo
    16,                            // colNo
    "dHdq",                        // aName
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m", // pName
    0                                                // checkKind
};

static emlrtRTEInfo m_emlrtRTEI{
    6,                    // lineNo
    9,                    // colNo
    "getD_dot_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder.m" // pName
};

static emlrtRTEInfo n_emlrtRTEI{
    8,                    // lineNo
    13,                   // colNo
    "getD_dot_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder.m" // pName
};

static emlrtRTEInfo o_emlrtRTEI{
    17,                            // lineNo
    1,                             // colNo
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m" // pName
};

static emlrtRTEInfo p_emlrtRTEI{
    12,                   // lineNo
    9,                    // colNo
    "getD_dot_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder.m" // pName
};

static emlrtRTEInfo q_emlrtRTEI{
    29,                            // lineNo
    5,                             // colNo
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m" // pName
};

static emlrtRTEInfo r_emlrtRTEI{
    30,                            // lineNo
    5,                             // colNo
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m" // pName
};

static emlrtRTEInfo s_emlrtRTEI{
    92,                            // lineNo
    1,                             // colNo
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m" // pName
};

static emlrtRTEInfo t_emlrtRTEI{
    98,                            // lineNo
    5,                             // colNo
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m" // pName
};

static emlrtRTEInfo u_emlrtRTEI{
    120,                           // lineNo
    1,                             // colNo
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m" // pName
};

static emlrtRTEInfo v_emlrtRTEI{
    121,                           // lineNo
    1,                             // colNo
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m" // pName
};

static emlrtRTEInfo w_emlrtRTEI{
    127,                           // lineNo
    3,                             // colNo
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m" // pName
};

static emlrtRTEInfo x_emlrtRTEI{
    169,                           // lineNo
    1,                             // colNo
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m" // pName
};

static emlrtRTEInfo y_emlrtRTEI{
    172,                           // lineNo
    5,                             // colNo
    "getD_dot_crb_coder_2pend_qi", // fName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m" // pName
};

static emlrtRSInfo e_emlrtRSI{
    173,                           // lineNo
    "getD_dot_crb_coder_2pend_qi", // fcnName
    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/pinocchio/"
    "double_pendulum/getD_dot_crb_coder_2pend_qi.m" // pathName
};

// Function Definitions
void getD_dot_crb_coder(
    const emlrtStack *sp, real_T N, const coder::array<cell_wrap_0, 2U> &jtype,
    const coder::array<cell_wrap_1, 2U> &Xtree,
    const coder::array<real_T, 2U> &parent,
    const coder::array<cell_wrap_1, 2U> &b_I,
    const coder::array<cell_wrap_2, 2U> &transmissionInertia,
    const coder::array<real_T, 2U> &q, const coder::array<real_T, 2U> &qd,
    coder::array<real_T, 3U> &H, coder::array<real_T, 3U> &H_dot)
{
  coder::array<cell_wrap_1, 2U> IC;
  coder::array<cell_wrap_1, 2U> Xup;
  coder::array<cell_wrap_1, 2U> dXupdq;
  coder::array<cell_wrap_3, 2U> fvp;
  coder::array<cell_wrap_3, 2U> v;
  coder::array<cell_wrap_4, 2U> dfvpdx;
  coder::array<cell_wrap_4, 2U> dvdx;
  coder::array<cell_wrap_5, 2U> dICdq;
  coder::array<real_T, 3U> a__1;
  coder::array<real_T, 2U> H_dot_qi;
  coder::array<real_T, 2U> H_qi;
  coder::array<real_T, 2U> S;
  coder::array<real_T, 2U> dHdq_q_i;
  coder::array<real_T, 2U> dfhdq;
  emlrtStack b_st;
  emlrtStack st;
  int32_T b_H[2];
  int32_T i;
  int32_T i1;
  int32_T i2;
  int32_T i3;
  int32_T i4;
  int32_T i5;
  int32_T i6;
  int32_T i7;
  int32_T loop_ub;
  int32_T unnamed_idx_1;
  st.prev = sp;
  st.tls = sp->tls;
  b_st.prev = &st;
  b_st.tls = st.tls;
  emlrtHeapReferenceStackEnterFcnR2012b((emlrtConstCTX)sp);
  // get number of q's to evaluate H_dot on
  if (!(N >= 0.0)) {
    emlrtNonNegativeCheckR2012b(N, &q_emlrtDCI, (emlrtConstCTX)sp);
  }
  i = static_cast<int32_T>(muDoubleScalarFloor(N));
  if (N != i) {
    emlrtIntegerCheckR2012b(N, &p_emlrtDCI, (emlrtConstCTX)sp);
  }
  H.set_size(&m_emlrtRTEI, sp, static_cast<int32_T>(N), H.size(1), H.size(2));
  if (N != i) {
    emlrtIntegerCheckR2012b(N, &r_emlrtDCI, (emlrtConstCTX)sp);
  }
  unnamed_idx_1 = static_cast<int32_T>(N);
  H.set_size(&m_emlrtRTEI, sp, H.size(0), static_cast<int32_T>(N), q.size(1));
  //      dHdq = zeros(N,N,N,qpoints);
  if (static_cast<int32_T>(N) != i) {
    emlrtIntegerCheckR2012b(N, &s_emlrtDCI, (emlrtConstCTX)sp);
  }
  H_dot.set_size(&n_emlrtRTEI, sp, static_cast<int32_T>(N), H_dot.size(1),
                 H_dot.size(2));
  if (static_cast<int32_T>(N) != i) {
    emlrtIntegerCheckR2012b(N, &t_emlrtDCI, (emlrtConstCTX)sp);
  }
  H_dot.set_size(&n_emlrtRTEI, sp, H_dot.size(0), static_cast<int32_T>(N),
                 q.size(1));
  // loop through them and obtain H_dot for each of them
  i1 = q.size(1);
  if (q.size(1) - 1 >= 0) {
    i2 = static_cast<int32_T>(N);
    i3 = static_cast<int32_T>(N);
    loop_ub = b_I.size(1);
    i4 = static_cast<int32_T>(N);
    i5 = static_cast<int32_T>(N);
    i6 = static_cast<int32_T>(N);
    i7 = static_cast<int32_T>(N);
  }
  for (int32_T b_i{0}; b_i < i1; b_i++) {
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
    int32_T b_loop_ub_tmp;
    int32_T i11;
    int32_T i8;
    int32_T i9;
    int32_T k;
    int32_T loop_ub_tmp;
    st.site = &emlrtRSI;
    if (b_i + 1 > q.size(1)) {
      emlrtDynamicBoundsCheckR2012b(b_i + 1, 1, q.size(1), &emlrtBCI, &st);
    }
    if (b_i + 1 > qd.size(1)) {
      emlrtDynamicBoundsCheckR2012b(b_i + 1, 1, qd.size(1), &b_emlrtBCI, &st);
    }
    //  get_gravity(model);%get_gravity(model);
    //  variables that need to be differentiated:
    //  1. Xup (Xup{i} -> q{i})
    //  2. fvp (fvp{i} -> q{1:i}, qd{1:i})
    //  3. IC  (IC{i}  -> q{1:i})
    if (static_cast<int32_T>(N) != i) {
      emlrtIntegerCheckR2012b(N, &o_emlrtDCI, &st);
    }
    S.set_size(&o_emlrtRTEI, &st, 6, S.size(1));
    if (static_cast<int32_T>(N) != i) {
      emlrtIntegerCheckR2012b(N, &l_emlrtDCI, &st);
    }
    S.set_size(&o_emlrtRTEI, &st, S.size(0), static_cast<int32_T>(N));
    if (static_cast<int32_T>(N) != i) {
      emlrtIntegerCheckR2012b(N, &u_emlrtDCI, &st);
    }
    loop_ub_tmp = 6 * static_cast<int32_T>(N);
    for (i8 = 0; i8 < loop_ub_tmp; i8++) {
      S[i8] = 0.0;
    }
    dvdx.set_size(&p_emlrtRTEI, &st, 1, static_cast<int32_T>(N));
    for (i8 = 0; i8 < unnamed_idx_1; i8++) {
      if (i8 > dvdx.size(1) - 1) {
        emlrtDynamicBoundsCheckR2012b(i8, 0, dvdx.size(1) - 1, &qd_emlrtBCI,
                                      &st);
      }
      dvdx[dvdx.size(0) * i8].f1.set_size(&p_emlrtRTEI, &st, 6,
                                          dvdx[dvdx.size(0) * i8].f1.size(1));
      if (i8 > dvdx.size(1) - 1) {
        emlrtDynamicBoundsCheckR2012b(i8, 0, dvdx.size(1) - 1, &qd_emlrtBCI,
                                      &st);
      }
      dvdx[dvdx.size(0) * i8].f1.set_size(
          &p_emlrtRTEI, &st, dvdx[dvdx.size(0) * i8].f1.size(0), 0);
      if (*emlrtBreakCheckR2012bFlagVar != 0) {
        emlrtBreakCheckR2012b(&st);
      }
    }
    dfvpdx.set_size(&p_emlrtRTEI, &st, 1, static_cast<int32_T>(N));
    for (i8 = 0; i8 < unnamed_idx_1; i8++) {
      if (i8 > dfvpdx.size(1) - 1) {
        emlrtDynamicBoundsCheckR2012b(i8, 0, dfvpdx.size(1) - 1, &rd_emlrtBCI,
                                      &st);
      }
      dfvpdx[dfvpdx.size(0) * i8].f1.set_size(
          &p_emlrtRTEI, &st, 6, dfvpdx[dfvpdx.size(0) * i8].f1.size(1));
      if (i8 > dfvpdx.size(1) - 1) {
        emlrtDynamicBoundsCheckR2012b(i8, 0, dfvpdx.size(1) - 1, &rd_emlrtBCI,
                                      &st);
      }
      dfvpdx[dfvpdx.size(0) * i8].f1.set_size(
          &p_emlrtRTEI, &st, dfvpdx[dfvpdx.size(0) * i8].f1.size(0), 0);
      if (*emlrtBreakCheckR2012bFlagVar != 0) {
        emlrtBreakCheckR2012b(&st);
      }
    }
    emlrtForLoopVectorCheckR2021a(1.0, 1.0, N, mxDOUBLE_CLASS,
                                  static_cast<int32_T>(N), &emlrtRTEI, &st);
    Xup.set_size(&p_emlrtRTEI, &st, 1, static_cast<int32_T>(N));
    v.set_size(&p_emlrtRTEI, &st, 1, static_cast<int32_T>(N));
    fvp.set_size(&p_emlrtRTEI, &st, 1, static_cast<int32_T>(N));
    dXupdq.set_size(&p_emlrtRTEI, &st, 1, static_cast<int32_T>(N));
    dvdx.set_size(&p_emlrtRTEI, &st, 1, static_cast<int32_T>(N));
    dfvpdx.set_size(&p_emlrtRTEI, &st, 1, static_cast<int32_T>(N));
    for (int32_T c_i{0}; c_i < i2; c_i++) {
      uint32_T b_unnamed_idx_1;
      for (i8 = 0; i8 < 36; i8++) {
        if (c_i > Xup.size(1) - 1) {
          emlrtDynamicBoundsCheckR2012b(c_i, 0, Xup.size(1) - 1, &sd_emlrtBCI,
                                        &st);
        }
        Xup[c_i].f1[i8] = 0.0;
      }
      for (i8 = 0; i8 < 6; i8++) {
        if (c_i > v.size(1) - 1) {
          emlrtDynamicBoundsCheckR2012b(c_i, 0, v.size(1) - 1, &td_emlrtBCI,
                                        &st);
        }
        v[c_i].f1[i8] = 0.0;
      }
      for (i8 = 0; i8 < 6; i8++) {
        if (c_i > fvp.size(1) - 1) {
          emlrtDynamicBoundsCheckR2012b(c_i, 0, fvp.size(1) - 1, &ud_emlrtBCI,
                                        &st);
        }
        fvp[c_i].f1[i8] = 0.0;
      }
      for (i8 = 0; i8 < 36; i8++) {
        if (c_i > dXupdq.size(1) - 1) {
          emlrtDynamicBoundsCheckR2012b(c_i, 0, dXupdq.size(1) - 1,
                                        &vd_emlrtBCI, &st);
        }
        dXupdq[c_i].f1[i8] = 0.0;
      }
      b_unnamed_idx_1 = 2U * static_cast<uint32_T>(N);
      if (static_cast<real_T>(b_unnamed_idx_1) !=
          static_cast<int32_T>(b_unnamed_idx_1)) {
        emlrtIntegerCheckR2012b(static_cast<real_T>(b_unnamed_idx_1),
                                &v_emlrtDCI, &st);
      }
      if (c_i > dvdx.size(1) - 1) {
        emlrtDynamicBoundsCheckR2012b(c_i, 0, dvdx.size(1) - 1, &nd_emlrtBCI,
                                      &st);
      }
      dvdx[dvdx.size(0) * c_i].f1.set_size(&q_emlrtRTEI, &st, 6,
                                           dvdx[dvdx.size(0) * c_i].f1.size(1));
      if (c_i > dvdx.size(1) - 1) {
        emlrtDynamicBoundsCheckR2012b(c_i, 0, dvdx.size(1) - 1, &nd_emlrtBCI,
                                      &st);
      }
      dvdx[dvdx.size(0) * c_i].f1.set_size(
          &q_emlrtRTEI, &st, dvdx[dvdx.size(0) * c_i].f1.size(0),
          static_cast<int32_T>(b_unnamed_idx_1));
      if (c_i > dvdx.size(1) - 1) {
        emlrtDynamicBoundsCheckR2012b(c_i, 0, dvdx.size(1) - 1, &nd_emlrtBCI,
                                      &st);
      }
      b_loop_ub_tmp = 6 * static_cast<int32_T>(b_unnamed_idx_1);
      for (i8 = 0; i8 < b_loop_ub_tmp; i8++) {
        if (c_i > dvdx.size(1) - 1) {
          emlrtDynamicBoundsCheckR2012b(c_i, 0, dvdx.size(1) - 1, &wd_emlrtBCI,
                                        &st);
        }
        dvdx[c_i].f1[i8] = 0.0;
      }
      if (static_cast<real_T>(b_unnamed_idx_1) !=
          static_cast<int32_T>(b_unnamed_idx_1)) {
        emlrtIntegerCheckR2012b(static_cast<real_T>(b_unnamed_idx_1),
                                &w_emlrtDCI, &st);
      }
      if (c_i > dfvpdx.size(1) - 1) {
        emlrtDynamicBoundsCheckR2012b(c_i, 0, dfvpdx.size(1) - 1, &od_emlrtBCI,
                                      &st);
      }
      dfvpdx[dfvpdx.size(0) * c_i].f1.set_size(
          &r_emlrtRTEI, &st, 6, dfvpdx[dfvpdx.size(0) * c_i].f1.size(1));
      if (c_i > dfvpdx.size(1) - 1) {
        emlrtDynamicBoundsCheckR2012b(c_i, 0, dfvpdx.size(1) - 1, &od_emlrtBCI,
                                      &st);
      }
      dfvpdx[dfvpdx.size(0) * c_i].f1.set_size(
          &r_emlrtRTEI, &st, dfvpdx[dfvpdx.size(0) * c_i].f1.size(0),
          static_cast<int32_T>(b_unnamed_idx_1));
      if (c_i > dfvpdx.size(1) - 1) {
        emlrtDynamicBoundsCheckR2012b(c_i, 0, dfvpdx.size(1) - 1, &od_emlrtBCI,
                                      &st);
      }
      for (i8 = 0; i8 < b_loop_ub_tmp; i8++) {
        if (c_i > dfvpdx.size(1) - 1) {
          emlrtDynamicBoundsCheckR2012b(c_i, 0, dfvpdx.size(1) - 1,
                                        &ae_emlrtBCI, &st);
        }
        dfvpdx[c_i].f1[i8] = 0.0;
      }
      if (*emlrtBreakCheckR2012bFlagVar != 0) {
        emlrtBreakCheckR2012b(&st);
      }
    }
    emlrtForLoopVectorCheckR2021a(1.0, 1.0, N, mxDOUBLE_CLASS,
                                  static_cast<int32_T>(N), &b_emlrtRTEI, &st);
    for (int32_T c_i{0}; c_i < i3; c_i++) {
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
      if (c_i > jtype.size(1) - 1) {
        emlrtDynamicBoundsCheckR2012b(c_i, 0, jtype.size(1) - 1, &nb_emlrtBCI,
                                      &st);
      }
      if (c_i + 1 > S.size(1)) {
        emlrtDynamicBoundsCheckR2012b(c_i + 1, 1, S.size(1), &md_emlrtBCI, &st);
      }
      if (c_i + 1 > q.size(0)) {
        emlrtDynamicBoundsCheckR2012b(c_i + 1, 1, q.size(0), &yd_emlrtBCI, &st);
      }
      b_st.site = &b_emlrtRSI;
      d_jcalc(&b_st, jtype[c_i].f1, q[c_i + q.size(0) * b_i], XJ, dXJdq,
              ddXJddq, vJ);
      for (int32_T i10{0}; i10 < 6; i10++) {
        (*(real_T(*)[6]) & S[6 * c_i])[i10] = vJ[i10];
      }
      if (c_i + 1 > S.size(1)) {
        emlrtDynamicBoundsCheckR2012b(c_i + 1, 1, S.size(1), &e_emlrtBCI, &st);
      }
      if (c_i + 1 > qd.size(0)) {
        emlrtDynamicBoundsCheckR2012b(c_i + 1, 1, qd.size(0), &f_emlrtBCI, &st);
      }
      b_qd = qd[c_i + qd.size(0) * b_i];
      for (i8 = 0; i8 < 6; i8++) {
        vJ[i8] = S[i8 + 6 * c_i] * b_qd;
      }
      if (c_i > Xtree.size(1) - 1) {
        emlrtDynamicBoundsCheckR2012b(c_i, 0, Xtree.size(1) - 1, &pb_emlrtBCI,
                                      &st);
      }
      for (i8 = 0; i8 < 6; i8++) {
        for (i9 = 0; i9 < 6; i9++) {
          if (c_i > Xup.size(1) - 1) {
            emlrtDynamicBoundsCheckR2012b(c_i, 0, Xup.size(1) - 1, &ce_emlrtBCI,
                                          &st);
          }
          i11 = i8 + 6 * i9;
          Xup[c_i].f1[i11] = 0.0;
          for (b_loop_ub_tmp = 0; b_loop_ub_tmp < 6; b_loop_ub_tmp++) {
            if (c_i > Xup.size(1) - 1) {
              emlrtDynamicBoundsCheckR2012b(c_i, 0, Xup.size(1) - 1,
                                            &ce_emlrtBCI, &st);
            }
            Xup[c_i].f1[i11] =
                Xup[c_i].f1[i11] + XJ[i8 + 6 * b_loop_ub_tmp] *
                                       Xtree[c_i].f1[b_loop_ub_tmp + 6 * i9];
          }
        }
      }
      if (c_i > Xtree.size(1) - 1) {
        emlrtDynamicBoundsCheckR2012b(c_i, 0, Xtree.size(1) - 1, &sb_emlrtBCI,
                                      &st);
      }
      for (i8 = 0; i8 < 6; i8++) {
        for (i9 = 0; i9 < 6; i9++) {
          if (c_i > dXupdq.size(1) - 1) {
            emlrtDynamicBoundsCheckR2012b(c_i, 0, dXupdq.size(1) - 1,
                                          &de_emlrtBCI, &st);
          }
          i11 = i8 + 6 * i9;
          dXupdq[c_i].f1[i11] = 0.0;
          for (b_loop_ub_tmp = 0; b_loop_ub_tmp < 6; b_loop_ub_tmp++) {
            if (c_i > dXupdq.size(1) - 1) {
              emlrtDynamicBoundsCheckR2012b(c_i, 0, dXupdq.size(1) - 1,
                                            &de_emlrtBCI, &st);
            }
            dXupdq[c_i].f1[i11] =
                dXupdq[c_i].f1[i11] + dXJdq[i8 + 6 * b_loop_ub_tmp] *
                                          Xtree[c_i].f1[b_loop_ub_tmp + 6 * i9];
          }
        }
      }
      if (c_i + 1 > parent.size(1)) {
        emlrtDynamicBoundsCheckR2012b(c_i + 1, 1, parent.size(1), &ee_emlrtBCI,
                                      &st);
      }
      if (parent[c_i] == 0.0) {
        for (i8 = 0; i8 < 6; i8++) {
          if (c_i > v.size(1) - 1) {
            emlrtDynamicBoundsCheckR2012b(c_i, 0, v.size(1) - 1, &he_emlrtBCI,
                                          &st);
          }
          v[c_i].f1[i8] = vJ[i8];
        }
        if (c_i + 1 > S.size(1)) {
          emlrtDynamicBoundsCheckR2012b(c_i + 1, 1, S.size(1), &g_emlrtBCI,
                                        &st);
        }
        if (c_i > dvdx.size(1) - 1) {
          emlrtDynamicBoundsCheckR2012b(c_i, 0, dvdx.size(1) - 1, &vb_emlrtBCI,
                                        &st);
        }
        i8 = dvdx[c_i].f1.size(1);
        k = (c_i + static_cast<int32_T>(N)) + 1;
        if ((k < 1) || (k > i8)) {
          emlrtDynamicBoundsCheckR2012b(k, 1, i8, &h_emlrtBCI, &st);
        }
        for (i8 = 0; i8 < 6; i8++) {
          if (c_i > dvdx.size(1) - 1) {
            emlrtDynamicBoundsCheckR2012b(c_i, 0, dvdx.size(1) - 1,
                                          &ne_emlrtBCI, &st);
          }
          dvdx[c_i].f1[i8 + 6 * (k - 1)] = S[i8 + 6 * c_i];
        }
      } else {
        if (c_i > Xup.size(1) - 1) {
          emlrtDynamicBoundsCheckR2012b(c_i, 0, Xup.size(1) - 1, &tb_emlrtBCI,
                                        &st);
        }
        if (c_i + 1 > parent.size(1)) {
          emlrtDynamicBoundsCheckR2012b(c_i + 1, 1, parent.size(1),
                                        &le_emlrtBCI, &st);
        }
        d = parent[c_i];
        if (d != static_cast<int32_T>(muDoubleScalarFloor(d))) {
          emlrtIntegerCheckR2012b(d, &emlrtDCI, &st);
        }
        if ((static_cast<int32_T>(d) - 1 < 0) ||
            (static_cast<int32_T>(d) - 1 > v.size(1) - 1)) {
          emlrtDynamicBoundsCheckR2012b(static_cast<int32_T>(d) - 1, 0,
                                        v.size(1) - 1, &ub_emlrtBCI, &st);
        }
        for (i8 = 0; i8 < 6; i8++) {
          d = 0.0;
          for (i9 = 0; i9 < 6; i9++) {
            d += Xup[c_i].f1[i8 + 6 * i9] *
                 v[static_cast<int32_T>(parent[c_i]) - 1].f1[i9];
          }
          b_Xup[i8] = d + vJ[i8];
        }
        for (i8 = 0; i8 < 6; i8++) {
          if (c_i > v.size(1) - 1) {
            emlrtDynamicBoundsCheckR2012b(c_i, 0, v.size(1) - 1, &me_emlrtBCI,
                                          &st);
          }
          v[c_i].f1[i8] = b_Xup[i8];
        }
        emlrtForLoopVectorCheckR2021a(1.0, 1.0, N, mxDOUBLE_CLASS,
                                      static_cast<int32_T>(N), &c_emlrtRTEI,
                                      &st);
        for (k = 0; k < unnamed_idx_1; k++) {
          if (static_cast<uint32_T>(k) + 1U == static_cast<uint32_T>(c_i + 1)) {
            if (c_i + 1 > parent.size(1)) {
              emlrtDynamicBoundsCheckR2012b(c_i + 1, 1, parent.size(1),
                                            &re_emlrtBCI, &st);
            }
            d = parent[c_i];
            if (d != static_cast<int32_T>(muDoubleScalarFloor(d))) {
              emlrtIntegerCheckR2012b(d, &c_emlrtDCI, &st);
            }
            if ((static_cast<int32_T>(d) - 1 < 0) ||
                (static_cast<int32_T>(d) - 1 > dvdx.size(1) - 1)) {
              emlrtDynamicBoundsCheckR2012b(static_cast<int32_T>(d) - 1, 0,
                                            dvdx.size(1) - 1, &ec_emlrtBCI,
                                            &st);
            }
            if (c_i > dXupdq.size(1) - 1) {
              emlrtDynamicBoundsCheckR2012b(c_i, 0, dXupdq.size(1) - 1,
                                            &jc_emlrtBCI, &st);
            }
            if (c_i + 1 > parent.size(1)) {
              emlrtDynamicBoundsCheckR2012b(c_i + 1, 1, parent.size(1),
                                            &te_emlrtBCI, &st);
            }
            d = parent[c_i];
            if (d != static_cast<int32_T>(muDoubleScalarFloor(d))) {
              emlrtIntegerCheckR2012b(d, &b_emlrtDCI, &st);
            }
            if ((static_cast<int32_T>(d) - 1 < 0) ||
                (static_cast<int32_T>(d) - 1 > v.size(1) - 1)) {
              emlrtDynamicBoundsCheckR2012b(static_cast<int32_T>(d) - 1, 0,
                                            v.size(1) - 1, &kc_emlrtBCI, &st);
            }
            if (c_i > Xup.size(1) - 1) {
              emlrtDynamicBoundsCheckR2012b(c_i, 0, Xup.size(1) - 1,
                                            &lc_emlrtBCI, &st);
            }
            i8 = dvdx[static_cast<int32_T>(parent[c_i]) - 1].f1.size(1);
            if (k + 1 > i8) {
              emlrtDynamicBoundsCheckR2012b(k + 1, 1, i8, &i_emlrtBCI, &st);
            }
            d = parent[c_i];
            for (i8 = 0; i8 < 6; i8++) {
              b_qd = 0.0;
              d1 = 0.0;
              for (i9 = 0; i9 < 6; i9++) {
                i11 = i8 + 6 * i9;
                b_qd +=
                    dXupdq[c_i].f1[i11] * v[static_cast<int32_T>(d) - 1].f1[i9];
                d1 += Xup[c_i].f1[i11] *
                      dvdx[static_cast<int32_T>(d) - 1].f1[i9 + 6 * k];
              }
              b_Xup[i8] = d1;
              b_dXupdq[i8] = b_qd;
            }
            if (c_i > dvdx.size(1) - 1) {
              emlrtDynamicBoundsCheckR2012b(c_i, 0, dvdx.size(1) - 1,
                                            &ic_emlrtBCI, &st);
            }
            i8 = dvdx[c_i].f1.size(1);
            if (static_cast<int32_T>(static_cast<uint32_T>(k) + 1U) > i8) {
              emlrtDynamicBoundsCheckR2012b(
                  static_cast<int32_T>(static_cast<uint32_T>(k) + 1U), 1, i8,
                  &j_emlrtBCI, &st);
            }
            for (i8 = 0; i8 < 6; i8++) {
              if (c_i > dvdx.size(1) - 1) {
                emlrtDynamicBoundsCheckR2012b(c_i, 0, dvdx.size(1) - 1,
                                              &xe_emlrtBCI, &st);
              }
              dvdx[c_i].f1[i8 + 6 * k] = b_dXupdq[i8] + b_Xup[i8];
            }
            if (c_i + 1 > parent.size(1)) {
              emlrtDynamicBoundsCheckR2012b(c_i + 1, 1, parent.size(1),
                                            &ye_emlrtBCI, &st);
            }
            d = parent[c_i];
            if (d != static_cast<int32_T>(muDoubleScalarFloor(d))) {
              emlrtIntegerCheckR2012b(d, &d_emlrtDCI, &st);
            }
            if ((static_cast<int32_T>(d) - 1 < 0) ||
                (static_cast<int32_T>(d) - 1 > dvdx.size(1) - 1)) {
              emlrtDynamicBoundsCheckR2012b(static_cast<int32_T>(d) - 1, 0,
                                            dvdx.size(1) - 1, &pc_emlrtBCI,
                                            &st);
            }
            if (c_i > Xup.size(1) - 1) {
              emlrtDynamicBoundsCheckR2012b(c_i, 0, Xup.size(1) - 1,
                                            &sc_emlrtBCI, &st);
            }
            i8 = dvdx[static_cast<int32_T>(parent[c_i]) - 1].f1.size(1);
            b_loop_ub_tmp = (k + static_cast<int32_T>(N)) + 1;
            if ((b_loop_ub_tmp < 1) || (b_loop_ub_tmp > i8)) {
              emlrtDynamicBoundsCheckR2012b(b_loop_ub_tmp, 1, i8, &k_emlrtBCI,
                                            &st);
            }
            for (i8 = 0; i8 < 6; i8++) {
              vJ[i8] = dvdx[static_cast<int32_T>(parent[c_i]) - 1]
                           .f1[i8 + 6 * (b_loop_ub_tmp - 1)];
            }
            if (c_i + 1 > S.size(1)) {
              emlrtDynamicBoundsCheckR2012b(c_i + 1, 1, S.size(1), &l_emlrtBCI,
                                            &st);
            }
            if (c_i > dvdx.size(1) - 1) {
              emlrtDynamicBoundsCheckR2012b(c_i, 0, dvdx.size(1) - 1,
                                            &rc_emlrtBCI, &st);
            }
            i8 = dvdx[c_i].f1.size(1);
            b_loop_ub_tmp = (k + static_cast<int32_T>(N)) + 1;
            if ((b_loop_ub_tmp < 1) || (b_loop_ub_tmp > i8)) {
              emlrtDynamicBoundsCheckR2012b(b_loop_ub_tmp, 1, i8, &m_emlrtBCI,
                                            &st);
            }
            for (i8 = 0; i8 < 6; i8++) {
              d = 0.0;
              for (i9 = 0; i9 < 6; i9++) {
                d += Xup[c_i].f1[i8 + 6 * i9] * vJ[i9];
              }
              if (c_i > dvdx.size(1) - 1) {
                emlrtDynamicBoundsCheckR2012b(c_i, 0, dvdx.size(1) - 1,
                                              &cf_emlrtBCI, &st);
              }
              dvdx[c_i].f1[i8 + 6 * (b_loop_ub_tmp - 1)] = d + S[i8 + 6 * c_i];
            }
          } else {
            if (c_i + 1 > parent.size(1)) {
              emlrtDynamicBoundsCheckR2012b(c_i + 1, 1, parent.size(1),
                                            &qe_emlrtBCI, &st);
            }
            d = parent[c_i];
            if (d != static_cast<int32_T>(muDoubleScalarFloor(d))) {
              emlrtIntegerCheckR2012b(d, &e_emlrtDCI, &st);
            }
            if ((static_cast<int32_T>(d) - 1 < 0) ||
                (static_cast<int32_T>(d) - 1 > dvdx.size(1) - 1)) {
              emlrtDynamicBoundsCheckR2012b(static_cast<int32_T>(d) - 1, 0,
                                            dvdx.size(1) - 1, &dc_emlrtBCI,
                                            &st);
            }
            if (c_i > Xup.size(1) - 1) {
              emlrtDynamicBoundsCheckR2012b(c_i, 0, Xup.size(1) - 1,
                                            &hc_emlrtBCI, &st);
            }
            i8 = dvdx[static_cast<int32_T>(parent[c_i]) - 1].f1.size(1);
            if (k + 1 > i8) {
              emlrtDynamicBoundsCheckR2012b(k + 1, 1, i8, &n_emlrtBCI, &st);
            }
            if (c_i > dvdx.size(1) - 1) {
              emlrtDynamicBoundsCheckR2012b(c_i, 0, dvdx.size(1) - 1,
                                            &hd_emlrtBCI, &st);
            }
            i8 = dvdx[c_i].f1.size(1);
            if (static_cast<int32_T>(static_cast<uint32_T>(k) + 1U) > i8) {
              emlrtDynamicBoundsCheckR2012b(
                  static_cast<int32_T>(static_cast<uint32_T>(k) + 1U), 1, i8,
                  &gd_emlrtBCI, &st);
            }
            for (i8 = 0; i8 < 6; i8++) {
              d = 0.0;
              for (i9 = 0; i9 < 6; i9++) {
                d += Xup[c_i].f1[i8 + 6 * i9] *
                     dvdx[static_cast<int32_T>(parent[c_i]) - 1].f1[i9 + 6 * k];
              }
              b_Xup[i8] = d;
            }
            for (i8 = 0; i8 < 6; i8++) {
              if (c_i > dvdx.size(1) - 1) {
                emlrtDynamicBoundsCheckR2012b(c_i, 0, dvdx.size(1) - 1,
                                              &ve_emlrtBCI, &st);
              }
              dvdx[c_i].f1[i8 + 6 * k] = b_Xup[i8];
            }
            if (c_i + 1 > parent.size(1)) {
              emlrtDynamicBoundsCheckR2012b(c_i + 1, 1, parent.size(1),
                                            &we_emlrtBCI, &st);
            }
            d = parent[c_i];
            if (d != static_cast<int32_T>(muDoubleScalarFloor(d))) {
              emlrtIntegerCheckR2012b(d, &f_emlrtDCI, &st);
            }
            if ((static_cast<int32_T>(d) - 1 < 0) ||
                (static_cast<int32_T>(d) - 1 > dvdx.size(1) - 1)) {
              emlrtDynamicBoundsCheckR2012b(static_cast<int32_T>(d) - 1, 0,
                                            dvdx.size(1) - 1, &oc_emlrtBCI,
                                            &st);
            }
            if (c_i > Xup.size(1) - 1) {
              emlrtDynamicBoundsCheckR2012b(c_i, 0, Xup.size(1) - 1,
                                            &qc_emlrtBCI, &st);
            }
            i8 = dvdx[static_cast<int32_T>(parent[c_i]) - 1].f1.size(1);
            b_loop_ub_tmp = (k + static_cast<int32_T>(N)) + 1;
            if ((b_loop_ub_tmp < 1) || (b_loop_ub_tmp > i8)) {
              emlrtDynamicBoundsCheckR2012b(b_loop_ub_tmp, 1, i8, &o_emlrtBCI,
                                            &st);
            }
            for (i8 = 0; i8 < 6; i8++) {
              vJ[i8] = dvdx[static_cast<int32_T>(parent[c_i]) - 1]
                           .f1[i8 + 6 * (b_loop_ub_tmp - 1)];
            }
            if (c_i > dvdx.size(1) - 1) {
              emlrtDynamicBoundsCheckR2012b(c_i, 0, dvdx.size(1) - 1,
                                            &kd_emlrtBCI, &st);
            }
            i8 = dvdx[c_i].f1.size(1);
            if (b_loop_ub_tmp > i8) {
              emlrtDynamicBoundsCheckR2012b(b_loop_ub_tmp, 1, i8, &jd_emlrtBCI,
                                            &st);
            }
            for (i8 = 0; i8 < 6; i8++) {
              if (c_i > dvdx.size(1) - 1) {
                emlrtDynamicBoundsCheckR2012b(c_i, 0, dvdx.size(1) - 1,
                                              &bf_emlrtBCI, &st);
              }
              dvdx[c_i].f1[i8 + 6 * (b_loop_ub_tmp - 1)] = 0.0;
              for (i9 = 0; i9 < 6; i9++) {
                if (c_i > dvdx.size(1) - 1) {
                  emlrtDynamicBoundsCheckR2012b(c_i, 0, dvdx.size(1) - 1,
                                                &bf_emlrtBCI, &st);
                }
                dvdx[c_i].f1[i8 + 6 * (b_loop_ub_tmp - 1)] =
                    dvdx[c_i].f1[i8 + 6 * (b_loop_ub_tmp - 1)] +
                    Xup[c_i].f1[i8 + 6 * i9] * vJ[i9];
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
    IC.set_size(&s_emlrtRTEI, &st, 1, b_I.size(1));
    for (i8 = 0; i8 < loop_ub; i8++) {
      IC[i8] = b_I[i8];
    }
    //  composite inertia calculation
    dICdq.set_size(&p_emlrtRTEI, &st, 1, static_cast<int32_T>(N));
    for (i8 = 0; i8 < unnamed_idx_1; i8++) {
      if (i8 > dICdq.size(1) - 1) {
        emlrtDynamicBoundsCheckR2012b(i8, 0, dICdq.size(1) - 1, &xd_emlrtBCI,
                                      &st);
      }
      dICdq[dICdq.size(0) * i8].f1.set_size(
          &p_emlrtRTEI, &st, 6, dICdq[dICdq.size(0) * i8].f1.size(1),
          dICdq[dICdq.size(0) * i8].f1.size(2));
      if (i8 > dICdq.size(1) - 1) {
        emlrtDynamicBoundsCheckR2012b(i8, 0, dICdq.size(1) - 1, &xd_emlrtBCI,
                                      &st);
      }
      dICdq[dICdq.size(0) * i8].f1.set_size(
          &p_emlrtRTEI, &st, dICdq[dICdq.size(0) * i8].f1.size(0), 6,
          dICdq[dICdq.size(0) * i8].f1.size(2));
      if (i8 > dICdq.size(1) - 1) {
        emlrtDynamicBoundsCheckR2012b(i8, 0, dICdq.size(1) - 1, &xd_emlrtBCI,
                                      &st);
      }
      dICdq[dICdq.size(0) * i8].f1.set_size(
          &p_emlrtRTEI, &st, dICdq[dICdq.size(0) * i8].f1.size(0),
          dICdq[dICdq.size(0) * i8].f1.size(1), 0);
      if (*emlrtBreakCheckR2012bFlagVar != 0) {
        emlrtBreakCheckR2012b(&st);
      }
    }
    emlrtForLoopVectorCheckR2021a(N, -1.0, 1.0, mxDOUBLE_CLASS,
                                  static_cast<int32_T>(N), &d_emlrtRTEI, &st);
    dICdq.set_size(&p_emlrtRTEI, &st, 1, static_cast<int32_T>(N));
    for (int32_T c_i{0}; c_i < i4; c_i++) {
      if (static_cast<int32_T>(N) != i) {
        emlrtIntegerCheckR2012b(N, &x_emlrtDCI, &st);
      }
      i8 = static_cast<int32_T>(N) - c_i;
      if ((i8 - 1 < 0) || (i8 - 1 > dICdq.size(1) - 1)) {
        emlrtDynamicBoundsCheckR2012b(i8 - 1, 0, dICdq.size(1) - 1,
                                      &pd_emlrtBCI, &st);
      }
      dICdq[dICdq.size(0) * (i8 - 1)].f1.set_size(
          &t_emlrtRTEI, &st, 6, dICdq[dICdq.size(0) * (i8 - 1)].f1.size(1),
          dICdq[dICdq.size(0) * (i8 - 1)].f1.size(2));
      if ((i8 - 1 < 0) || (i8 - 1 > dICdq.size(1) - 1)) {
        emlrtDynamicBoundsCheckR2012b(i8 - 1, 0, dICdq.size(1) - 1,
                                      &pd_emlrtBCI, &st);
      }
      dICdq[dICdq.size(0) * (i8 - 1)].f1.set_size(
          &t_emlrtRTEI, &st, dICdq[dICdq.size(0) * (i8 - 1)].f1.size(0), 6,
          dICdq[dICdq.size(0) * (i8 - 1)].f1.size(2));
      if ((i8 - 1 < 0) || (i8 - 1 > dICdq.size(1) - 1)) {
        emlrtDynamicBoundsCheckR2012b(i8 - 1, 0, dICdq.size(1) - 1,
                                      &pd_emlrtBCI, &st);
      }
      dICdq[dICdq.size(0) * (i8 - 1)].f1.set_size(
          &t_emlrtRTEI, &st, dICdq[dICdq.size(0) * (i8 - 1)].f1.size(0),
          dICdq[dICdq.size(0) * (i8 - 1)].f1.size(1), static_cast<int32_T>(N));
      if ((i8 - 1 < 0) || (i8 - 1 > dICdq.size(1) - 1)) {
        emlrtDynamicBoundsCheckR2012b(i8 - 1, 0, dICdq.size(1) - 1,
                                      &pd_emlrtBCI, &st);
      }
      if ((i8 - 1 < 0) || (i8 - 1 > dICdq.size(1) - 1)) {
        emlrtDynamicBoundsCheckR2012b(i8 - 1, 0, dICdq.size(1) - 1,
                                      &pd_emlrtBCI, &st);
      }
      if ((i8 - 1 < 0) || (i8 - 1 > dICdq.size(1) - 1)) {
        emlrtDynamicBoundsCheckR2012b(i8 - 1, 0, dICdq.size(1) - 1,
                                      &pd_emlrtBCI, &st);
      }
      k = 36 * static_cast<int32_T>(N);
      for (i9 = 0; i9 < k; i9++) {
        if ((i8 - 1 < 0) || (i8 - 1 > dICdq.size(1) - 1)) {
          emlrtDynamicBoundsCheckR2012b(i8 - 1, 0, dICdq.size(1) - 1,
                                        &ke_emlrtBCI, &st);
        }
        dICdq[i8 - 1].f1[i9] = 0.0;
      }
      if (*emlrtBreakCheckR2012bFlagVar != 0) {
        emlrtBreakCheckR2012b(&st);
      }
    }
    emlrtForLoopVectorCheckR2021a(N, -1.0, 1.0, mxDOUBLE_CLASS,
                                  static_cast<int32_T>(N), &e_emlrtRTEI, &st);
    for (int32_T c_i{0}; c_i < i5; c_i++) {
      k = static_cast<int32_T>(N) - c_i;
      if ((k < 1) || (k > parent.size(1))) {
        emlrtDynamicBoundsCheckR2012b(k, 1, parent.size(1), &be_emlrtBCI, &st);
      }
      d = parent[k - 1];
      if (d != 0.0) {
        if ((k - 1 < 0) || (k - 1 > Xup.size(1) - 1)) {
          emlrtDynamicBoundsCheckR2012b(k - 1, 0, Xup.size(1) - 1, &ob_emlrtBCI,
                                        &st);
        }
        if ((k - 1 < 0) || (k - 1 > IC.size(1) - 1)) {
          emlrtDynamicBoundsCheckR2012b(k - 1, 0, IC.size(1) - 1, &qb_emlrtBCI,
                                        &st);
        }
        if ((k - 1 < 0) || (k - 1 > Xup.size(1) - 1)) {
          emlrtDynamicBoundsCheckR2012b(k - 1, 0, Xup.size(1) - 1, &rb_emlrtBCI,
                                        &st);
        }
        for (i8 = 0; i8 < 6; i8++) {
          for (i9 = 0; i9 < 6; i9++) {
            b_qd = 0.0;
            for (i11 = 0; i11 < 6; i11++) {
              b_qd += Xup[k - 1].f1[i11 + 6 * i8] * IC[k - 1].f1[i11 + 6 * i9];
            }
            ddXJddq[i8 + 6 * i9] = b_qd;
          }
        }
        for (i8 = 0; i8 < 6; i8++) {
          for (i9 = 0; i9 < 6; i9++) {
            b_qd = 0.0;
            for (i11 = 0; i11 < 6; i11++) {
              b_qd += ddXJddq[i8 + 6 * i11] * Xup[k - 1].f1[i11 + 6 * i9];
            }
            if ((k < 1) || (k > parent.size(1))) {
              emlrtDynamicBoundsCheckR2012b(k, 1, parent.size(1), &ge_emlrtBCI,
                                            &st);
            }
            if (d != static_cast<int32_T>(muDoubleScalarFloor(d))) {
              emlrtIntegerCheckR2012b(d, &bb_emlrtDCI, &st);
            }
            if ((static_cast<int32_T>(d) - 1 < 0) ||
                (static_cast<int32_T>(d) - 1 > IC.size(1) - 1)) {
              emlrtDynamicBoundsCheckR2012b(static_cast<int32_T>(d) - 1, 0,
                                            IC.size(1) - 1, &fe_emlrtBCI, &st);
            }
            b_loop_ub_tmp = i8 + 6 * i9;
            XJ[b_loop_ub_tmp] =
                IC[static_cast<int32_T>(d) - 1].f1[b_loop_ub_tmp] + b_qd;
          }
        }
        for (i8 = 0; i8 < 36; i8++) {
          if ((k < 1) || (k > parent.size(1))) {
            emlrtDynamicBoundsCheckR2012b(k, 1, parent.size(1), &je_emlrtBCI,
                                          &st);
          }
          if (d != static_cast<int32_T>(muDoubleScalarFloor(d))) {
            emlrtIntegerCheckR2012b(d, &cb_emlrtDCI, &st);
          }
          if ((static_cast<int32_T>(d) - 1 < 0) ||
              (static_cast<int32_T>(d) - 1 > IC.size(1) - 1)) {
            emlrtDynamicBoundsCheckR2012b(static_cast<int32_T>(d) - 1, 0,
                                          IC.size(1) - 1, &ie_emlrtBCI, &st);
          }
          IC[static_cast<int32_T>(d) - 1].f1[i8] = XJ[i8];
        }
        i8 = static_cast<int32_T>(N);
        emlrtForLoopVectorCheckR2021a(N, -1.0, 1.0, mxDOUBLE_CLASS,
                                      static_cast<int32_T>(N), &f_emlrtRTEI,
                                      &st);
        for (int32_T j{0}; j < i8; j++) {
          b_j = N - static_cast<real_T>(j);
          i9 = static_cast<int32_T>(b_j);
          if (k == i9) {
            int32_T i12;
            if ((k < 1) || (k > parent.size(1))) {
              emlrtDynamicBoundsCheckR2012b(k, 1, parent.size(1), &pe_emlrtBCI,
                                            &st);
            }
            b_qd = static_cast<int32_T>(muDoubleScalarFloor(d));
            if (d != b_qd) {
              emlrtIntegerCheckR2012b(d, &g_emlrtDCI, &st);
            }
            if ((static_cast<int32_T>(d) - 1 < 0) ||
                (static_cast<int32_T>(d) - 1 > dICdq.size(1) - 1)) {
              emlrtDynamicBoundsCheckR2012b(static_cast<int32_T>(d) - 1, 0,
                                            dICdq.size(1) - 1, &yb_emlrtBCI,
                                            &st);
            }
            if ((k - 1 < 0) || (k - 1 > dXupdq.size(1) - 1)) {
              emlrtDynamicBoundsCheckR2012b(k - 1, 0, dXupdq.size(1) - 1,
                                            &bc_emlrtBCI, &st);
            }
            if ((k - 1 < 0) || (k - 1 > dICdq.size(1) - 1)) {
              emlrtDynamicBoundsCheckR2012b(k - 1, 0, dICdq.size(1) - 1,
                                            &fc_emlrtBCI, &st);
            }
            if ((k - 1 < 0) || (k - 1 > Xup.size(1) - 1)) {
              emlrtDynamicBoundsCheckR2012b(k - 1, 0, Xup.size(1) - 1,
                                            &gc_emlrtBCI, &st);
            }
            if ((k < 1) || (k > parent.size(1))) {
              emlrtDynamicBoundsCheckR2012b(k, 1, parent.size(1), &ue_emlrtBCI,
                                            &st);
            }
            if (d != b_qd) {
              emlrtIntegerCheckR2012b(d, &h_emlrtDCI, &st);
            }
            if ((k - 1 < 0) || (k - 1 > IC.size(1) - 1)) {
              emlrtDynamicBoundsCheckR2012b(k - 1, 0, IC.size(1) - 1,
                                            &vc_emlrtBCI, &st);
            }
            if ((k - 1 < 0) || (k - 1 > Xup.size(1) - 1)) {
              emlrtDynamicBoundsCheckR2012b(k - 1, 0, Xup.size(1) - 1,
                                            &wc_emlrtBCI, &st);
            }
            i11 = dICdq[k - 1].f1.size(2);
            if ((b_j < 1.0) || (i9 > i11)) {
              emlrtDynamicBoundsCheckR2012b(static_cast<int32_T>(b_j), 1, i11,
                                            &q_emlrtBCI, &st);
            }
            if ((k - 1 < 0) || (k - 1 > Xup.size(1) - 1)) {
              emlrtDynamicBoundsCheckR2012b(k - 1, 0, Xup.size(1) - 1,
                                            &xc_emlrtBCI, &st);
            }
            if ((k - 1 < 0) || (k - 1 > IC.size(1) - 1)) {
              emlrtDynamicBoundsCheckR2012b(k - 1, 0, IC.size(1) - 1,
                                            &yc_emlrtBCI, &st);
            }
            if ((k - 1 < 0) || (k - 1 > dXupdq.size(1) - 1)) {
              emlrtDynamicBoundsCheckR2012b(k - 1, 0, dXupdq.size(1) - 1,
                                            &ad_emlrtBCI, &st);
            }
            i9 = dICdq[static_cast<int32_T>(parent[k - 1]) - 1].f1.size(2);
            if ((b_j < 1.0) || (static_cast<int32_T>(b_j) > i9)) {
              emlrtDynamicBoundsCheckR2012b(static_cast<int32_T>(b_j), 1, i9,
                                            &p_emlrtBCI, &st);
            }
            for (i9 = 0; i9 < 6; i9++) {
              for (i11 = 0; i11 < 6; i11++) {
                b_qd = 0.0;
                d1 = 0.0;
                for (b_loop_ub_tmp = 0; b_loop_ub_tmp < 6; b_loop_ub_tmp++) {
                  i12 = b_loop_ub_tmp + 6 * i9;
                  b_qd += dXupdq[k - 1].f1[i12] *
                          IC[k - 1].f1[b_loop_ub_tmp + 6 * i11];
                  d1 += Xup[k - 1].f1[i12] *
                        dICdq[k - 1].f1[(b_loop_ub_tmp + 6 * i11) +
                                        36 * (static_cast<int32_T>(b_j) - 1)];
                }
                b_loop_ub_tmp = i9 + 6 * i11;
                ddXJddq[b_loop_ub_tmp] = d1;
                XJ[b_loop_ub_tmp] = b_qd;
              }
              for (i11 = 0; i11 < 6; i11++) {
                b_qd = 0.0;
                for (b_loop_ub_tmp = 0; b_loop_ub_tmp < 6; b_loop_ub_tmp++) {
                  b_qd += XJ[i9 + 6 * b_loop_ub_tmp] *
                          Xup[k - 1].f1[b_loop_ub_tmp + 6 * i11];
                }
                dXJdq[i9 + 6 * i11] =
                    dICdq[static_cast<int32_T>(parent[k - 1]) - 1]
                        .f1[(i9 + 6 * i11) +
                            36 * (static_cast<int32_T>(b_j) - 1)] +
                    b_qd;
              }
              for (i11 = 0; i11 < 6; i11++) {
                b_qd = 0.0;
                for (b_loop_ub_tmp = 0; b_loop_ub_tmp < 6; b_loop_ub_tmp++) {
                  b_qd += ddXJddq[i9 + 6 * b_loop_ub_tmp] *
                          Xup[k - 1].f1[b_loop_ub_tmp + 6 * i11];
                }
                XJ[i9 + 6 * i11] = b_qd;
              }
              for (i11 = 0; i11 < 6; i11++) {
                b_qd = 0.0;
                for (b_loop_ub_tmp = 0; b_loop_ub_tmp < 6; b_loop_ub_tmp++) {
                  b_qd += Xup[k - 1].f1[b_loop_ub_tmp + 6 * i9] *
                          IC[k - 1].f1[b_loop_ub_tmp + 6 * i11];
                }
                ddXJddq[i9 + 6 * i11] = b_qd;
              }
            }
            i9 = static_cast<int32_T>(parent[k - 1]) - 1;
            if ((i9 < 0) || (i9 > dICdq.size(1) - 1)) {
              emlrtDynamicBoundsCheckR2012b(i9, 0, dICdq.size(1) - 1,
                                            &uc_emlrtBCI, &st);
            }
            i9 = dICdq[static_cast<int32_T>(parent[k - 1]) - 1].f1.size(2);
            if ((b_j < 1.0) || (static_cast<int32_T>(b_j) > i9)) {
              emlrtDynamicBoundsCheckR2012b(static_cast<int32_T>(b_j), 1, i9,
                                            &r_emlrtBCI, &st);
            }
            i9 = static_cast<int32_T>(parent[k - 1]) - 1;
            for (i11 = 0; i11 < 6; i11++) {
              for (b_loop_ub_tmp = 0; b_loop_ub_tmp < 6; b_loop_ub_tmp++) {
                b_qd = 0.0;
                for (i12 = 0; i12 < 6; i12++) {
                  b_qd += ddXJddq[i11 + 6 * i12] *
                          dXupdq[k - 1].f1[i12 + 6 * b_loop_ub_tmp];
                }
                if ((i9 < 0) || (i9 > dICdq.size(1) - 1)) {
                  emlrtDynamicBoundsCheckR2012b(i9, 0, dICdq.size(1) - 1,
                                                &df_emlrtBCI, &st);
                }
                i12 = i11 + 6 * b_loop_ub_tmp;
                dICdq[i9].f1[(i11 + 6 * b_loop_ub_tmp) +
                             36 * (static_cast<int32_T>(b_j) - 1)] =
                    (dXJdq[i12] + XJ[i12]) + b_qd;
              }
            }
          } else {
            if ((k < 1) || (k > parent.size(1))) {
              emlrtDynamicBoundsCheckR2012b(k, 1, parent.size(1), &oe_emlrtBCI,
                                            &st);
            }
            b_qd = static_cast<int32_T>(muDoubleScalarFloor(d));
            if (d != b_qd) {
              emlrtIntegerCheckR2012b(d, &i_emlrtDCI, &st);
            }
            if ((static_cast<int32_T>(d) - 1 < 0) ||
                (static_cast<int32_T>(d) - 1 > dICdq.size(1) - 1)) {
              emlrtDynamicBoundsCheckR2012b(static_cast<int32_T>(d) - 1, 0,
                                            dICdq.size(1) - 1, &xb_emlrtBCI,
                                            &st);
            }
            if ((k - 1 < 0) || (k - 1 > dICdq.size(1) - 1)) {
              emlrtDynamicBoundsCheckR2012b(k - 1, 0, dICdq.size(1) - 1,
                                            &ac_emlrtBCI, &st);
            }
            if ((k - 1 < 0) || (k - 1 > Xup.size(1) - 1)) {
              emlrtDynamicBoundsCheckR2012b(k - 1, 0, Xup.size(1) - 1,
                                            &cc_emlrtBCI, &st);
            }
            if ((k < 1) || (k > parent.size(1))) {
              emlrtDynamicBoundsCheckR2012b(k, 1, parent.size(1), &se_emlrtBCI,
                                            &st);
            }
            if (d != b_qd) {
              emlrtIntegerCheckR2012b(d, &j_emlrtDCI, &st);
            }
            i11 = dICdq[k - 1].f1.size(2);
            if ((b_j < 1.0) || (i9 > i11)) {
              emlrtDynamicBoundsCheckR2012b(static_cast<int32_T>(b_j), 1, i11,
                                            &t_emlrtBCI, &st);
            }
            if ((k - 1 < 0) || (k - 1 > Xup.size(1) - 1)) {
              emlrtDynamicBoundsCheckR2012b(k - 1, 0, Xup.size(1) - 1,
                                            &nc_emlrtBCI, &st);
            }
            i11 = dICdq[static_cast<int32_T>(parent[k - 1]) - 1].f1.size(2);
            if ((b_j < 1.0) || (i9 > i11)) {
              emlrtDynamicBoundsCheckR2012b(static_cast<int32_T>(b_j), 1, i11,
                                            &s_emlrtBCI, &st);
            }
            for (i9 = 0; i9 < 6; i9++) {
              for (i11 = 0; i11 < 6; i11++) {
                b_qd = 0.0;
                for (b_loop_ub_tmp = 0; b_loop_ub_tmp < 6; b_loop_ub_tmp++) {
                  b_qd += Xup[k - 1].f1[b_loop_ub_tmp + 6 * i9] *
                          dICdq[k - 1].f1[(b_loop_ub_tmp + 6 * i11) +
                                          36 * (static_cast<int32_T>(b_j) - 1)];
                }
                ddXJddq[i9 + 6 * i11] = b_qd;
              }
            }
            i9 = static_cast<int32_T>(parent[k - 1]) - 1;
            if ((i9 < 0) || (i9 > dICdq.size(1) - 1)) {
              emlrtDynamicBoundsCheckR2012b(i9, 0, dICdq.size(1) - 1,
                                            &mc_emlrtBCI, &st);
            }
            i9 = dICdq[static_cast<int32_T>(parent[k - 1]) - 1].f1.size(2);
            if ((b_j < 1.0) || (static_cast<int32_T>(b_j) > i9)) {
              emlrtDynamicBoundsCheckR2012b(static_cast<int32_T>(b_j), 1, i9,
                                            &u_emlrtBCI, &st);
            }
            for (i9 = 0; i9 < 6; i9++) {
              for (i11 = 0; i11 < 6; i11++) {
                b_qd = 0.0;
                for (b_loop_ub_tmp = 0; b_loop_ub_tmp < 6; b_loop_ub_tmp++) {
                  b_qd += ddXJddq[i9 + 6 * b_loop_ub_tmp] *
                          Xup[k - 1].f1[b_loop_ub_tmp + 6 * i11];
                }
                dXJdq[i9 + 6 * i11] =
                    dICdq[static_cast<int32_T>(parent[k - 1]) - 1]
                        .f1[(i9 + 6 * i11) +
                            36 * (static_cast<int32_T>(b_j) - 1)] +
                    b_qd;
              }
            }
            i9 = static_cast<int32_T>(parent[k - 1]) - 1;
            for (i11 = 0; i11 < 6; i11++) {
              for (b_loop_ub_tmp = 0; b_loop_ub_tmp < 6; b_loop_ub_tmp++) {
                if ((i9 < 0) || (i9 > dICdq.size(1) - 1)) {
                  emlrtDynamicBoundsCheckR2012b(i9, 0, dICdq.size(1) - 1,
                                                &af_emlrtBCI, &st);
                }
                dICdq[i9].f1[(b_loop_ub_tmp + 6 * i11) +
                             36 * (static_cast<int32_T>(b_j) - 1)] =
                    dXJdq[b_loop_ub_tmp + 6 * i11];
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
    if (static_cast<int32_T>(N) != i) {
      emlrtIntegerCheckR2012b(N, &y_emlrtDCI, &st);
    }
    H_qi.set_size(&u_emlrtRTEI, &st, static_cast<int32_T>(N),
                  static_cast<int32_T>(N));
    b_loop_ub_tmp = static_cast<int32_T>(N) * static_cast<int32_T>(N);
    for (i8 = 0; i8 < b_loop_ub_tmp; i8++) {
      H_qi[i8] = 0.0;
    }
    if (static_cast<int32_T>(N) != i) {
      emlrtIntegerCheckR2012b(N, &ab_emlrtDCI, &st);
    }
    a__1.set_size(&v_emlrtRTEI, &st, static_cast<int32_T>(N),
                  static_cast<int32_T>(N), static_cast<int32_T>(N));
    k = b_loop_ub_tmp * static_cast<int32_T>(N);
    for (i8 = 0; i8 < k; i8++) {
      a__1[i8] = 0.0;
    }
    emlrtForLoopVectorCheckR2021a(1.0, 1.0, N, mxDOUBLE_CLASS,
                                  static_cast<int32_T>(N), &g_emlrtRTEI, &st);
    if (i6 - 1 >= 0) {
      b_H[0] = 1;
      b_H[1] = 1;
    }
    for (int32_T c_i{0}; c_i < i6; c_i++) {
      if (c_i > IC.size(1) - 1) {
        emlrtDynamicBoundsCheckR2012b(c_i, 0, IC.size(1) - 1, &wb_emlrtBCI,
                                      &st);
      }
      if (c_i + 1 > S.size(1)) {
        emlrtDynamicBoundsCheckR2012b(c_i + 1, 1, S.size(1), &v_emlrtBCI, &st);
      }
      for (i8 = 0; i8 < 6; i8++) {
        d = 0.0;
        for (i9 = 0; i9 < 6; i9++) {
          d += IC[c_i].f1[i8 + 6 * i9] * S[i9 + 6 * c_i];
        }
        vJ[i8] = d;
      }
      if (static_cast<int32_T>(N) != i) {
        emlrtIntegerCheckR2012b(N, &db_emlrtDCI, &st);
      }
      dfhdq.set_size(&w_emlrtRTEI, &st, 6, static_cast<int32_T>(N));
      for (i8 = 0; i8 < loop_ub_tmp; i8++) {
        dfhdq[i8] = 0.0;
      }
      emlrtForLoopVectorCheckR2021a(1.0, 1.0, N, mxDOUBLE_CLASS,
                                    static_cast<int32_T>(N), &h_emlrtRTEI, &st);
      for (k = 0; k < unnamed_idx_1; k++) {
        if (c_i > dICdq.size(1) - 1) {
          emlrtDynamicBoundsCheckR2012b(c_i, 0, dICdq.size(1) - 1, &tc_emlrtBCI,
                                        &st);
        }
        i8 = dICdq[c_i].f1.size(2);
        if (k + 1 > i8) {
          emlrtDynamicBoundsCheckR2012b(k + 1, 1, i8, &w_emlrtBCI, &st);
        }
        if (c_i + 1 > S.size(1)) {
          emlrtDynamicBoundsCheckR2012b(c_i + 1, 1, S.size(1), &x_emlrtBCI,
                                        &st);
        }
        if (static_cast<int32_T>(static_cast<uint32_T>(k) + 1U) >
            dfhdq.size(1)) {
          emlrtDynamicBoundsCheckR2012b(
              static_cast<int32_T>(static_cast<uint32_T>(k) + 1U), 1,
              dfhdq.size(1), &id_emlrtBCI, &st);
        }
        for (i8 = 0; i8 < 6; i8++) {
          dfhdq[i8 + 6 * k] = 0.0;
          for (i9 = 0; i9 < 6; i9++) {
            dfhdq[i8 + 6 * k] =
                dfhdq[i8 + 6 * k] +
                dICdq[c_i].f1[(i8 + 6 * i9) + 36 * k] * S[i9 + 6 * c_i];
          }
        }
        if (*emlrtBreakCheckR2012bFlagVar != 0) {
          emlrtBreakCheckR2012b(&st);
        }
      }
      if (c_i + 1 > S.size(1)) {
        emlrtDynamicBoundsCheckR2012b(c_i + 1, 1, S.size(1), &y_emlrtBCI, &st);
      }
      if (c_i + 1 > H_qi.size(0)) {
        emlrtDynamicBoundsCheckR2012b(c_i + 1, 1, H_qi.size(0), &gb_emlrtBCI,
                                      &st);
      }
      if (c_i + 1 > H_qi.size(1)) {
        emlrtDynamicBoundsCheckR2012b(c_i + 1, 1, H_qi.size(1), &hb_emlrtBCI,
                                      &st);
      }
      if (c_i > transmissionInertia.size(1) - 1) {
        emlrtDynamicBoundsCheckR2012b(c_i, 0, transmissionInertia.size(1) - 1,
                                      &bd_emlrtBCI, &st);
      }
      emlrtSubAssignSizeCheckR2012b(
          &b_H[0], 2,
          ((coder::array<real_T, 2U> *)&transmissionInertia[c_i].f1)->size(), 2,
          &c_emlrtECI, &st);
      i8 = transmissionInertia[c_i].f1.size(0);
      if (i8 < 1) {
        emlrtDynamicBoundsCheckR2012b(1, 1, i8, &ib_emlrtBCI, &st);
      }
      i8 = transmissionInertia[c_i].f1.size(1);
      if (i8 < 1) {
        emlrtDynamicBoundsCheckR2012b(1, 1, i8, &ib_emlrtBCI, &st);
      }
      b_qd = 0.0;
      for (i8 = 0; i8 < 6; i8++) {
        b_qd += S[i8 + 6 * c_i] * vJ[i8];
      }
      H_qi[c_i + H_qi.size(0) * c_i] = b_qd + transmissionInertia[c_i].f1[0];
      emlrtForLoopVectorCheckR2021a(1.0, 1.0, N, mxDOUBLE_CLASS,
                                    static_cast<int32_T>(N), &i_emlrtRTEI, &st);
      for (k = 0; k < unnamed_idx_1; k++) {
        if (c_i + 1 > S.size(1)) {
          emlrtDynamicBoundsCheckR2012b(c_i + 1, 1, S.size(1), &ab_emlrtBCI,
                                        &st);
        }
        if (k + 1 > dfhdq.size(1)) {
          emlrtDynamicBoundsCheckR2012b(k + 1, 1, dfhdq.size(1), &bb_emlrtBCI,
                                        &st);
        }
        b_qd = 0.0;
        for (i8 = 0; i8 < 6; i8++) {
          b_qd += S[i8 + 6 * c_i] * dfhdq[i8 + 6 * k];
        }
        if (c_i + 1 > a__1.size(0)) {
          emlrtDynamicBoundsCheckR2012b(c_i + 1, 1, a__1.size(0), &ff_emlrtBCI,
                                        &st);
        }
        if (c_i + 1 > a__1.size(1)) {
          emlrtDynamicBoundsCheckR2012b(c_i + 1, 1, a__1.size(1), &gf_emlrtBCI,
                                        &st);
        }
        if (static_cast<int32_T>(static_cast<uint32_T>(k) + 1U) >
            a__1.size(2)) {
          emlrtDynamicBoundsCheckR2012b(
              static_cast<int32_T>(static_cast<uint32_T>(k) + 1U), 1,
              a__1.size(2), &hf_emlrtBCI, &st);
        }
        a__1[(c_i + a__1.size(0) * c_i) + a__1.size(0) * a__1.size(1) * k] =
            b_qd;
        if (*emlrtBreakCheckR2012bFlagVar != 0) {
          emlrtBreakCheckR2012b(&st);
        }
      }
      b_j = static_cast<real_T>(c_i) + 1.0;
      int32_T exitg1;
      do {
        exitg1 = 0;
        if (*emlrtBreakCheckR2012bFlagVar != 0) {
          emlrtBreakCheckR2012b(&st);
        }
        if ((static_cast<int32_T>(b_j) < 1) ||
            (static_cast<int32_T>(b_j) > parent.size(1))) {
          emlrtDynamicBoundsCheckR2012b(static_cast<int32_T>(b_j), 1,
                                        parent.size(1), &ef_emlrtBCI, &st);
        }
        d = parent[static_cast<int32_T>(b_j) - 1];
        if (d > 0.0) {
          emlrtForLoopVectorCheckR2021a(1.0, 1.0, N, mxDOUBLE_CLASS,
                                        static_cast<int32_T>(N), &j_emlrtRTEI,
                                        &st);
          for (k = 0; k < unnamed_idx_1; k++) {
            if (static_cast<uint32_T>(k) + 1U == static_cast<uint32_T>(b_j)) {
              if ((static_cast<int32_T>(b_j) - 1 < 0) ||
                  (static_cast<int32_T>(b_j) - 1 > dXupdq.size(1) - 1)) {
                emlrtDynamicBoundsCheckR2012b(static_cast<int32_T>(b_j) - 1, 0,
                                              dXupdq.size(1) - 1, &ed_emlrtBCI,
                                              &st);
              }
              if ((static_cast<int32_T>(b_j) - 1 < 0) ||
                  (static_cast<int32_T>(b_j) - 1 > Xup.size(1) - 1)) {
                emlrtDynamicBoundsCheckR2012b(static_cast<int32_T>(b_j) - 1, 0,
                                              Xup.size(1) - 1, &fd_emlrtBCI,
                                              &st);
              }
              if (k + 1 > dfhdq.size(1)) {
                emlrtDynamicBoundsCheckR2012b(k + 1, 1, dfhdq.size(1),
                                              &cb_emlrtBCI, &st);
              }
              for (i8 = 0; i8 < 6; i8++) {
                b_qd = 0.0;
                d1 = 0.0;
                for (i9 = 0; i9 < 6; i9++) {
                  i11 = i9 + 6 * i8;
                  b_qd +=
                      dXupdq[static_cast<int32_T>(b_j) - 1].f1[i11] * vJ[i9];
                  d1 += Xup[static_cast<int32_T>(b_j) - 1].f1[i11] *
                        dfhdq[i9 + 6 * k];
                }
                b_Xup[i8] = d1;
                b_dXupdq[i8] = b_qd;
              }
              if (static_cast<int32_T>(static_cast<uint32_T>(k) + 1U) >
                  dfhdq.size(1)) {
                emlrtDynamicBoundsCheckR2012b(
                    static_cast<int32_T>(static_cast<uint32_T>(k) + 1U), 1,
                    dfhdq.size(1), &db_emlrtBCI, &st);
              }
              for (i8 = 0; i8 < 6; i8++) {
                dfhdq[i8 + 6 * k] = b_dXupdq[i8] + b_Xup[i8];
              }
            } else {
              if ((static_cast<int32_T>(b_j) - 1 < 0) ||
                  (static_cast<int32_T>(b_j) - 1 > Xup.size(1) - 1)) {
                emlrtDynamicBoundsCheckR2012b(static_cast<int32_T>(b_j) - 1, 0,
                                              Xup.size(1) - 1, &dd_emlrtBCI,
                                              &st);
              }
              if (k + 1 > dfhdq.size(1)) {
                emlrtDynamicBoundsCheckR2012b(k + 1, 1, dfhdq.size(1),
                                              &eb_emlrtBCI, &st);
              }
              if (static_cast<int32_T>(static_cast<uint32_T>(k) + 1U) >
                  dfhdq.size(1)) {
                emlrtDynamicBoundsCheckR2012b(
                    static_cast<int32_T>(static_cast<uint32_T>(k) + 1U), 1,
                    dfhdq.size(1), &ld_emlrtBCI, &st);
              }
              for (i8 = 0; i8 < 6; i8++) {
                b_qd = 0.0;
                for (i9 = 0; i9 < 6; i9++) {
                  b_qd += Xup[static_cast<int32_T>(b_j) - 1].f1[i9 + 6 * i8] *
                          dfhdq[i9 + 6 * k];
                }
                b_Xup[i8] = b_qd;
              }
              for (i8 = 0; i8 < 6; i8++) {
                dfhdq[i8 + 6 * k] = b_Xup[i8];
              }
            }
            if (*emlrtBreakCheckR2012bFlagVar != 0) {
              emlrtBreakCheckR2012b(&st);
            }
          }
          if ((static_cast<int32_T>(b_j) - 1 < 0) ||
              (static_cast<int32_T>(b_j) - 1 > Xup.size(1) - 1)) {
            emlrtDynamicBoundsCheckR2012b(static_cast<int32_T>(b_j) - 1, 0,
                                          Xup.size(1) - 1, &cd_emlrtBCI, &st);
          }
          for (i8 = 0; i8 < 6; i8++) {
            b_qd = 0.0;
            for (i9 = 0; i9 < 6; i9++) {
              b_qd +=
                  Xup[static_cast<int32_T>(b_j) - 1].f1[i9 + 6 * i8] * vJ[i9];
            }
            b_Xup[i8] = b_qd;
          }
          for (i8 = 0; i8 < 6; i8++) {
            vJ[i8] = b_Xup[i8];
          }
          if ((static_cast<int32_T>(b_j) < 1) ||
              (static_cast<int32_T>(b_j) > parent.size(1))) {
            emlrtDynamicBoundsCheckR2012b(static_cast<int32_T>(b_j), 1,
                                          parent.size(1), &if_emlrtBCI, &st);
          }
          b_j = d;
          if (d != static_cast<int32_T>(muDoubleScalarFloor(d))) {
            emlrtIntegerCheckR2012b(d, &k_emlrtDCI, &st);
          }
          if ((static_cast<int32_T>(d) < 1) ||
              (static_cast<int32_T>(d) > S.size(1))) {
            emlrtDynamicBoundsCheckR2012b(static_cast<int32_T>(d), 1, S.size(1),
                                          &fb_emlrtBCI, &st);
          }
          b_qd = 0.0;
          for (i8 = 0; i8 < 6; i8++) {
            b_qd += S[i8 + 6 * (static_cast<int32_T>(d) - 1)] * vJ[i8];
          }
          if (c_i + 1 > H_qi.size(0)) {
            emlrtDynamicBoundsCheckR2012b(c_i + 1, 1, H_qi.size(0),
                                          &jf_emlrtBCI, &st);
          }
          if ((static_cast<int32_T>(d) < 1) ||
              (static_cast<int32_T>(d) > H_qi.size(1))) {
            emlrtDynamicBoundsCheckR2012b(static_cast<int32_T>(d), 1,
                                          H_qi.size(1), &kf_emlrtBCI, &st);
          }
          H_qi[c_i + H_qi.size(0) * (static_cast<int32_T>(d) - 1)] = b_qd;
          if (c_i + 1 > H_qi.size(0)) {
            emlrtDynamicBoundsCheckR2012b(c_i + 1, 1, H_qi.size(0),
                                          &lf_emlrtBCI, &st);
          }
          if ((static_cast<int32_T>(d) < 1) ||
              (static_cast<int32_T>(d) > H_qi.size(1))) {
            emlrtDynamicBoundsCheckR2012b(static_cast<int32_T>(d), 1,
                                          H_qi.size(1), &mf_emlrtBCI, &st);
          }
          if ((static_cast<int32_T>(d) < 1) ||
              (static_cast<int32_T>(d) > H_qi.size(0))) {
            emlrtDynamicBoundsCheckR2012b(static_cast<int32_T>(d), 1,
                                          H_qi.size(0), &nf_emlrtBCI, &st);
          }
          if (c_i + 1 > H_qi.size(1)) {
            emlrtDynamicBoundsCheckR2012b(c_i + 1, 1, H_qi.size(1),
                                          &of_emlrtBCI, &st);
          }
          H_qi[(static_cast<int32_T>(d) + H_qi.size(0) * c_i) - 1] =
              H_qi[c_i + H_qi.size(0) * (static_cast<int32_T>(d) - 1)];
          emlrtForLoopVectorCheckR2021a(1.0, 1.0, N, mxDOUBLE_CLASS,
                                        static_cast<int32_T>(N), &k_emlrtRTEI,
                                        &st);
          for (k = 0; k < unnamed_idx_1; k++) {
            if ((static_cast<int32_T>(d) < 1) ||
                (static_cast<int32_T>(d) > S.size(1))) {
              emlrtDynamicBoundsCheckR2012b(static_cast<int32_T>(d), 1,
                                            S.size(1), &jb_emlrtBCI, &st);
            }
            if (k + 1 > dfhdq.size(1)) {
              emlrtDynamicBoundsCheckR2012b(k + 1, 1, dfhdq.size(1),
                                            &kb_emlrtBCI, &st);
            }
            b_qd = 0.0;
            for (i8 = 0; i8 < 6; i8++) {
              b_qd +=
                  S[i8 + 6 * (static_cast<int32_T>(d) - 1)] * dfhdq[i8 + 6 * k];
            }
            if (c_i + 1 > a__1.size(0)) {
              emlrtDynamicBoundsCheckR2012b(c_i + 1, 1, a__1.size(0),
                                            &pf_emlrtBCI, &st);
            }
            if ((static_cast<int32_T>(d) < 1) ||
                (static_cast<int32_T>(d) > a__1.size(1))) {
              emlrtDynamicBoundsCheckR2012b(static_cast<int32_T>(d), 1,
                                            a__1.size(1), &qf_emlrtBCI, &st);
            }
            if (static_cast<int32_T>(static_cast<uint32_T>(k) + 1U) >
                a__1.size(2)) {
              emlrtDynamicBoundsCheckR2012b(
                  static_cast<int32_T>(static_cast<uint32_T>(k) + 1U), 1,
                  a__1.size(2), &rf_emlrtBCI, &st);
            }
            a__1[(c_i + a__1.size(0) * (static_cast<int32_T>(d) - 1)) +
                 a__1.size(0) * a__1.size(1) * k] = b_qd;
            if (c_i + 1 > a__1.size(0)) {
              emlrtDynamicBoundsCheckR2012b(c_i + 1, 1, a__1.size(0),
                                            &sf_emlrtBCI, &st);
            }
            if ((static_cast<int32_T>(d) < 1) ||
                (static_cast<int32_T>(d) > a__1.size(1))) {
              emlrtDynamicBoundsCheckR2012b(static_cast<int32_T>(d), 1,
                                            a__1.size(1), &tf_emlrtBCI, &st);
            }
            if (static_cast<int32_T>(static_cast<uint32_T>(k) + 1U) >
                a__1.size(2)) {
              emlrtDynamicBoundsCheckR2012b(
                  static_cast<int32_T>(static_cast<uint32_T>(k) + 1U), 1,
                  a__1.size(2), &uf_emlrtBCI, &st);
            }
            if ((static_cast<int32_T>(d) < 1) ||
                (static_cast<int32_T>(d) > a__1.size(0))) {
              emlrtDynamicBoundsCheckR2012b(static_cast<int32_T>(d), 1,
                                            a__1.size(0), &vf_emlrtBCI, &st);
            }
            if (c_i + 1 > a__1.size(1)) {
              emlrtDynamicBoundsCheckR2012b(c_i + 1, 1, a__1.size(1),
                                            &wf_emlrtBCI, &st);
            }
            if (static_cast<int32_T>(static_cast<uint32_T>(k) + 1U) >
                a__1.size(2)) {
              emlrtDynamicBoundsCheckR2012b(
                  static_cast<int32_T>(static_cast<uint32_T>(k) + 1U), 1,
                  a__1.size(2), &xf_emlrtBCI, &st);
            }
            a__1[((static_cast<int32_T>(d) + a__1.size(0) * c_i) +
                  a__1.size(0) * a__1.size(1) * k) -
                 1] =
                a__1[(c_i + a__1.size(0) * (static_cast<int32_T>(d) - 1)) +
                     a__1.size(0) * a__1.size(1) * k];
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
    if (static_cast<int32_T>(N) != i) {
      emlrtIntegerCheckR2012b(N, &m_emlrtDCI, &st);
    }
    H_dot_qi.set_size(&x_emlrtRTEI, &st, static_cast<int32_T>(N),
                      H_dot_qi.size(1));
    if (static_cast<int32_T>(N) != i) {
      emlrtIntegerCheckR2012b(N, &n_emlrtDCI, &st);
    }
    H_dot_qi.set_size(&x_emlrtRTEI, &st, H_dot_qi.size(0),
                      static_cast<int32_T>(N));
    if (static_cast<int32_T>(N) != i) {
      emlrtIntegerCheckR2012b(N, &eb_emlrtDCI, &st);
    }
    for (i8 = 0; i8 < b_loop_ub_tmp; i8++) {
      H_dot_qi[i8] = 0.0;
    }
    emlrtForLoopVectorCheckR2021a(1.0, 1.0, N, mxDOUBLE_CLASS,
                                  static_cast<int32_T>(N), &l_emlrtRTEI, &st);
    for (loop_ub_tmp = 0; loop_ub_tmp < i7; loop_ub_tmp++) {
      if (loop_ub_tmp + 1 > a__1.size(2)) {
        emlrtDynamicBoundsCheckR2012b(loop_ub_tmp + 1, 1, a__1.size(2),
                                      &lb_emlrtBCI, &st);
      }
      if (loop_ub_tmp + 1 > qd.size(0)) {
        emlrtDynamicBoundsCheckR2012b(loop_ub_tmp + 1, 1, qd.size(0),
                                      &mb_emlrtBCI, &st);
      }
      b_qd = qd[loop_ub_tmp + qd.size(0) * b_i];
      k = a__1.size(1);
      dHdq_q_i.set_size(&y_emlrtRTEI, &st, a__1.size(0), a__1.size(1));
      for (i8 = 0; i8 < k; i8++) {
        b_loop_ub_tmp = a__1.size(0);
        for (i9 = 0; i9 < b_loop_ub_tmp; i9++) {
          dHdq_q_i[i9 + dHdq_q_i.size(0) * i8] =
              a__1[(i9 + a__1.size(0) * i8) +
                   a__1.size(0) * a__1.size(1) * loop_ub_tmp] *
              b_qd;
        }
      }
      if ((H_dot_qi.size(0) != dHdq_q_i.size(0)) &&
          ((H_dot_qi.size(0) != 1) && (dHdq_q_i.size(0) != 1))) {
        emlrtDimSizeImpxCheckR2021b(H_dot_qi.size(0), dHdq_q_i.size(0),
                                    &d_emlrtECI, &st);
      }
      if ((H_dot_qi.size(1) != dHdq_q_i.size(1)) &&
          ((H_dot_qi.size(1) != 1) && (dHdq_q_i.size(1) != 1))) {
        emlrtDimSizeImpxCheckR2021b(H_dot_qi.size(1), dHdq_q_i.size(1),
                                    &e_emlrtECI, &st);
      }
      if ((H_dot_qi.size(0) == dHdq_q_i.size(0)) &&
          (H_dot_qi.size(1) == dHdq_q_i.size(1))) {
        k = H_dot_qi.size(0) * H_dot_qi.size(1);
        for (i8 = 0; i8 < k; i8++) {
          H_dot_qi[i8] = H_dot_qi[i8] + dHdq_q_i[i8];
        }
      } else {
        b_st.site = &e_emlrtRSI;
        plus(&b_st, H_dot_qi, dHdq_q_i);
      }
      if (*emlrtBreakCheckR2012bFlagVar != 0) {
        emlrtBreakCheckR2012b(&st);
      }
    }
    if (b_i + 1 > H.size(2)) {
      emlrtDynamicBoundsCheckR2012b(b_i + 1, 1, H.size(2), &c_emlrtBCI,
                                    (emlrtConstCTX)sp);
    }
    b_H[0] = H.size(0);
    b_H[1] = H.size(1);
    emlrtSubAssignSizeCheckR2012b(&b_H[0], 2, H_qi.size(), 2, &emlrtECI,
                                  (emlrtCTX)sp);
    k = H_qi.size(1);
    for (i8 = 0; i8 < k; i8++) {
      b_loop_ub_tmp = H_qi.size(0);
      for (i9 = 0; i9 < b_loop_ub_tmp; i9++) {
        H[(i9 + H.size(0) * i8) + H.size(0) * H.size(1) * b_i] =
            H_qi[i9 + H_qi.size(0) * i8];
      }
    }
    if (b_i + 1 > H_dot.size(2)) {
      emlrtDynamicBoundsCheckR2012b(b_i + 1, 1, H_dot.size(2), &d_emlrtBCI,
                                    (emlrtConstCTX)sp);
    }
    b_H[0] = H_dot.size(0);
    b_H[1] = H_dot.size(1);
    emlrtSubAssignSizeCheckR2012b(&b_H[0], 2, H_dot_qi.size(), 2, &b_emlrtECI,
                                  (emlrtCTX)sp);
    k = H_dot_qi.size(1);
    for (i8 = 0; i8 < k; i8++) {
      b_loop_ub_tmp = H_dot_qi.size(0);
      for (i9 = 0; i9 < b_loop_ub_tmp; i9++) {
        H_dot[(i9 + H_dot.size(0) * i8) + H_dot.size(0) * H_dot.size(1) * b_i] =
            H_dot_qi[i9 + H_dot_qi.size(0) * i8];
      }
    }
    if (*emlrtBreakCheckR2012bFlagVar != 0) {
      emlrtBreakCheckR2012b((emlrtConstCTX)sp);
    }
  }
  emlrtHeapReferenceStackLeaveFcnR2012b((emlrtConstCTX)sp);
}

// End of code generation (getD_dot_crb_coder.cpp)
