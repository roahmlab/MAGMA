//
// Academic License - for use in teaching, academic research, and meeting
// course requirements at degree granting institutions only.  Not for
// government, commercial, or other organizational use.
//
// getdHdq_crb_coder.cpp
//
// Code generation for function 'getdHdq_crb_coder'
//

// Include files
#include "getdHdq_crb_coder.h"
#include "d_jcalc.h"
#include "getdHdq_crb_coder_data.h"
#include "getdHdq_crb_coder_types.h"
#include "rt_nonfinite.h"
#include "coder_array.h"
#include "mwmathutil.h"

// Type Definitions
struct cell_wrap_2 {
  real_T f1[6];
};

struct cell_wrap_3 {
  coder::array<real_T, 2U> f1;
};

struct cell_wrap_4 {
  coder::array<real_T, 3U> f1;
};

// Variable Definitions
static emlrtRSInfo emlrtRSI{
    60,                  // lineNo
    "getdHdq_crb_coder", // fcnName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m" // pathName
};

static emlrtRTEInfo emlrtRTEI{
    27,                  // lineNo
    9,                   // colNo
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m" // pName
};

static emlrtRTEInfo b_emlrtRTEI{
    41,                  // lineNo
    9,                   // colNo
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m" // pName
};

static emlrtBCInfo emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    64,                  // lineNo
    12,                  // colNo
    "S",                 // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo b_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    64,                  // lineNo
    18,                  // colNo
    "qd",                // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo c_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    73,                  // lineNo
    28,                  // colNo
    "S",                 // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo d_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    73,                  // lineNo
    15,                  // colNo
    "dvdx{i}",           // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtDCInfo emlrtDCI{
    76,                  // lineNo
    21,                  // colNo
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    1                                // checkKind
};

static emlrtRTEInfo c_emlrtRTEI{
    79,                  // lineNo
    13,                  // colNo
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m" // pName
};

static emlrtDCInfo b_emlrtDCI{
    81,                  // lineNo
    36,                  // colNo
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    1                                // checkKind
};

static emlrtDCInfo c_emlrtDCI{
    81,                  // lineNo
    61,                  // colNo
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    1                                // checkKind
};

static emlrtBCInfo e_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    81,                  // lineNo
    74,                  // colNo
    "dvdx{parent(i)}",   // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo f_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    81,                  // lineNo
    19,                  // colNo
    "dvdx{i}",           // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtDCInfo d_emlrtDCI{
    82,                  // lineNo
    40,                  // colNo
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    1                                // checkKind
};

static emlrtBCInfo g_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    82,                  // lineNo
    53,                  // colNo
    "dvdx{parent(i)}",   // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo h_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    82,                  // lineNo
    66,                  // colNo
    "S",                 // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo i_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    82,                  // lineNo
    19,                  // colNo
    "dvdx{i}",           // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtDCInfo e_emlrtDCI{
    84,                  // lineNo
    36,                  // colNo
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    1                                // checkKind
};

static emlrtBCInfo j_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    84,                  // lineNo
    49,                  // colNo
    "dvdx{parent(i)}",   // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtDCInfo f_emlrtDCI{
    85,                  // lineNo
    40,                  // colNo
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    1                                // checkKind
};

static emlrtBCInfo k_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    85,                  // lineNo
    53,                  // colNo
    "dvdx{parent(i)}",   // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtRTEInfo d_emlrtRTEI{
    100,                 // lineNo
    9,                   // colNo
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m" // pName
};

static emlrtRTEInfo e_emlrtRTEI{
    106,                 // lineNo
    9,                   // colNo
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m" // pName
};

static emlrtRTEInfo f_emlrtRTEI{
    111,                 // lineNo
    13,                  // colNo
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m" // pName
};

static emlrtDCInfo g_emlrtDCI{
    113,                 // lineNo
    45,                  // colNo
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    1                                // checkKind
};

static emlrtBCInfo l_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    113,                 // lineNo
    60,                  // colNo
    "dICdq{parent(i)}",  // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo m_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    113,                 // lineNo
    112,                 // colNo
    "dICdq{i}",          // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtDCInfo h_emlrtDCI{
    113,                 // lineNo
    19,                  // colNo
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    1                                // checkKind
};

static emlrtBCInfo n_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    113,                 // lineNo
    34,                  // colNo
    "dICdq{parent(i)}",  // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtDCInfo i_emlrtDCI{
    115,                 // lineNo
    45,                  // colNo
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    1                                // checkKind
};

static emlrtBCInfo o_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    115,                 // lineNo
    60,                  // colNo
    "dICdq{parent(i)}",  // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo p_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    115,                 // lineNo
    86,                  // colNo
    "dICdq{i}",          // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtDCInfo j_emlrtDCI{
    115,                 // lineNo
    19,                  // colNo
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    1                                // checkKind
};

static emlrtBCInfo q_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    115,                 // lineNo
    34,                  // colNo
    "dICdq{parent(i)}",  // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtRTEInfo g_emlrtRTEI{
    126,                 // lineNo
    9,                   // colNo
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m" // pName
};

static emlrtBCInfo r_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    127,                 // lineNo
    20,                  // colNo
    "S",                 // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtRTEInfo h_emlrtRTEI{
    132,                 // lineNo
    11,                  // colNo
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m" // pName
};

static emlrtBCInfo s_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    133,                 // lineNo
    31,                  // colNo
    "dICdq{i}",          // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo t_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    133,                 // lineNo
    40,                  // colNo
    "S",                 // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo u_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    138,                 // lineNo
    16,                  // colNo
    "S",                 // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtRTEInfo i_emlrtRTEI{
    141,                 // lineNo
    11,                  // colNo
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m" // pName
};

static emlrtBCInfo v_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    142,                 // lineNo
    23,                  // colNo
    "S",                 // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo w_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    142,                 // lineNo
    37,                  // colNo
    "dfhdq",             // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtRTEInfo j_emlrtRTEI{
    148,                 // lineNo
    13,                  // colNo
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m" // pName
};

static emlrtBCInfo x_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    150,                 // lineNo
    58,                  // colNo
    "dfhdq",             // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo y_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    150,                 // lineNo
    17,                  // colNo
    "dfhdq",             // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo ab_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    152,                 // lineNo
    40,                  // colNo
    "dfhdq",             // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtDCInfo k_emlrtDCI{
    159,                 // lineNo
    18,                  // colNo
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    1                                // checkKind
};

static emlrtBCInfo bb_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    159,                 // lineNo
    18,                  // colNo
    "S",                 // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtRTEInfo k_emlrtRTEI{
    163,                 // lineNo
    13,                  // colNo
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m" // pName
};

static emlrtBCInfo cb_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    164,                 // lineNo
    25,                  // colNo
    "S",                 // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo db_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    164,                 // lineNo
    39,                  // colNo
    "dfhdq",             // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo eb_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    59,                  // lineNo
    14,                  // colNo
    "jtype",             // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo fb_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    108,                 // lineNo
    41,                  // colNo
    "Xup",               // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo gb_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    65,                  // lineNo
    23,                  // colNo
    "Xtree",             // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo hb_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    108,                 // lineNo
    48,                  // colNo
    "IC",                // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo ib_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    108,                 // lineNo
    55,                  // colNo
    "Xup",               // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo jb_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    68,                  // lineNo
    29,                  // colNo
    "Xtree",             // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo kb_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    76,                  // lineNo
    16,                  // colNo
    "Xup",               // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo lb_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    76,                  // lineNo
    21,                  // colNo
    "v",                 // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo mb_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    73,                  // lineNo
    10,                  // colNo
    "dvdx",              // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo nb_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    127,                 // lineNo
    11,                  // colNo
    "IC",                // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo ob_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    115,                 // lineNo
    45,                  // colNo
    "dICdq",             // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo pb_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    113,                 // lineNo
    45,                  // colNo
    "dICdq",             // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo qb_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    115,                 // lineNo
    79,                  // colNo
    "dICdq",             // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo rb_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    113,                 // lineNo
    72,                  // colNo
    "dXupdq",            // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo sb_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    115,                 // lineNo
    69,                  // colNo
    "Xup",               // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo tb_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    84,                  // lineNo
    36,                  // colNo
    "dvdx",              // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo ub_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    81,                  // lineNo
    61,                  // colNo
    "dvdx",              // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo vb_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    113,                 // lineNo
    105,                 // colNo
    "dICdq",             // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo wb_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    113,                 // lineNo
    95,                  // colNo
    "Xup",               // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo xb_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    84,                  // lineNo
    28,                  // colNo
    "Xup",               // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo yb_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    81,                  // lineNo
    14,                  // colNo
    "dvdx",              // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo ac_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    81,                  // lineNo
    31,                  // colNo
    "dXupdq",            // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo bc_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    81,                  // lineNo
    36,                  // colNo
    "v",                 // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo cc_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    81,                  // lineNo
    53,                  // colNo
    "Xup",               // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo dc_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    115,                 // lineNo
    19,                  // colNo
    "dICdq",             // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo ec_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    115,                 // lineNo
    93,                  // colNo
    "Xup",               // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo fc_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    85,                  // lineNo
    40,                  // colNo
    "dvdx",              // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo gc_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    82,                  // lineNo
    40,                  // colNo
    "dvdx",              // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo hc_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    113,                 // lineNo
    128,                 // colNo
    "Xup",               // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo ic_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    85,                  // lineNo
    32,                  // colNo
    "Xup",               // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo jc_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    82,                  // lineNo
    14,                  // colNo
    "dvdx",              // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo kc_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    82,                  // lineNo
    32,                  // colNo
    "Xup",               // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo lc_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    133,                 // lineNo
    24,                  // colNo
    "dICdq",             // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo mc_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    113,                 // lineNo
    19,                  // colNo
    "dICdq",             // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo nc_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    113,                 // lineNo
    79,                  // colNo
    "IC",                // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo oc_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    113,                 // lineNo
    86,                  // colNo
    "Xup",               // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo pc_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    113,                 // lineNo
    119,                 // colNo
    "Xup",               // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo qc_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    113,                 // lineNo
    135,                 // colNo
    "IC",                // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo rc_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    113,                 // lineNo
    145,                 // colNo
    "dXupdq",            // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo sc_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    157,                 // lineNo
    14,                  // colNo
    "Xup",               // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo tc_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    152,                 // lineNo
    26,                  // colNo
    "Xup",               // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo uc_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    150,                 // lineNo
    29,                  // colNo
    "dXupdq",            // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo vc_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    150,                 // lineNo
    44,                  // colNo
    "Xup",               // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo wc_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    84,                  // lineNo
    19,                  // colNo
    "dvdx{i}",           // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo xc_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    84,                  // lineNo
    14,                  // colNo
    "dvdx",              // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo yc_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    133,                 // lineNo
    13,                  // colNo
    "dfhdq",             // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo ad_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    85,                  // lineNo
    19,                  // colNo
    "dvdx{i}",           // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo bd_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    85,                  // lineNo
    14,                  // colNo
    "dvdx",              // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo cd_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    152,                 // lineNo
    17,                  // colNo
    "dfhdq",             // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo dd_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    60,                  // lineNo
    29,                  // colNo
    "S",                 // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtDCInfo l_emlrtDCI{
    20,                  // lineNo
    19,                  // colNo
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    1                                // checkKind
};

static emlrtBCInfo ed_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    32,                  // lineNo
    10,                  // colNo
    "dvdx",              // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo fd_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    33,                  // lineNo
    12,                  // colNo
    "dfvpdx",            // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo gd_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    101,                 // lineNo
    11,                  // colNo
    "dICdq",             // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtDCInfo m_emlrtDCI{
    18,                  // lineNo
    12,                  // colNo
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    1                                // checkKind
};

static emlrtDCInfo n_emlrtDCI{
    17,                  // lineNo
    14,                  // colNo
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    1                                // checkKind
};

static emlrtDCInfo o_emlrtDCI{
    17,                  // lineNo
    14,                  // colNo
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    4                                // checkKind
};

static emlrtDCInfo p_emlrtDCI{
    20,                  // lineNo
    1,                   // colNo
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    1                                // checkKind
};

static emlrtBCInfo hd_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    24,                  // lineNo
    15,                  // colNo
    "dvdx",              // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo id_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    24,                  // lineNo
    15,                  // colNo
    "dfvpdx",            // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo jd_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    28,                  // lineNo
    5,                   // colNo
    "Xup",               // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo kd_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    29,                  // lineNo
    5,                   // colNo
    "v",                 // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo ld_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    30,                  // lineNo
    5,                   // colNo
    "fvp",               // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo md_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    31,                  // lineNo
    5,                   // colNo
    "dXupdq",            // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtDCInfo q_emlrtDCI{
    32,                  // lineNo
    21,                  // colNo
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    1                                // checkKind
};

static emlrtBCInfo nd_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    32,                  // lineNo
    5,                   // colNo
    "dvdx",              // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo od_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    24,                  // lineNo
    15,                  // colNo
    "dICdq",             // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtDCInfo r_emlrtDCI{
    33,                  // lineNo
    23,                  // colNo
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    1                                // checkKind
};

static emlrtDCInfo s_emlrtDCI{
    101,                 // lineNo
    22,                  // colNo
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    1                                // checkKind
};

static emlrtBCInfo pd_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    60,                  // lineNo
    51,                  // colNo
    "q",                 // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo qd_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    33,                  // lineNo
    5,                   // colNo
    "dfvpdx",            // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtDCInfo t_emlrtDCI{
    123,                 // lineNo
    11,                  // colNo
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    1                                // checkKind
};

static emlrtBCInfo rd_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    107,                 // lineNo
    13,                  // colNo
    "parent",            // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo sd_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    65,                  // lineNo
    3,                   // colNo
    "Xup",               // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtDCInfo u_emlrtDCI{
    124,                 // lineNo
    14,                  // colNo
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    1                                // checkKind
};

static emlrtBCInfo td_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    68,                  // lineNo
    3,                   // colNo
    "dXupdq",            // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo ud_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    108,                 // lineNo
    21,                  // colNo
    "IC",                // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtDCInfo v_emlrtDCI{
    108,                 // lineNo
    21,                  // colNo
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    1                                // checkKind
};

static emlrtBCInfo vd_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    108,                 // lineNo
    21,                  // colNo
    "parent",            // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo wd_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    71,                  // lineNo
    13,                  // colNo
    "parent",            // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo xd_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    108,                 // lineNo
    5,                   // colNo
    "IC",                // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtDCInfo w_emlrtDCI{
    108,                 // lineNo
    5,                   // colNo
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    1                                // checkKind
};

static emlrtBCInfo yd_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    108,                 // lineNo
    5,                   // colNo
    "parent",            // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo ae_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    101,                 // lineNo
    5,                   // colNo
    "dICdq",             // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo be_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    72,                  // lineNo
    5,                   // colNo
    "v",                 // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo ce_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    76,                  // lineNo
    28,                  // colNo
    "parent",            // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo de_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    76,                  // lineNo
    5,                   // colNo
    "v",                 // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo ee_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    73,                  // lineNo
    5,                   // colNo
    "dvdx",              // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo fe_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    115,                 // lineNo
    52,                  // colNo
    "parent",            // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo ge_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    113,                 // lineNo
    52,                  // colNo
    "parent",            // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo he_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    115,                 // lineNo
    26,                  // colNo
    "parent",            // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo ie_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    84,                  // lineNo
    43,                  // colNo
    "parent",            // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo je_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    81,                  // lineNo
    68,                  // colNo
    "parent",            // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo ke_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    113,                 // lineNo
    26,                  // colNo
    "parent",            // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo le_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    81,                  // lineNo
    43,                  // colNo
    "parent",            // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtDCInfo x_emlrtDCI{
    130,                 // lineNo
    17,                  // colNo
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    1                                // checkKind
};

static emlrtBCInfo me_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    84,                  // lineNo
    9,                   // colNo
    "dvdx",              // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo ne_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    85,                  // lineNo
    47,                  // colNo
    "parent",            // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo oe_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    81,                  // lineNo
    9,                   // colNo
    "dvdx",              // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo pe_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    82,                  // lineNo
    47,                  // colNo
    "parent",            // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo qe_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    115,                 // lineNo
    13,                  // colNo
    "dICdq",             // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo re_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    85,                  // lineNo
    9,                   // colNo
    "dvdx",              // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo se_emlrtBCI{
    -1,                    // iFirst
    -1,                    // iLast
    138,                   // lineNo
    47,                    // colNo
    "transmissionInertia", // aName
    "getdHdq_crb_coder",   // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo te_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    138,                 // lineNo
    5,                   // colNo
    "H",                 // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo ue_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    138,                 // lineNo
    7,                   // colNo
    "H",                 // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo ve_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    82,                  // lineNo
    9,                   // colNo
    "dvdx",              // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo we_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    113,                 // lineNo
    13,                  // colNo
    "dICdq",             // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo xe_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    146,                 // lineNo
    16,                  // colNo
    "parent",            // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo ye_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    142,                 // lineNo
    10,                  // colNo
    "dHdq",              // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo af_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    142,                 // lineNo
    12,                  // colNo
    "dHdq",              // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo bf_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    142,                 // lineNo
    14,                  // colNo
    "dHdq",              // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo cf_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    158,                 // lineNo
    16,                  // colNo
    "parent",            // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo df_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    159,                 // lineNo
    7,                   // colNo
    "H",                 // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo ef_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    159,                 // lineNo
    9,                   // colNo
    "H",                 // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo ff_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    160,                 // lineNo
    16,                  // colNo
    "H",                 // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo gf_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    160,                 // lineNo
    18,                  // colNo
    "H",                 // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo hf_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    160,                 // lineNo
    7,                   // colNo
    "H",                 // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo if_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    160,                 // lineNo
    9,                   // colNo
    "H",                 // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo jf_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    164,                 // lineNo
    12,                  // colNo
    "dHdq",              // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo kf_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    164,                 // lineNo
    14,                  // colNo
    "dHdq",              // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo lf_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    164,                 // lineNo
    16,                  // colNo
    "dHdq",              // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo mf_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    165,                 // lineNo
    26,                  // colNo
    "dHdq",              // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo nf_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    165,                 // lineNo
    28,                  // colNo
    "dHdq",              // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo of_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    165,                 // lineNo
    30,                  // colNo
    "dHdq",              // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo pf_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    165,                 // lineNo
    12,                  // colNo
    "dHdq",              // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo qf_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    165,                 // lineNo
    14,                  // colNo
    "dHdq",              // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtBCInfo rf_emlrtBCI{
    -1,                  // iFirst
    -1,                  // iLast
    165,                 // lineNo
    16,                  // colNo
    "dHdq",              // aName
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m", // pName
    0                                // checkKind
};

static emlrtRTEInfo l_emlrtRTEI{
    17,                  // lineNo
    14,                  // colNo
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m" // pName
};

static emlrtRTEInfo m_emlrtRTEI{
    20,                  // lineNo
    1,                   // colNo
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m" // pName
};

static emlrtRTEInfo n_emlrtRTEI{
    1,                   // lineNo
    21,                  // colNo
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m" // pName
};

static emlrtRTEInfo o_emlrtRTEI{
    98,                  // lineNo
    16,                  // colNo
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m" // pName
};

static emlrtRTEInfo p_emlrtRTEI{
    32,                  // lineNo
    5,                   // colNo
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m" // pName
};

static emlrtRTEInfo q_emlrtRTEI{
    33,                  // lineNo
    5,                   // colNo
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m" // pName
};

static emlrtRTEInfo r_emlrtRTEI{
    95,                  // lineNo
    1,                   // colNo
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m" // pName
};

static emlrtRTEInfo s_emlrtRTEI{
    101,                 // lineNo
    5,                   // colNo
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m" // pName
};

static emlrtRTEInfo t_emlrtRTEI{
    123,                 // lineNo
    1,                   // colNo
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m" // pName
};

static emlrtRTEInfo u_emlrtRTEI{
    124,                 // lineNo
    1,                   // colNo
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m" // pName
};

static emlrtRTEInfo v_emlrtRTEI{
    130,                 // lineNo
    3,                   // colNo
    "getdHdq_crb_coder", // fName
    "/home/enninful/Desktop/Mich_PhD/AGHF/AGHF_pinnochio/differentiate/"
    "pinocchio/getdHdq_crb_coder.m" // pName
};

// Function Definitions
void getdHdq_crb_coder(const emlrtStack *sp, real_T N,
                       const coder::array<cell_wrap_0, 2U> &jtype,
                       const coder::array<cell_wrap_1, 2U> &Xtree,
                       const coder::array<real_T, 2U> &parent,
                       const coder::array<cell_wrap_1, 2U> &b_I,
                       const coder::array<real_T, 2U> &transmissionInertia,
                       const coder::array<real_T, 2U> &q,
                       const coder::array<real_T, 2U> &qd,
                       coder::array<real_T, 2U> &H,
                       coder::array<real_T, 3U> &dHdq)
{
  coder::array<cell_wrap_1, 2U> IC;
  coder::array<cell_wrap_1, 2U> Xup;
  coder::array<cell_wrap_1, 2U> dXupdq;
  coder::array<cell_wrap_2, 2U> fvp;
  coder::array<cell_wrap_2, 2U> v;
  coder::array<cell_wrap_3, 2U> dfvpdx;
  coder::array<cell_wrap_3, 2U> dvdx;
  coder::array<cell_wrap_4, 2U> dICdq;
  coder::array<real_T, 2U> S;
  coder::array<real_T, 2U> dfhdq;
  emlrtStack st;
  real_T XJ[36];
  real_T dXJdq[36];
  real_T ddXJddq[36];
  real_T b_Xup[6];
  real_T b_dXupdq[6];
  real_T vJ[6];
  real_T b_S;
  real_T b_j;
  real_T d;
  real_T d1;
  int32_T b_loop_ub_tmp;
  int32_T i;
  int32_T i1;
  int32_T i2;
  int32_T i4;
  int32_T k;
  int32_T loop_ub_tmp;
  int32_T unnamed_idx_1_tmp;
  st.prev = sp;
  st.tls = sp->tls;
  emlrtHeapReferenceStackEnterFcnR2012b((emlrtConstCTX)sp);
  // A function to get the mass matrix and it's derivative based featherstone's
  // implementation of the Composite Rigid Body Algorithm. This function has
  // been modified to be able to be acccepted by matlab coder.
  //  get_gravity(model);%get_gravity(model);
  //  variables that need to be differentiated:
  //  1. Xup (Xup{i} -> q{i})
  //  2. fvp (fvp{i} -> q{1:i}, qd{1:i})
  //  3. IC  (IC{i}  -> q{1:i})
  Xup.set_size(&l_emlrtRTEI, sp, 1, Xup.size(1));
  if (!(N >= 0.0)) {
    emlrtNonNegativeCheckR2012b(N, &o_emlrtDCI, (emlrtConstCTX)sp);
  }
  i = static_cast<int32_T>(muDoubleScalarFloor(N));
  if (N != i) {
    emlrtIntegerCheckR2012b(N, &n_emlrtDCI, (emlrtConstCTX)sp);
  }
  Xup.set_size(&l_emlrtRTEI, sp, Xup.size(0), static_cast<int32_T>(N));
  if (N != i) {
    emlrtIntegerCheckR2012b(N, &m_emlrtDCI, (emlrtConstCTX)sp);
  }
  unnamed_idx_1_tmp = static_cast<int32_T>(N);
  S.set_size(&m_emlrtRTEI, sp, 6, S.size(1));
  if (static_cast<int32_T>(N) != i) {
    emlrtIntegerCheckR2012b(N, &l_emlrtDCI, (emlrtConstCTX)sp);
  }
  S.set_size(&m_emlrtRTEI, sp, S.size(0), static_cast<int32_T>(N));
  if (static_cast<int32_T>(N) != i) {
    emlrtIntegerCheckR2012b(N, &p_emlrtDCI, (emlrtConstCTX)sp);
  }
  loop_ub_tmp = 6 * static_cast<int32_T>(N);
  for (i1 = 0; i1 < loop_ub_tmp; i1++) {
    S[i1] = 0.0;
  }
  dvdx.set_size(&n_emlrtRTEI, sp, 1, static_cast<int32_T>(N));
  for (i1 = 0; i1 < unnamed_idx_1_tmp; i1++) {
    if (i1 > dvdx.size(1) - 1) {
      emlrtDynamicBoundsCheckR2012b(i1, 0, dvdx.size(1) - 1, &hd_emlrtBCI,
                                    (emlrtConstCTX)sp);
    }
    dvdx[dvdx.size(0) * i1].f1.set_size(&n_emlrtRTEI, sp, 6,
                                        dvdx[dvdx.size(0) * i1].f1.size(1));
    if (i1 > dvdx.size(1) - 1) {
      emlrtDynamicBoundsCheckR2012b(i1, 0, dvdx.size(1) - 1, &hd_emlrtBCI,
                                    (emlrtConstCTX)sp);
    }
    dvdx[dvdx.size(0) * i1].f1.set_size(&n_emlrtRTEI, sp,
                                        dvdx[dvdx.size(0) * i1].f1.size(0), 0);
    if (*emlrtBreakCheckR2012bFlagVar != 0) {
      emlrtBreakCheckR2012b((emlrtConstCTX)sp);
    }
  }
  dfvpdx.set_size(&n_emlrtRTEI, sp, 1, static_cast<int32_T>(N));
  for (i1 = 0; i1 < unnamed_idx_1_tmp; i1++) {
    if (i1 > dfvpdx.size(1) - 1) {
      emlrtDynamicBoundsCheckR2012b(i1, 0, dfvpdx.size(1) - 1, &id_emlrtBCI,
                                    (emlrtConstCTX)sp);
    }
    dfvpdx[dfvpdx.size(0) * i1].f1.set_size(
        &n_emlrtRTEI, sp, 6, dfvpdx[dfvpdx.size(0) * i1].f1.size(1));
    if (i1 > dfvpdx.size(1) - 1) {
      emlrtDynamicBoundsCheckR2012b(i1, 0, dfvpdx.size(1) - 1, &id_emlrtBCI,
                                    (emlrtConstCTX)sp);
    }
    dfvpdx[dfvpdx.size(0) * i1].f1.set_size(
        &n_emlrtRTEI, sp, dfvpdx[dfvpdx.size(0) * i1].f1.size(0), 0);
    if (*emlrtBreakCheckR2012bFlagVar != 0) {
      emlrtBreakCheckR2012b((emlrtConstCTX)sp);
    }
  }
  emlrtForLoopVectorCheckR2021a(1.0, 1.0, N, mxDOUBLE_CLASS,
                                static_cast<int32_T>(N), &emlrtRTEI,
                                (emlrtConstCTX)sp);
  v.set_size(&o_emlrtRTEI, sp, 1, static_cast<int32_T>(N));
  fvp.set_size(&o_emlrtRTEI, sp, 1, static_cast<int32_T>(N));
  dXupdq.set_size(&o_emlrtRTEI, sp, 1, static_cast<int32_T>(N));
  dvdx.set_size(&o_emlrtRTEI, sp, 1, static_cast<int32_T>(N));
  dfvpdx.set_size(&o_emlrtRTEI, sp, 1, static_cast<int32_T>(N));
  for (int32_T b_i{0}; b_i < unnamed_idx_1_tmp; b_i++) {
    uint32_T unnamed_idx_1;
    for (i1 = 0; i1 < 36; i1++) {
      if (b_i > Xup.size(1) - 1) {
        emlrtDynamicBoundsCheckR2012b(b_i, 0, Xup.size(1) - 1, &jd_emlrtBCI,
                                      (emlrtConstCTX)sp);
      }
      Xup[b_i].f1[i1] = 0.0;
    }
    for (i1 = 0; i1 < 6; i1++) {
      if (b_i > v.size(1) - 1) {
        emlrtDynamicBoundsCheckR2012b(b_i, 0, v.size(1) - 1, &kd_emlrtBCI,
                                      (emlrtConstCTX)sp);
      }
      v[b_i].f1[i1] = 0.0;
    }
    for (i1 = 0; i1 < 6; i1++) {
      if (b_i > fvp.size(1) - 1) {
        emlrtDynamicBoundsCheckR2012b(b_i, 0, fvp.size(1) - 1, &ld_emlrtBCI,
                                      (emlrtConstCTX)sp);
      }
      fvp[b_i].f1[i1] = 0.0;
    }
    for (i1 = 0; i1 < 36; i1++) {
      if (b_i > dXupdq.size(1) - 1) {
        emlrtDynamicBoundsCheckR2012b(b_i, 0, dXupdq.size(1) - 1, &md_emlrtBCI,
                                      (emlrtConstCTX)sp);
      }
      dXupdq[b_i].f1[i1] = 0.0;
    }
    unnamed_idx_1 = 2U * static_cast<uint32_T>(N);
    if (static_cast<real_T>(unnamed_idx_1) !=
        static_cast<int32_T>(unnamed_idx_1)) {
      emlrtIntegerCheckR2012b(static_cast<real_T>(unnamed_idx_1), &q_emlrtDCI,
                              (emlrtConstCTX)sp);
    }
    if (b_i > dvdx.size(1) - 1) {
      emlrtDynamicBoundsCheckR2012b(b_i, 0, dvdx.size(1) - 1, &ed_emlrtBCI,
                                    (emlrtConstCTX)sp);
    }
    dvdx[dvdx.size(0) * b_i].f1.set_size(&p_emlrtRTEI, sp, 6,
                                         dvdx[dvdx.size(0) * b_i].f1.size(1));
    if (b_i > dvdx.size(1) - 1) {
      emlrtDynamicBoundsCheckR2012b(b_i, 0, dvdx.size(1) - 1, &ed_emlrtBCI,
                                    (emlrtConstCTX)sp);
    }
    dvdx[dvdx.size(0) * b_i].f1.set_size(&p_emlrtRTEI, sp,
                                         dvdx[dvdx.size(0) * b_i].f1.size(0),
                                         static_cast<int32_T>(unnamed_idx_1));
    if (b_i > dvdx.size(1) - 1) {
      emlrtDynamicBoundsCheckR2012b(b_i, 0, dvdx.size(1) - 1, &ed_emlrtBCI,
                                    (emlrtConstCTX)sp);
    }
    b_loop_ub_tmp = 6 * static_cast<int32_T>(unnamed_idx_1);
    for (i1 = 0; i1 < b_loop_ub_tmp; i1++) {
      if (b_i > dvdx.size(1) - 1) {
        emlrtDynamicBoundsCheckR2012b(b_i, 0, dvdx.size(1) - 1, &nd_emlrtBCI,
                                      (emlrtConstCTX)sp);
      }
      dvdx[b_i].f1[i1] = 0.0;
    }
    if (static_cast<real_T>(unnamed_idx_1) !=
        static_cast<int32_T>(unnamed_idx_1)) {
      emlrtIntegerCheckR2012b(static_cast<real_T>(unnamed_idx_1), &r_emlrtDCI,
                              (emlrtConstCTX)sp);
    }
    if (b_i > dfvpdx.size(1) - 1) {
      emlrtDynamicBoundsCheckR2012b(b_i, 0, dfvpdx.size(1) - 1, &fd_emlrtBCI,
                                    (emlrtConstCTX)sp);
    }
    dfvpdx[dfvpdx.size(0) * b_i].f1.set_size(
        &q_emlrtRTEI, sp, 6, dfvpdx[dfvpdx.size(0) * b_i].f1.size(1));
    if (b_i > dfvpdx.size(1) - 1) {
      emlrtDynamicBoundsCheckR2012b(b_i, 0, dfvpdx.size(1) - 1, &fd_emlrtBCI,
                                    (emlrtConstCTX)sp);
    }
    dfvpdx[dfvpdx.size(0) * b_i].f1.set_size(
        &q_emlrtRTEI, sp, dfvpdx[dfvpdx.size(0) * b_i].f1.size(0),
        static_cast<int32_T>(unnamed_idx_1));
    if (b_i > dfvpdx.size(1) - 1) {
      emlrtDynamicBoundsCheckR2012b(b_i, 0, dfvpdx.size(1) - 1, &fd_emlrtBCI,
                                    (emlrtConstCTX)sp);
    }
    for (i1 = 0; i1 < b_loop_ub_tmp; i1++) {
      if (b_i > dfvpdx.size(1) - 1) {
        emlrtDynamicBoundsCheckR2012b(b_i, 0, dfvpdx.size(1) - 1, &qd_emlrtBCI,
                                      (emlrtConstCTX)sp);
      }
      dfvpdx[b_i].f1[i1] = 0.0;
    }
    if (*emlrtBreakCheckR2012bFlagVar != 0) {
      emlrtBreakCheckR2012b((emlrtConstCTX)sp);
    }
  }
  emlrtForLoopVectorCheckR2021a(1.0, 1.0, N, mxDOUBLE_CLASS,
                                static_cast<int32_T>(N), &b_emlrtRTEI,
                                (emlrtConstCTX)sp);
  for (int32_T b_i{0}; b_i < unnamed_idx_1_tmp; b_i++) {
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
    if (b_i > jtype.size(1) - 1) {
      emlrtDynamicBoundsCheckR2012b(b_i, 0, jtype.size(1) - 1, &eb_emlrtBCI,
                                    (emlrtConstCTX)sp);
    }
    if (b_i + 1 > S.size(1)) {
      emlrtDynamicBoundsCheckR2012b(b_i + 1, 1, S.size(1), &dd_emlrtBCI,
                                    (emlrtConstCTX)sp);
    }
    i1 = q.size(0) * q.size(1);
    if (b_i + 1 > i1) {
      emlrtDynamicBoundsCheckR2012b(b_i + 1, 1, i1, &pd_emlrtBCI,
                                    (emlrtConstCTX)sp);
    }
    st.site = &emlrtRSI;
    d_jcalc(&st, jtype[b_i].f1, q[b_i], XJ, dXJdq, ddXJddq, vJ);
    for (int32_T i3{0}; i3 < 6; i3++) {
      (*(real_T(*)[6]) & S[6 * b_i])[i3] = vJ[i3];
    }
    if (b_i + 1 > S.size(1)) {
      emlrtDynamicBoundsCheckR2012b(b_i + 1, 1, S.size(1), &emlrtBCI,
                                    (emlrtConstCTX)sp);
    }
    i1 = qd.size(0) * qd.size(1);
    if (b_i + 1 > i1) {
      emlrtDynamicBoundsCheckR2012b(b_i + 1, 1, i1, &b_emlrtBCI,
                                    (emlrtConstCTX)sp);
    }
    for (i1 = 0; i1 < 6; i1++) {
      vJ[i1] = S[i1 + 6 * b_i] * qd[b_i];
    }
    if (b_i > Xtree.size(1) - 1) {
      emlrtDynamicBoundsCheckR2012b(b_i, 0, Xtree.size(1) - 1, &gb_emlrtBCI,
                                    (emlrtConstCTX)sp);
    }
    for (i1 = 0; i1 < 6; i1++) {
      for (i2 = 0; i2 < 6; i2++) {
        if (b_i > Xup.size(1) - 1) {
          emlrtDynamicBoundsCheckR2012b(b_i, 0, Xup.size(1) - 1, &sd_emlrtBCI,
                                        (emlrtConstCTX)sp);
        }
        i4 = i1 + 6 * i2;
        Xup[b_i].f1[i4] = 0.0;
        for (b_loop_ub_tmp = 0; b_loop_ub_tmp < 6; b_loop_ub_tmp++) {
          if (b_i > Xup.size(1) - 1) {
            emlrtDynamicBoundsCheckR2012b(b_i, 0, Xup.size(1) - 1, &sd_emlrtBCI,
                                          (emlrtConstCTX)sp);
          }
          if (b_i > Xup.size(1) - 1) {
            emlrtDynamicBoundsCheckR2012b(b_i, 0, Xup.size(1) - 1, &sd_emlrtBCI,
                                          (emlrtConstCTX)sp);
          }
          Xup[b_i].f1[i4] =
              Xup[b_i].f1[i4] + XJ[i1 + 6 * b_loop_ub_tmp] *
                                    Xtree[b_i].f1[b_loop_ub_tmp + 6 * i2];
        }
      }
    }
    if (b_i > Xtree.size(1) - 1) {
      emlrtDynamicBoundsCheckR2012b(b_i, 0, Xtree.size(1) - 1, &jb_emlrtBCI,
                                    (emlrtConstCTX)sp);
    }
    for (i1 = 0; i1 < 6; i1++) {
      for (i2 = 0; i2 < 6; i2++) {
        if (b_i > dXupdq.size(1) - 1) {
          emlrtDynamicBoundsCheckR2012b(b_i, 0, dXupdq.size(1) - 1,
                                        &td_emlrtBCI, (emlrtConstCTX)sp);
        }
        i4 = i1 + 6 * i2;
        dXupdq[b_i].f1[i4] = 0.0;
        for (b_loop_ub_tmp = 0; b_loop_ub_tmp < 6; b_loop_ub_tmp++) {
          if (b_i > dXupdq.size(1) - 1) {
            emlrtDynamicBoundsCheckR2012b(b_i, 0, dXupdq.size(1) - 1,
                                          &td_emlrtBCI, (emlrtConstCTX)sp);
          }
          dXupdq[b_i].f1[i4] =
              dXupdq[b_i].f1[i4] + dXJdq[i1 + 6 * b_loop_ub_tmp] *
                                       Xtree[b_i].f1[b_loop_ub_tmp + 6 * i2];
        }
      }
    }
    if (b_i + 1 > parent.size(1)) {
      emlrtDynamicBoundsCheckR2012b(b_i + 1, 1, parent.size(1), &wd_emlrtBCI,
                                    (emlrtConstCTX)sp);
    }
    if (parent[b_i] == 0.0) {
      for (i1 = 0; i1 < 6; i1++) {
        if (b_i > v.size(1) - 1) {
          emlrtDynamicBoundsCheckR2012b(b_i, 0, v.size(1) - 1, &be_emlrtBCI,
                                        (emlrtConstCTX)sp);
        }
        v[b_i].f1[i1] = vJ[i1];
      }
      if (b_i + 1 > S.size(1)) {
        emlrtDynamicBoundsCheckR2012b(b_i + 1, 1, S.size(1), &c_emlrtBCI,
                                      (emlrtConstCTX)sp);
      }
      if (b_i > dvdx.size(1) - 1) {
        emlrtDynamicBoundsCheckR2012b(b_i, 0, dvdx.size(1) - 1, &mb_emlrtBCI,
                                      (emlrtConstCTX)sp);
      }
      i1 = dvdx[b_i].f1.size(1);
      k = (b_i + static_cast<int32_T>(N)) + 1;
      if ((k < 1) || (k > i1)) {
        emlrtDynamicBoundsCheckR2012b(k, 1, i1, &d_emlrtBCI, (emlrtConstCTX)sp);
      }
      for (i1 = 0; i1 < 6; i1++) {
        if (b_i > dvdx.size(1) - 1) {
          emlrtDynamicBoundsCheckR2012b(b_i, 0, dvdx.size(1) - 1, &ee_emlrtBCI,
                                        (emlrtConstCTX)sp);
        }
        dvdx[b_i].f1[i1 + 6 * (k - 1)] = S[i1 + 6 * b_i];
      }
    } else {
      if (b_i > Xup.size(1) - 1) {
        emlrtDynamicBoundsCheckR2012b(b_i, 0, Xup.size(1) - 1, &kb_emlrtBCI,
                                      (emlrtConstCTX)sp);
      }
      if (b_i + 1 > parent.size(1)) {
        emlrtDynamicBoundsCheckR2012b(b_i + 1, 1, parent.size(1), &ce_emlrtBCI,
                                      (emlrtConstCTX)sp);
      }
      d = parent[b_i];
      if (d != static_cast<int32_T>(muDoubleScalarFloor(d))) {
        emlrtIntegerCheckR2012b(d, &emlrtDCI, (emlrtConstCTX)sp);
      }
      if ((static_cast<int32_T>(d) - 1 < 0) ||
          (static_cast<int32_T>(d) - 1 > v.size(1) - 1)) {
        emlrtDynamicBoundsCheckR2012b(static_cast<int32_T>(d) - 1, 0,
                                      v.size(1) - 1, &lb_emlrtBCI,
                                      (emlrtConstCTX)sp);
      }
      for (i1 = 0; i1 < 6; i1++) {
        d = 0.0;
        for (i2 = 0; i2 < 6; i2++) {
          d += Xup[b_i].f1[i1 + 6 * i2] *
               v[static_cast<int32_T>(parent[b_i]) - 1].f1[i2];
        }
        b_Xup[i1] = d + vJ[i1];
      }
      for (i1 = 0; i1 < 6; i1++) {
        if (b_i > v.size(1) - 1) {
          emlrtDynamicBoundsCheckR2012b(b_i, 0, v.size(1) - 1, &de_emlrtBCI,
                                        (emlrtConstCTX)sp);
        }
        v[b_i].f1[i1] = b_Xup[i1];
      }
      emlrtForLoopVectorCheckR2021a(1.0, 1.0, N, mxDOUBLE_CLASS,
                                    static_cast<int32_T>(N), &c_emlrtRTEI,
                                    (emlrtConstCTX)sp);
      for (k = 0; k < unnamed_idx_1_tmp; k++) {
        if (static_cast<uint32_T>(k) + 1U == static_cast<uint32_T>(b_i + 1)) {
          if (b_i + 1 > parent.size(1)) {
            emlrtDynamicBoundsCheckR2012b(b_i + 1, 1, parent.size(1),
                                          &je_emlrtBCI, (emlrtConstCTX)sp);
          }
          d = parent[b_i];
          if (d != static_cast<int32_T>(muDoubleScalarFloor(d))) {
            emlrtIntegerCheckR2012b(d, &c_emlrtDCI, (emlrtConstCTX)sp);
          }
          if ((static_cast<int32_T>(d) - 1 < 0) ||
              (static_cast<int32_T>(d) - 1 > dvdx.size(1) - 1)) {
            emlrtDynamicBoundsCheckR2012b(static_cast<int32_T>(d) - 1, 0,
                                          dvdx.size(1) - 1, &ub_emlrtBCI,
                                          (emlrtConstCTX)sp);
          }
          if (b_i > dXupdq.size(1) - 1) {
            emlrtDynamicBoundsCheckR2012b(b_i, 0, dXupdq.size(1) - 1,
                                          &ac_emlrtBCI, (emlrtConstCTX)sp);
          }
          if (b_i + 1 > parent.size(1)) {
            emlrtDynamicBoundsCheckR2012b(b_i + 1, 1, parent.size(1),
                                          &le_emlrtBCI, (emlrtConstCTX)sp);
          }
          d = parent[b_i];
          if (d != static_cast<int32_T>(muDoubleScalarFloor(d))) {
            emlrtIntegerCheckR2012b(d, &b_emlrtDCI, (emlrtConstCTX)sp);
          }
          if ((static_cast<int32_T>(d) - 1 < 0) ||
              (static_cast<int32_T>(d) - 1 > v.size(1) - 1)) {
            emlrtDynamicBoundsCheckR2012b(static_cast<int32_T>(d) - 1, 0,
                                          v.size(1) - 1, &bc_emlrtBCI,
                                          (emlrtConstCTX)sp);
          }
          if (b_i > Xup.size(1) - 1) {
            emlrtDynamicBoundsCheckR2012b(b_i, 0, Xup.size(1) - 1, &cc_emlrtBCI,
                                          (emlrtConstCTX)sp);
          }
          i1 = dvdx[static_cast<int32_T>(parent[b_i]) - 1].f1.size(1);
          if (k + 1 > i1) {
            emlrtDynamicBoundsCheckR2012b(k + 1, 1, i1, &e_emlrtBCI,
                                          (emlrtConstCTX)sp);
          }
          d = parent[b_i];
          for (i1 = 0; i1 < 6; i1++) {
            b_S = 0.0;
            d1 = 0.0;
            for (i2 = 0; i2 < 6; i2++) {
              i4 = i1 + 6 * i2;
              b_S += dXupdq[b_i].f1[i4] * v[static_cast<int32_T>(d) - 1].f1[i2];
              d1 += Xup[b_i].f1[i4] *
                    dvdx[static_cast<int32_T>(d) - 1].f1[i2 + 6 * k];
            }
            b_Xup[i1] = d1;
            b_dXupdq[i1] = b_S;
          }
          if (b_i > dvdx.size(1) - 1) {
            emlrtDynamicBoundsCheckR2012b(b_i, 0, dvdx.size(1) - 1,
                                          &yb_emlrtBCI, (emlrtConstCTX)sp);
          }
          i1 = dvdx[b_i].f1.size(1);
          if (static_cast<int32_T>(static_cast<uint32_T>(k) + 1U) > i1) {
            emlrtDynamicBoundsCheckR2012b(
                static_cast<int32_T>(static_cast<uint32_T>(k) + 1U), 1, i1,
                &f_emlrtBCI, (emlrtConstCTX)sp);
          }
          for (i1 = 0; i1 < 6; i1++) {
            if (b_i > dvdx.size(1) - 1) {
              emlrtDynamicBoundsCheckR2012b(b_i, 0, dvdx.size(1) - 1,
                                            &oe_emlrtBCI, (emlrtConstCTX)sp);
            }
            dvdx[b_i].f1[i1 + 6 * k] = b_dXupdq[i1] + b_Xup[i1];
          }
          if (b_i + 1 > parent.size(1)) {
            emlrtDynamicBoundsCheckR2012b(b_i + 1, 1, parent.size(1),
                                          &pe_emlrtBCI, (emlrtConstCTX)sp);
          }
          d = parent[b_i];
          if (d != static_cast<int32_T>(muDoubleScalarFloor(d))) {
            emlrtIntegerCheckR2012b(d, &d_emlrtDCI, (emlrtConstCTX)sp);
          }
          if ((static_cast<int32_T>(d) - 1 < 0) ||
              (static_cast<int32_T>(d) - 1 > dvdx.size(1) - 1)) {
            emlrtDynamicBoundsCheckR2012b(static_cast<int32_T>(d) - 1, 0,
                                          dvdx.size(1) - 1, &gc_emlrtBCI,
                                          (emlrtConstCTX)sp);
          }
          if (b_i > Xup.size(1) - 1) {
            emlrtDynamicBoundsCheckR2012b(b_i, 0, Xup.size(1) - 1, &kc_emlrtBCI,
                                          (emlrtConstCTX)sp);
          }
          i1 = dvdx[static_cast<int32_T>(parent[b_i]) - 1].f1.size(1);
          b_loop_ub_tmp = (k + static_cast<int32_T>(N)) + 1;
          if ((b_loop_ub_tmp < 1) || (b_loop_ub_tmp > i1)) {
            emlrtDynamicBoundsCheckR2012b(b_loop_ub_tmp, 1, i1, &g_emlrtBCI,
                                          (emlrtConstCTX)sp);
          }
          for (i1 = 0; i1 < 6; i1++) {
            vJ[i1] = dvdx[static_cast<int32_T>(parent[b_i]) - 1]
                         .f1[i1 + 6 * (b_loop_ub_tmp - 1)];
          }
          if (b_i + 1 > S.size(1)) {
            emlrtDynamicBoundsCheckR2012b(b_i + 1, 1, S.size(1), &h_emlrtBCI,
                                          (emlrtConstCTX)sp);
          }
          if (b_i > dvdx.size(1) - 1) {
            emlrtDynamicBoundsCheckR2012b(b_i, 0, dvdx.size(1) - 1,
                                          &jc_emlrtBCI, (emlrtConstCTX)sp);
          }
          i1 = dvdx[b_i].f1.size(1);
          b_loop_ub_tmp = (k + static_cast<int32_T>(N)) + 1;
          if ((b_loop_ub_tmp < 1) || (b_loop_ub_tmp > i1)) {
            emlrtDynamicBoundsCheckR2012b(b_loop_ub_tmp, 1, i1, &i_emlrtBCI,
                                          (emlrtConstCTX)sp);
          }
          for (i1 = 0; i1 < 6; i1++) {
            d = 0.0;
            for (i2 = 0; i2 < 6; i2++) {
              d += Xup[b_i].f1[i1 + 6 * i2] * vJ[i2];
            }
            if (b_i > dvdx.size(1) - 1) {
              emlrtDynamicBoundsCheckR2012b(b_i, 0, dvdx.size(1) - 1,
                                            &ve_emlrtBCI, (emlrtConstCTX)sp);
            }
            dvdx[b_i].f1[i1 + 6 * (b_loop_ub_tmp - 1)] = d + S[i1 + 6 * b_i];
          }
        } else {
          if (b_i + 1 > parent.size(1)) {
            emlrtDynamicBoundsCheckR2012b(b_i + 1, 1, parent.size(1),
                                          &ie_emlrtBCI, (emlrtConstCTX)sp);
          }
          d = parent[b_i];
          if (d != static_cast<int32_T>(muDoubleScalarFloor(d))) {
            emlrtIntegerCheckR2012b(d, &e_emlrtDCI, (emlrtConstCTX)sp);
          }
          if ((static_cast<int32_T>(d) - 1 < 0) ||
              (static_cast<int32_T>(d) - 1 > dvdx.size(1) - 1)) {
            emlrtDynamicBoundsCheckR2012b(static_cast<int32_T>(d) - 1, 0,
                                          dvdx.size(1) - 1, &tb_emlrtBCI,
                                          (emlrtConstCTX)sp);
          }
          if (b_i > Xup.size(1) - 1) {
            emlrtDynamicBoundsCheckR2012b(b_i, 0, Xup.size(1) - 1, &xb_emlrtBCI,
                                          (emlrtConstCTX)sp);
          }
          i1 = dvdx[static_cast<int32_T>(parent[b_i]) - 1].f1.size(1);
          if (k + 1 > i1) {
            emlrtDynamicBoundsCheckR2012b(k + 1, 1, i1, &j_emlrtBCI,
                                          (emlrtConstCTX)sp);
          }
          if (b_i > dvdx.size(1) - 1) {
            emlrtDynamicBoundsCheckR2012b(b_i, 0, dvdx.size(1) - 1,
                                          &xc_emlrtBCI, (emlrtConstCTX)sp);
          }
          i1 = dvdx[b_i].f1.size(1);
          if (static_cast<int32_T>(static_cast<uint32_T>(k) + 1U) > i1) {
            emlrtDynamicBoundsCheckR2012b(
                static_cast<int32_T>(static_cast<uint32_T>(k) + 1U), 1, i1,
                &wc_emlrtBCI, (emlrtConstCTX)sp);
          }
          for (i1 = 0; i1 < 6; i1++) {
            d = 0.0;
            for (i2 = 0; i2 < 6; i2++) {
              d += Xup[b_i].f1[i1 + 6 * i2] *
                   dvdx[static_cast<int32_T>(parent[b_i]) - 1].f1[i2 + 6 * k];
            }
            b_Xup[i1] = d;
          }
          for (i1 = 0; i1 < 6; i1++) {
            if (b_i > dvdx.size(1) - 1) {
              emlrtDynamicBoundsCheckR2012b(b_i, 0, dvdx.size(1) - 1,
                                            &me_emlrtBCI, (emlrtConstCTX)sp);
            }
            dvdx[b_i].f1[i1 + 6 * k] = b_Xup[i1];
          }
          if (b_i + 1 > parent.size(1)) {
            emlrtDynamicBoundsCheckR2012b(b_i + 1, 1, parent.size(1),
                                          &ne_emlrtBCI, (emlrtConstCTX)sp);
          }
          d = parent[b_i];
          if (d != static_cast<int32_T>(muDoubleScalarFloor(d))) {
            emlrtIntegerCheckR2012b(d, &f_emlrtDCI, (emlrtConstCTX)sp);
          }
          if ((static_cast<int32_T>(d) - 1 < 0) ||
              (static_cast<int32_T>(d) - 1 > dvdx.size(1) - 1)) {
            emlrtDynamicBoundsCheckR2012b(static_cast<int32_T>(d) - 1, 0,
                                          dvdx.size(1) - 1, &fc_emlrtBCI,
                                          (emlrtConstCTX)sp);
          }
          if (b_i > Xup.size(1) - 1) {
            emlrtDynamicBoundsCheckR2012b(b_i, 0, Xup.size(1) - 1, &ic_emlrtBCI,
                                          (emlrtConstCTX)sp);
          }
          i1 = dvdx[static_cast<int32_T>(parent[b_i]) - 1].f1.size(1);
          b_loop_ub_tmp = (k + static_cast<int32_T>(N)) + 1;
          if ((b_loop_ub_tmp < 1) || (b_loop_ub_tmp > i1)) {
            emlrtDynamicBoundsCheckR2012b(b_loop_ub_tmp, 1, i1, &k_emlrtBCI,
                                          (emlrtConstCTX)sp);
          }
          for (i1 = 0; i1 < 6; i1++) {
            vJ[i1] = dvdx[static_cast<int32_T>(parent[b_i]) - 1]
                         .f1[i1 + 6 * (b_loop_ub_tmp - 1)];
          }
          if (b_i > dvdx.size(1) - 1) {
            emlrtDynamicBoundsCheckR2012b(b_i, 0, dvdx.size(1) - 1,
                                          &bd_emlrtBCI, (emlrtConstCTX)sp);
          }
          i1 = dvdx[b_i].f1.size(1);
          if (b_loop_ub_tmp > i1) {
            emlrtDynamicBoundsCheckR2012b(b_loop_ub_tmp, 1, i1, &ad_emlrtBCI,
                                          (emlrtConstCTX)sp);
          }
          for (i1 = 0; i1 < 6; i1++) {
            if (b_i > dvdx.size(1) - 1) {
              emlrtDynamicBoundsCheckR2012b(b_i, 0, dvdx.size(1) - 1,
                                            &re_emlrtBCI, (emlrtConstCTX)sp);
            }
            dvdx[b_i].f1[i1 + 6 * (b_loop_ub_tmp - 1)] = 0.0;
            for (i2 = 0; i2 < 6; i2++) {
              if (b_i > dvdx.size(1) - 1) {
                emlrtDynamicBoundsCheckR2012b(b_i, 0, dvdx.size(1) - 1,
                                              &re_emlrtBCI, (emlrtConstCTX)sp);
              }
              dvdx[b_i].f1[i1 + 6 * (b_loop_ub_tmp - 1)] =
                  dvdx[b_i].f1[i1 + 6 * (b_loop_ub_tmp - 1)] +
                  Xup[b_i].f1[i1 + 6 * i2] * vJ[i2];
            }
          }
        }
        if (*emlrtBreakCheckR2012bFlagVar != 0) {
          emlrtBreakCheckR2012b((emlrtConstCTX)sp);
        }
      }
    }
    if (*emlrtBreakCheckR2012bFlagVar != 0) {
      emlrtBreakCheckR2012b((emlrtConstCTX)sp);
    }
  }
  IC.set_size(&r_emlrtRTEI, sp, 1, b_I.size(1));
  b_loop_ub_tmp = b_I.size(1);
  for (i1 = 0; i1 < b_loop_ub_tmp; i1++) {
    IC[i1] = b_I[i1];
  }
  //  composite inertia calculation
  dICdq.set_size(&n_emlrtRTEI, sp, 1, static_cast<int32_T>(N));
  for (i1 = 0; i1 < unnamed_idx_1_tmp; i1++) {
    if (i1 > dICdq.size(1) - 1) {
      emlrtDynamicBoundsCheckR2012b(i1, 0, dICdq.size(1) - 1, &od_emlrtBCI,
                                    (emlrtConstCTX)sp);
    }
    dICdq[dICdq.size(0) * i1].f1.set_size(&n_emlrtRTEI, sp, 6,
                                          dICdq[dICdq.size(0) * i1].f1.size(1),
                                          dICdq[dICdq.size(0) * i1].f1.size(2));
    if (i1 > dICdq.size(1) - 1) {
      emlrtDynamicBoundsCheckR2012b(i1, 0, dICdq.size(1) - 1, &od_emlrtBCI,
                                    (emlrtConstCTX)sp);
    }
    dICdq[dICdq.size(0) * i1].f1.set_size(
        &n_emlrtRTEI, sp, dICdq[dICdq.size(0) * i1].f1.size(0), 6,
        dICdq[dICdq.size(0) * i1].f1.size(2));
    if (i1 > dICdq.size(1) - 1) {
      emlrtDynamicBoundsCheckR2012b(i1, 0, dICdq.size(1) - 1, &od_emlrtBCI,
                                    (emlrtConstCTX)sp);
    }
    dICdq[dICdq.size(0) * i1].f1.set_size(
        &n_emlrtRTEI, sp, dICdq[dICdq.size(0) * i1].f1.size(0),
        dICdq[dICdq.size(0) * i1].f1.size(1), 0);
    if (*emlrtBreakCheckR2012bFlagVar != 0) {
      emlrtBreakCheckR2012b((emlrtConstCTX)sp);
    }
  }
  i1 = static_cast<int32_T>(N);
  emlrtForLoopVectorCheckR2021a(N, -1.0, 1.0, mxDOUBLE_CLASS,
                                static_cast<int32_T>(N), &d_emlrtRTEI,
                                (emlrtConstCTX)sp);
  dICdq.set_size(&o_emlrtRTEI, sp, 1, static_cast<int32_T>(N));
  for (int32_T b_i{0}; b_i < i1; b_i++) {
    if (static_cast<int32_T>(N) != i) {
      emlrtIntegerCheckR2012b(N, &s_emlrtDCI, (emlrtConstCTX)sp);
    }
    i2 = static_cast<int32_T>(N) - b_i;
    if ((i2 - 1 < 0) || (i2 - 1 > dICdq.size(1) - 1)) {
      emlrtDynamicBoundsCheckR2012b(i2 - 1, 0, dICdq.size(1) - 1, &gd_emlrtBCI,
                                    (emlrtConstCTX)sp);
    }
    dICdq[dICdq.size(0) * (i2 - 1)].f1.set_size(
        &s_emlrtRTEI, sp, 6, dICdq[dICdq.size(0) * (i2 - 1)].f1.size(1),
        dICdq[dICdq.size(0) * (i2 - 1)].f1.size(2));
    if ((i2 - 1 < 0) || (i2 - 1 > dICdq.size(1) - 1)) {
      emlrtDynamicBoundsCheckR2012b(i2 - 1, 0, dICdq.size(1) - 1, &gd_emlrtBCI,
                                    (emlrtConstCTX)sp);
    }
    dICdq[dICdq.size(0) * (i2 - 1)].f1.set_size(
        &s_emlrtRTEI, sp, dICdq[dICdq.size(0) * (i2 - 1)].f1.size(0), 6,
        dICdq[dICdq.size(0) * (i2 - 1)].f1.size(2));
    if ((i2 - 1 < 0) || (i2 - 1 > dICdq.size(1) - 1)) {
      emlrtDynamicBoundsCheckR2012b(i2 - 1, 0, dICdq.size(1) - 1, &gd_emlrtBCI,
                                    (emlrtConstCTX)sp);
    }
    dICdq[dICdq.size(0) * (i2 - 1)].f1.set_size(
        &s_emlrtRTEI, sp, dICdq[dICdq.size(0) * (i2 - 1)].f1.size(0),
        dICdq[dICdq.size(0) * (i2 - 1)].f1.size(1), static_cast<int32_T>(N));
    if ((i2 - 1 < 0) || (i2 - 1 > dICdq.size(1) - 1)) {
      emlrtDynamicBoundsCheckR2012b(i2 - 1, 0, dICdq.size(1) - 1, &gd_emlrtBCI,
                                    (emlrtConstCTX)sp);
    }
    if ((i2 - 1 < 0) || (i2 - 1 > dICdq.size(1) - 1)) {
      emlrtDynamicBoundsCheckR2012b(i2 - 1, 0, dICdq.size(1) - 1, &gd_emlrtBCI,
                                    (emlrtConstCTX)sp);
    }
    if ((i2 - 1 < 0) || (i2 - 1 > dICdq.size(1) - 1)) {
      emlrtDynamicBoundsCheckR2012b(i2 - 1, 0, dICdq.size(1) - 1, &gd_emlrtBCI,
                                    (emlrtConstCTX)sp);
    }
    b_loop_ub_tmp = 36 * static_cast<int32_T>(N);
    for (i4 = 0; i4 < b_loop_ub_tmp; i4++) {
      if ((i2 - 1 < 0) || (i2 - 1 > dICdq.size(1) - 1)) {
        emlrtDynamicBoundsCheckR2012b(i2 - 1, 0, dICdq.size(1) - 1,
                                      &ae_emlrtBCI, (emlrtConstCTX)sp);
      }
      dICdq[i2 - 1].f1[i4] = 0.0;
    }
    if (*emlrtBreakCheckR2012bFlagVar != 0) {
      emlrtBreakCheckR2012b((emlrtConstCTX)sp);
    }
  }
  emlrtForLoopVectorCheckR2021a(N, -1.0, 1.0, mxDOUBLE_CLASS,
                                static_cast<int32_T>(N), &e_emlrtRTEI,
                                (emlrtConstCTX)sp);
  for (int32_T b_i{0}; b_i < i1; b_i++) {
    k = static_cast<int32_T>(N) - b_i;
    if ((k < 1) || (k > parent.size(1))) {
      emlrtDynamicBoundsCheckR2012b(k, 1, parent.size(1), &rd_emlrtBCI,
                                    (emlrtConstCTX)sp);
    }
    d = parent[k - 1];
    if (d != 0.0) {
      if ((k - 1 < 0) || (k - 1 > Xup.size(1) - 1)) {
        emlrtDynamicBoundsCheckR2012b(k - 1, 0, Xup.size(1) - 1, &fb_emlrtBCI,
                                      (emlrtConstCTX)sp);
      }
      if ((k - 1 < 0) || (k - 1 > IC.size(1) - 1)) {
        emlrtDynamicBoundsCheckR2012b(k - 1, 0, IC.size(1) - 1, &hb_emlrtBCI,
                                      (emlrtConstCTX)sp);
      }
      if ((k - 1 < 0) || (k - 1 > Xup.size(1) - 1)) {
        emlrtDynamicBoundsCheckR2012b(k - 1, 0, Xup.size(1) - 1, &ib_emlrtBCI,
                                      (emlrtConstCTX)sp);
      }
      for (i2 = 0; i2 < 6; i2++) {
        for (i4 = 0; i4 < 6; i4++) {
          b_S = 0.0;
          for (b_loop_ub_tmp = 0; b_loop_ub_tmp < 6; b_loop_ub_tmp++) {
            b_S += Xup[k - 1].f1[b_loop_ub_tmp + 6 * i2] *
                   IC[k - 1].f1[b_loop_ub_tmp + 6 * i4];
          }
          ddXJddq[i2 + 6 * i4] = b_S;
        }
      }
      for (i2 = 0; i2 < 6; i2++) {
        for (i4 = 0; i4 < 6; i4++) {
          b_S = 0.0;
          for (b_loop_ub_tmp = 0; b_loop_ub_tmp < 6; b_loop_ub_tmp++) {
            b_S += ddXJddq[i2 + 6 * b_loop_ub_tmp] *
                   Xup[k - 1].f1[b_loop_ub_tmp + 6 * i4];
          }
          if ((k < 1) || (k > parent.size(1))) {
            emlrtDynamicBoundsCheckR2012b(k, 1, parent.size(1), &vd_emlrtBCI,
                                          (emlrtConstCTX)sp);
          }
          if (d != static_cast<int32_T>(muDoubleScalarFloor(d))) {
            emlrtIntegerCheckR2012b(d, &v_emlrtDCI, (emlrtConstCTX)sp);
          }
          if ((static_cast<int32_T>(d) - 1 < 0) ||
              (static_cast<int32_T>(d) - 1 > IC.size(1) - 1)) {
            emlrtDynamicBoundsCheckR2012b(static_cast<int32_T>(d) - 1, 0,
                                          IC.size(1) - 1, &ud_emlrtBCI,
                                          (emlrtConstCTX)sp);
          }
          b_loop_ub_tmp = i2 + 6 * i4;
          XJ[b_loop_ub_tmp] =
              IC[static_cast<int32_T>(d) - 1].f1[b_loop_ub_tmp] + b_S;
        }
      }
      for (i2 = 0; i2 < 36; i2++) {
        if ((k < 1) || (k > parent.size(1))) {
          emlrtDynamicBoundsCheckR2012b(k, 1, parent.size(1), &yd_emlrtBCI,
                                        (emlrtConstCTX)sp);
        }
        if (d != static_cast<int32_T>(muDoubleScalarFloor(d))) {
          emlrtIntegerCheckR2012b(d, &w_emlrtDCI, (emlrtConstCTX)sp);
        }
        if ((static_cast<int32_T>(d) - 1 < 0) ||
            (static_cast<int32_T>(d) - 1 > IC.size(1) - 1)) {
          emlrtDynamicBoundsCheckR2012b(static_cast<int32_T>(d) - 1, 0,
                                        IC.size(1) - 1, &xd_emlrtBCI,
                                        (emlrtConstCTX)sp);
        }
        IC[static_cast<int32_T>(d) - 1].f1[i2] = XJ[i2];
      }
      emlrtForLoopVectorCheckR2021a(N, -1.0, 1.0, mxDOUBLE_CLASS,
                                    static_cast<int32_T>(N), &f_emlrtRTEI,
                                    (emlrtConstCTX)sp);
      for (int32_T j{0}; j < i1; j++) {
        b_j = N - static_cast<real_T>(j);
        i2 = static_cast<int32_T>(b_j);
        if (k == i2) {
          int32_T i5;
          if ((k < 1) || (k > parent.size(1))) {
            emlrtDynamicBoundsCheckR2012b(k, 1, parent.size(1), &ge_emlrtBCI,
                                          (emlrtConstCTX)sp);
          }
          if (d != static_cast<int32_T>(muDoubleScalarFloor(d))) {
            emlrtIntegerCheckR2012b(d, &g_emlrtDCI, (emlrtConstCTX)sp);
          }
          if ((static_cast<int32_T>(d) - 1 < 0) ||
              (static_cast<int32_T>(d) - 1 > dICdq.size(1) - 1)) {
            emlrtDynamicBoundsCheckR2012b(static_cast<int32_T>(d) - 1, 0,
                                          dICdq.size(1) - 1, &pb_emlrtBCI,
                                          (emlrtConstCTX)sp);
          }
          if ((k - 1 < 0) || (k - 1 > dXupdq.size(1) - 1)) {
            emlrtDynamicBoundsCheckR2012b(k - 1, 0, dXupdq.size(1) - 1,
                                          &rb_emlrtBCI, (emlrtConstCTX)sp);
          }
          if ((k - 1 < 0) || (k - 1 > dICdq.size(1) - 1)) {
            emlrtDynamicBoundsCheckR2012b(k - 1, 0, dICdq.size(1) - 1,
                                          &vb_emlrtBCI, (emlrtConstCTX)sp);
          }
          if ((k - 1 < 0) || (k - 1 > Xup.size(1) - 1)) {
            emlrtDynamicBoundsCheckR2012b(k - 1, 0, Xup.size(1) - 1,
                                          &wb_emlrtBCI, (emlrtConstCTX)sp);
          }
          if ((k - 1 < 0) || (k - 1 > Xup.size(1) - 1)) {
            emlrtDynamicBoundsCheckR2012b(k - 1, 0, Xup.size(1) - 1,
                                          &hc_emlrtBCI, (emlrtConstCTX)sp);
          }
          if ((k < 1) || (k > parent.size(1))) {
            emlrtDynamicBoundsCheckR2012b(k, 1, parent.size(1), &ke_emlrtBCI,
                                          (emlrtConstCTX)sp);
          }
          if (d != static_cast<int32_T>(muDoubleScalarFloor(d))) {
            emlrtIntegerCheckR2012b(d, &h_emlrtDCI, (emlrtConstCTX)sp);
          }
          if ((k - 1 < 0) || (k - 1 > IC.size(1) - 1)) {
            emlrtDynamicBoundsCheckR2012b(k - 1, 0, IC.size(1) - 1,
                                          &nc_emlrtBCI, (emlrtConstCTX)sp);
          }
          if ((k - 1 < 0) || (k - 1 > Xup.size(1) - 1)) {
            emlrtDynamicBoundsCheckR2012b(k - 1, 0, Xup.size(1) - 1,
                                          &oc_emlrtBCI, (emlrtConstCTX)sp);
          }
          i2 = dICdq[k - 1].f1.size(2);
          if ((b_j < 1.0) || (static_cast<int32_T>(b_j) > i2)) {
            emlrtDynamicBoundsCheckR2012b(static_cast<int32_T>(b_j), 1, i2,
                                          &m_emlrtBCI, (emlrtConstCTX)sp);
          }
          if ((k - 1 < 0) || (k - 1 > Xup.size(1) - 1)) {
            emlrtDynamicBoundsCheckR2012b(k - 1, 0, Xup.size(1) - 1,
                                          &pc_emlrtBCI, (emlrtConstCTX)sp);
          }
          if ((k - 1 < 0) || (k - 1 > IC.size(1) - 1)) {
            emlrtDynamicBoundsCheckR2012b(k - 1, 0, IC.size(1) - 1,
                                          &qc_emlrtBCI, (emlrtConstCTX)sp);
          }
          if ((k - 1 < 0) || (k - 1 > dXupdq.size(1) - 1)) {
            emlrtDynamicBoundsCheckR2012b(k - 1, 0, dXupdq.size(1) - 1,
                                          &rc_emlrtBCI, (emlrtConstCTX)sp);
          }
          i2 = dICdq[static_cast<int32_T>(parent[k - 1]) - 1].f1.size(2);
          if ((b_j < 1.0) || (static_cast<int32_T>(b_j) > i2)) {
            emlrtDynamicBoundsCheckR2012b(static_cast<int32_T>(b_j), 1, i2,
                                          &l_emlrtBCI, (emlrtConstCTX)sp);
          }
          for (i2 = 0; i2 < 6; i2++) {
            for (i4 = 0; i4 < 6; i4++) {
              b_S = 0.0;
              d1 = 0.0;
              for (b_loop_ub_tmp = 0; b_loop_ub_tmp < 6; b_loop_ub_tmp++) {
                i5 = b_loop_ub_tmp + 6 * i2;
                b_S +=
                    dXupdq[k - 1].f1[i5] * IC[k - 1].f1[b_loop_ub_tmp + 6 * i4];
                d1 += Xup[k - 1].f1[i5] *
                      dICdq[k - 1].f1[(b_loop_ub_tmp + 6 * i4) +
                                      36 * (static_cast<int32_T>(b_j) - 1)];
              }
              b_loop_ub_tmp = i2 + 6 * i4;
              ddXJddq[b_loop_ub_tmp] = d1;
              XJ[b_loop_ub_tmp] = b_S;
            }
            for (i4 = 0; i4 < 6; i4++) {
              b_S = 0.0;
              for (b_loop_ub_tmp = 0; b_loop_ub_tmp < 6; b_loop_ub_tmp++) {
                b_S += XJ[i2 + 6 * b_loop_ub_tmp] *
                       Xup[k - 1].f1[b_loop_ub_tmp + 6 * i4];
              }
              dXJdq[i2 + 6 * i4] =
                  dICdq[static_cast<int32_T>(parent[k - 1]) - 1]
                      .f1[(i2 + 6 * i4) +
                          36 * (static_cast<int32_T>(b_j) - 1)] +
                  b_S;
            }
            for (i4 = 0; i4 < 6; i4++) {
              b_S = 0.0;
              for (b_loop_ub_tmp = 0; b_loop_ub_tmp < 6; b_loop_ub_tmp++) {
                b_S += ddXJddq[i2 + 6 * b_loop_ub_tmp] *
                       Xup[k - 1].f1[b_loop_ub_tmp + 6 * i4];
              }
              XJ[i2 + 6 * i4] = b_S;
            }
            for (i4 = 0; i4 < 6; i4++) {
              b_S = 0.0;
              for (b_loop_ub_tmp = 0; b_loop_ub_tmp < 6; b_loop_ub_tmp++) {
                b_S += Xup[k - 1].f1[b_loop_ub_tmp + 6 * i2] *
                       IC[k - 1].f1[b_loop_ub_tmp + 6 * i4];
              }
              ddXJddq[i2 + 6 * i4] = b_S;
            }
          }
          i2 = static_cast<int32_T>(parent[k - 1]) - 1;
          if ((i2 < 0) || (i2 > dICdq.size(1) - 1)) {
            emlrtDynamicBoundsCheckR2012b(i2, 0, dICdq.size(1) - 1,
                                          &mc_emlrtBCI, (emlrtConstCTX)sp);
          }
          i2 = dICdq[static_cast<int32_T>(parent[k - 1]) - 1].f1.size(2);
          if ((b_j < 1.0) || (static_cast<int32_T>(b_j) > i2)) {
            emlrtDynamicBoundsCheckR2012b(static_cast<int32_T>(b_j), 1, i2,
                                          &n_emlrtBCI, (emlrtConstCTX)sp);
          }
          i2 = static_cast<int32_T>(parent[k - 1]) - 1;
          for (i4 = 0; i4 < 6; i4++) {
            for (b_loop_ub_tmp = 0; b_loop_ub_tmp < 6; b_loop_ub_tmp++) {
              b_S = 0.0;
              for (i5 = 0; i5 < 6; i5++) {
                b_S += ddXJddq[i4 + 6 * i5] *
                       dXupdq[k - 1].f1[i5 + 6 * b_loop_ub_tmp];
              }
              if ((i2 < 0) || (i2 > dICdq.size(1) - 1)) {
                emlrtDynamicBoundsCheckR2012b(i2, 0, dICdq.size(1) - 1,
                                              &we_emlrtBCI, (emlrtConstCTX)sp);
              }
              i5 = i4 + 6 * b_loop_ub_tmp;
              dICdq[i2].f1[(i4 + 6 * b_loop_ub_tmp) +
                           36 * (static_cast<int32_T>(b_j) - 1)] =
                  (dXJdq[i5] + XJ[i5]) + b_S;
            }
          }
        } else {
          if ((k < 1) || (k > parent.size(1))) {
            emlrtDynamicBoundsCheckR2012b(k, 1, parent.size(1), &fe_emlrtBCI,
                                          (emlrtConstCTX)sp);
          }
          if (d != static_cast<int32_T>(muDoubleScalarFloor(d))) {
            emlrtIntegerCheckR2012b(d, &i_emlrtDCI, (emlrtConstCTX)sp);
          }
          if ((static_cast<int32_T>(d) - 1 < 0) ||
              (static_cast<int32_T>(d) - 1 > dICdq.size(1) - 1)) {
            emlrtDynamicBoundsCheckR2012b(static_cast<int32_T>(d) - 1, 0,
                                          dICdq.size(1) - 1, &ob_emlrtBCI,
                                          (emlrtConstCTX)sp);
          }
          if ((k - 1 < 0) || (k - 1 > dICdq.size(1) - 1)) {
            emlrtDynamicBoundsCheckR2012b(k - 1, 0, dICdq.size(1) - 1,
                                          &qb_emlrtBCI, (emlrtConstCTX)sp);
          }
          if ((k - 1 < 0) || (k - 1 > Xup.size(1) - 1)) {
            emlrtDynamicBoundsCheckR2012b(k - 1, 0, Xup.size(1) - 1,
                                          &sb_emlrtBCI, (emlrtConstCTX)sp);
          }
          if ((k < 1) || (k > parent.size(1))) {
            emlrtDynamicBoundsCheckR2012b(k, 1, parent.size(1), &he_emlrtBCI,
                                          (emlrtConstCTX)sp);
          }
          if (d != static_cast<int32_T>(muDoubleScalarFloor(d))) {
            emlrtIntegerCheckR2012b(d, &j_emlrtDCI, (emlrtConstCTX)sp);
          }
          i4 = dICdq[k - 1].f1.size(2);
          if ((b_j < 1.0) || (i2 > i4)) {
            emlrtDynamicBoundsCheckR2012b(static_cast<int32_T>(b_j), 1, i4,
                                          &p_emlrtBCI, (emlrtConstCTX)sp);
          }
          if ((k - 1 < 0) || (k - 1 > Xup.size(1) - 1)) {
            emlrtDynamicBoundsCheckR2012b(k - 1, 0, Xup.size(1) - 1,
                                          &ec_emlrtBCI, (emlrtConstCTX)sp);
          }
          i4 = dICdq[static_cast<int32_T>(parent[k - 1]) - 1].f1.size(2);
          if ((b_j < 1.0) || (i2 > i4)) {
            emlrtDynamicBoundsCheckR2012b(static_cast<int32_T>(b_j), 1, i4,
                                          &o_emlrtBCI, (emlrtConstCTX)sp);
          }
          for (i2 = 0; i2 < 6; i2++) {
            for (i4 = 0; i4 < 6; i4++) {
              b_S = 0.0;
              for (b_loop_ub_tmp = 0; b_loop_ub_tmp < 6; b_loop_ub_tmp++) {
                b_S += Xup[k - 1].f1[b_loop_ub_tmp + 6 * i2] *
                       dICdq[k - 1].f1[(b_loop_ub_tmp + 6 * i4) +
                                       36 * (static_cast<int32_T>(b_j) - 1)];
              }
              ddXJddq[i2 + 6 * i4] = b_S;
            }
          }
          i2 = static_cast<int32_T>(parent[k - 1]) - 1;
          if ((i2 < 0) || (i2 > dICdq.size(1) - 1)) {
            emlrtDynamicBoundsCheckR2012b(i2, 0, dICdq.size(1) - 1,
                                          &dc_emlrtBCI, (emlrtConstCTX)sp);
          }
          i2 = dICdq[static_cast<int32_T>(parent[k - 1]) - 1].f1.size(2);
          if ((b_j < 1.0) || (static_cast<int32_T>(b_j) > i2)) {
            emlrtDynamicBoundsCheckR2012b(static_cast<int32_T>(b_j), 1, i2,
                                          &q_emlrtBCI, (emlrtConstCTX)sp);
          }
          for (i2 = 0; i2 < 6; i2++) {
            for (i4 = 0; i4 < 6; i4++) {
              b_S = 0.0;
              for (b_loop_ub_tmp = 0; b_loop_ub_tmp < 6; b_loop_ub_tmp++) {
                b_S += ddXJddq[i2 + 6 * b_loop_ub_tmp] *
                       Xup[k - 1].f1[b_loop_ub_tmp + 6 * i4];
              }
              dXJdq[i2 + 6 * i4] =
                  dICdq[static_cast<int32_T>(parent[k - 1]) - 1]
                      .f1[(i2 + 6 * i4) +
                          36 * (static_cast<int32_T>(b_j) - 1)] +
                  b_S;
            }
          }
          i2 = static_cast<int32_T>(parent[k - 1]) - 1;
          for (i4 = 0; i4 < 6; i4++) {
            for (b_loop_ub_tmp = 0; b_loop_ub_tmp < 6; b_loop_ub_tmp++) {
              if ((i2 < 0) || (i2 > dICdq.size(1) - 1)) {
                emlrtDynamicBoundsCheckR2012b(i2, 0, dICdq.size(1) - 1,
                                              &qe_emlrtBCI, (emlrtConstCTX)sp);
              }
              dICdq[i2].f1[(b_loop_ub_tmp + 6 * i4) +
                           36 * (static_cast<int32_T>(b_j) - 1)] =
                  dXJdq[b_loop_ub_tmp + 6 * i4];
            }
          }
        }
        if (*emlrtBreakCheckR2012bFlagVar != 0) {
          emlrtBreakCheckR2012b((emlrtConstCTX)sp);
        }
      }
    }
    if (*emlrtBreakCheckR2012bFlagVar != 0) {
      emlrtBreakCheckR2012b((emlrtConstCTX)sp);
    }
  }
  if (static_cast<int32_T>(N) != i) {
    emlrtIntegerCheckR2012b(N, &t_emlrtDCI, (emlrtConstCTX)sp);
  }
  H.set_size(&t_emlrtRTEI, sp, static_cast<int32_T>(N),
             static_cast<int32_T>(N));
  b_loop_ub_tmp = static_cast<int32_T>(N) * static_cast<int32_T>(N);
  for (i1 = 0; i1 < b_loop_ub_tmp; i1++) {
    H[i1] = 0.0;
  }
  if (static_cast<int32_T>(N) != i) {
    emlrtIntegerCheckR2012b(N, &u_emlrtDCI, (emlrtConstCTX)sp);
  }
  dHdq.set_size(&u_emlrtRTEI, sp, static_cast<int32_T>(N),
                static_cast<int32_T>(N), static_cast<int32_T>(N));
  b_loop_ub_tmp *= static_cast<int32_T>(N);
  for (i1 = 0; i1 < b_loop_ub_tmp; i1++) {
    dHdq[i1] = 0.0;
  }
  emlrtForLoopVectorCheckR2021a(1.0, 1.0, N, mxDOUBLE_CLASS,
                                static_cast<int32_T>(N), &g_emlrtRTEI,
                                (emlrtConstCTX)sp);
  for (int32_T b_i{0}; b_i < unnamed_idx_1_tmp; b_i++) {
    if (b_i > IC.size(1) - 1) {
      emlrtDynamicBoundsCheckR2012b(b_i, 0, IC.size(1) - 1, &nb_emlrtBCI,
                                    (emlrtConstCTX)sp);
    }
    if (b_i + 1 > S.size(1)) {
      emlrtDynamicBoundsCheckR2012b(b_i + 1, 1, S.size(1), &r_emlrtBCI,
                                    (emlrtConstCTX)sp);
    }
    for (i1 = 0; i1 < 6; i1++) {
      d = 0.0;
      for (i2 = 0; i2 < 6; i2++) {
        d += IC[b_i].f1[i1 + 6 * i2] * S[i2 + 6 * b_i];
      }
      vJ[i1] = d;
    }
    if (static_cast<int32_T>(N) != i) {
      emlrtIntegerCheckR2012b(N, &x_emlrtDCI, (emlrtConstCTX)sp);
    }
    dfhdq.set_size(&v_emlrtRTEI, sp, 6, static_cast<int32_T>(N));
    for (i1 = 0; i1 < loop_ub_tmp; i1++) {
      dfhdq[i1] = 0.0;
    }
    emlrtForLoopVectorCheckR2021a(1.0, 1.0, N, mxDOUBLE_CLASS,
                                  static_cast<int32_T>(N), &h_emlrtRTEI,
                                  (emlrtConstCTX)sp);
    for (k = 0; k < unnamed_idx_1_tmp; k++) {
      if (b_i > dICdq.size(1) - 1) {
        emlrtDynamicBoundsCheckR2012b(b_i, 0, dICdq.size(1) - 1, &lc_emlrtBCI,
                                      (emlrtConstCTX)sp);
      }
      i1 = dICdq[b_i].f1.size(2);
      if (k + 1 > i1) {
        emlrtDynamicBoundsCheckR2012b(k + 1, 1, i1, &s_emlrtBCI,
                                      (emlrtConstCTX)sp);
      }
      if (b_i + 1 > S.size(1)) {
        emlrtDynamicBoundsCheckR2012b(b_i + 1, 1, S.size(1), &t_emlrtBCI,
                                      (emlrtConstCTX)sp);
      }
      if (static_cast<int32_T>(static_cast<uint32_T>(k) + 1U) > dfhdq.size(1)) {
        emlrtDynamicBoundsCheckR2012b(
            static_cast<int32_T>(static_cast<uint32_T>(k) + 1U), 1,
            dfhdq.size(1), &yc_emlrtBCI, (emlrtConstCTX)sp);
      }
      for (i1 = 0; i1 < 6; i1++) {
        dfhdq[i1 + 6 * k] = 0.0;
        for (i2 = 0; i2 < 6; i2++) {
          dfhdq[i1 + 6 * k] =
              dfhdq[i1 + 6 * k] +
              dICdq[b_i].f1[(i1 + 6 * i2) + 36 * k] * S[i2 + 6 * b_i];
        }
      }
      if (*emlrtBreakCheckR2012bFlagVar != 0) {
        emlrtBreakCheckR2012b((emlrtConstCTX)sp);
      }
    }
    if (b_i + 1 > S.size(1)) {
      emlrtDynamicBoundsCheckR2012b(b_i + 1, 1, S.size(1), &u_emlrtBCI,
                                    (emlrtConstCTX)sp);
    }
    b_S = 0.0;
    for (i1 = 0; i1 < 6; i1++) {
      b_S += S[i1 + 6 * b_i] * vJ[i1];
    }
    if (b_i > transmissionInertia.size(1) - 1) {
      emlrtDynamicBoundsCheckR2012b(b_i, 0, transmissionInertia.size(1) - 1,
                                    &se_emlrtBCI, (emlrtConstCTX)sp);
    }
    if (b_i + 1 > H.size(0)) {
      emlrtDynamicBoundsCheckR2012b(b_i + 1, 1, H.size(0), &te_emlrtBCI,
                                    (emlrtConstCTX)sp);
    }
    if (b_i + 1 > H.size(1)) {
      emlrtDynamicBoundsCheckR2012b(b_i + 1, 1, H.size(1), &ue_emlrtBCI,
                                    (emlrtConstCTX)sp);
    }
    H[b_i + H.size(0) * b_i] = b_S + transmissionInertia[b_i];
    emlrtForLoopVectorCheckR2021a(1.0, 1.0, N, mxDOUBLE_CLASS,
                                  static_cast<int32_T>(N), &i_emlrtRTEI,
                                  (emlrtConstCTX)sp);
    for (k = 0; k < unnamed_idx_1_tmp; k++) {
      if (b_i + 1 > S.size(1)) {
        emlrtDynamicBoundsCheckR2012b(b_i + 1, 1, S.size(1), &v_emlrtBCI,
                                      (emlrtConstCTX)sp);
      }
      if (k + 1 > dfhdq.size(1)) {
        emlrtDynamicBoundsCheckR2012b(k + 1, 1, dfhdq.size(1), &w_emlrtBCI,
                                      (emlrtConstCTX)sp);
      }
      b_S = 0.0;
      for (i1 = 0; i1 < 6; i1++) {
        b_S += S[i1 + 6 * b_i] * dfhdq[i1 + 6 * k];
      }
      if (b_i + 1 > dHdq.size(0)) {
        emlrtDynamicBoundsCheckR2012b(b_i + 1, 1, dHdq.size(0), &ye_emlrtBCI,
                                      (emlrtConstCTX)sp);
      }
      if (b_i + 1 > dHdq.size(1)) {
        emlrtDynamicBoundsCheckR2012b(b_i + 1, 1, dHdq.size(1), &af_emlrtBCI,
                                      (emlrtConstCTX)sp);
      }
      if (static_cast<int32_T>(static_cast<uint32_T>(k) + 1U) > dHdq.size(2)) {
        emlrtDynamicBoundsCheckR2012b(
            static_cast<int32_T>(static_cast<uint32_T>(k) + 1U), 1,
            dHdq.size(2), &bf_emlrtBCI, (emlrtConstCTX)sp);
      }
      dHdq[(b_i + dHdq.size(0) * b_i) + dHdq.size(0) * dHdq.size(1) * k] = b_S;
      if (*emlrtBreakCheckR2012bFlagVar != 0) {
        emlrtBreakCheckR2012b((emlrtConstCTX)sp);
      }
    }
    b_j = static_cast<real_T>(b_i) + 1.0;
    int32_T exitg1;
    do {
      exitg1 = 0;
      if (*emlrtBreakCheckR2012bFlagVar != 0) {
        emlrtBreakCheckR2012b((emlrtConstCTX)sp);
      }
      if ((static_cast<int32_T>(b_j) < 1) ||
          (static_cast<int32_T>(b_j) > parent.size(1))) {
        emlrtDynamicBoundsCheckR2012b(static_cast<int32_T>(b_j), 1,
                                      parent.size(1), &xe_emlrtBCI,
                                      (emlrtConstCTX)sp);
      }
      d = parent[static_cast<int32_T>(b_j) - 1];
      if (d > 0.0) {
        emlrtForLoopVectorCheckR2021a(1.0, 1.0, N, mxDOUBLE_CLASS,
                                      static_cast<int32_T>(N), &j_emlrtRTEI,
                                      (emlrtConstCTX)sp);
        for (k = 0; k < unnamed_idx_1_tmp; k++) {
          if (static_cast<uint32_T>(k) + 1U == static_cast<uint32_T>(b_j)) {
            if ((static_cast<int32_T>(b_j) - 1 < 0) ||
                (static_cast<int32_T>(b_j) - 1 > dXupdq.size(1) - 1)) {
              emlrtDynamicBoundsCheckR2012b(static_cast<int32_T>(b_j) - 1, 0,
                                            dXupdq.size(1) - 1, &uc_emlrtBCI,
                                            (emlrtConstCTX)sp);
            }
            if ((static_cast<int32_T>(b_j) - 1 < 0) ||
                (static_cast<int32_T>(b_j) - 1 > Xup.size(1) - 1)) {
              emlrtDynamicBoundsCheckR2012b(static_cast<int32_T>(b_j) - 1, 0,
                                            Xup.size(1) - 1, &vc_emlrtBCI,
                                            (emlrtConstCTX)sp);
            }
            if (k + 1 > dfhdq.size(1)) {
              emlrtDynamicBoundsCheckR2012b(k + 1, 1, dfhdq.size(1),
                                            &x_emlrtBCI, (emlrtConstCTX)sp);
            }
            for (i1 = 0; i1 < 6; i1++) {
              b_S = 0.0;
              d1 = 0.0;
              for (i2 = 0; i2 < 6; i2++) {
                i4 = i2 + 6 * i1;
                b_S += dXupdq[static_cast<int32_T>(b_j) - 1].f1[i4] * vJ[i2];
                d1 += Xup[static_cast<int32_T>(b_j) - 1].f1[i4] *
                      dfhdq[i2 + 6 * k];
              }
              b_Xup[i1] = d1;
              b_dXupdq[i1] = b_S;
            }
            if (static_cast<int32_T>(static_cast<uint32_T>(k) + 1U) >
                dfhdq.size(1)) {
              emlrtDynamicBoundsCheckR2012b(
                  static_cast<int32_T>(static_cast<uint32_T>(k) + 1U), 1,
                  dfhdq.size(1), &y_emlrtBCI, (emlrtConstCTX)sp);
            }
            for (i1 = 0; i1 < 6; i1++) {
              dfhdq[i1 + 6 * k] = b_dXupdq[i1] + b_Xup[i1];
            }
          } else {
            if ((static_cast<int32_T>(b_j) - 1 < 0) ||
                (static_cast<int32_T>(b_j) - 1 > Xup.size(1) - 1)) {
              emlrtDynamicBoundsCheckR2012b(static_cast<int32_T>(b_j) - 1, 0,
                                            Xup.size(1) - 1, &tc_emlrtBCI,
                                            (emlrtConstCTX)sp);
            }
            if (k + 1 > dfhdq.size(1)) {
              emlrtDynamicBoundsCheckR2012b(k + 1, 1, dfhdq.size(1),
                                            &ab_emlrtBCI, (emlrtConstCTX)sp);
            }
            if (static_cast<int32_T>(static_cast<uint32_T>(k) + 1U) >
                dfhdq.size(1)) {
              emlrtDynamicBoundsCheckR2012b(
                  static_cast<int32_T>(static_cast<uint32_T>(k) + 1U), 1,
                  dfhdq.size(1), &cd_emlrtBCI, (emlrtConstCTX)sp);
            }
            for (i1 = 0; i1 < 6; i1++) {
              b_S = 0.0;
              for (i2 = 0; i2 < 6; i2++) {
                b_S += Xup[static_cast<int32_T>(b_j) - 1].f1[i2 + 6 * i1] *
                       dfhdq[i2 + 6 * k];
              }
              b_Xup[i1] = b_S;
            }
            for (i1 = 0; i1 < 6; i1++) {
              dfhdq[i1 + 6 * k] = b_Xup[i1];
            }
          }
          if (*emlrtBreakCheckR2012bFlagVar != 0) {
            emlrtBreakCheckR2012b((emlrtConstCTX)sp);
          }
        }
        if ((static_cast<int32_T>(b_j) - 1 < 0) ||
            (static_cast<int32_T>(b_j) - 1 > Xup.size(1) - 1)) {
          emlrtDynamicBoundsCheckR2012b(static_cast<int32_T>(b_j) - 1, 0,
                                        Xup.size(1) - 1, &sc_emlrtBCI,
                                        (emlrtConstCTX)sp);
        }
        for (i1 = 0; i1 < 6; i1++) {
          b_S = 0.0;
          for (i2 = 0; i2 < 6; i2++) {
            b_S += Xup[static_cast<int32_T>(b_j) - 1].f1[i2 + 6 * i1] * vJ[i2];
          }
          b_Xup[i1] = b_S;
        }
        for (i1 = 0; i1 < 6; i1++) {
          vJ[i1] = b_Xup[i1];
        }
        if ((static_cast<int32_T>(b_j) < 1) ||
            (static_cast<int32_T>(b_j) > parent.size(1))) {
          emlrtDynamicBoundsCheckR2012b(static_cast<int32_T>(b_j), 1,
                                        parent.size(1), &cf_emlrtBCI,
                                        (emlrtConstCTX)sp);
        }
        b_j = d;
        if (d != static_cast<int32_T>(muDoubleScalarFloor(d))) {
          emlrtIntegerCheckR2012b(d, &k_emlrtDCI, (emlrtConstCTX)sp);
        }
        if ((static_cast<int32_T>(d) < 1) ||
            (static_cast<int32_T>(d) > S.size(1))) {
          emlrtDynamicBoundsCheckR2012b(static_cast<int32_T>(d), 1, S.size(1),
                                        &bb_emlrtBCI, (emlrtConstCTX)sp);
        }
        b_S = 0.0;
        for (i1 = 0; i1 < 6; i1++) {
          b_S += S[i1 + 6 * (static_cast<int32_T>(d) - 1)] * vJ[i1];
        }
        if (b_i + 1 > H.size(0)) {
          emlrtDynamicBoundsCheckR2012b(b_i + 1, 1, H.size(0), &df_emlrtBCI,
                                        (emlrtConstCTX)sp);
        }
        if ((static_cast<int32_T>(d) < 1) ||
            (static_cast<int32_T>(d) > H.size(1))) {
          emlrtDynamicBoundsCheckR2012b(static_cast<int32_T>(d), 1, H.size(1),
                                        &ef_emlrtBCI, (emlrtConstCTX)sp);
        }
        H[b_i + H.size(0) * (static_cast<int32_T>(d) - 1)] = b_S;
        if (b_i + 1 > H.size(0)) {
          emlrtDynamicBoundsCheckR2012b(b_i + 1, 1, H.size(0), &ff_emlrtBCI,
                                        (emlrtConstCTX)sp);
        }
        if ((static_cast<int32_T>(d) < 1) ||
            (static_cast<int32_T>(d) > H.size(1))) {
          emlrtDynamicBoundsCheckR2012b(static_cast<int32_T>(d), 1, H.size(1),
                                        &gf_emlrtBCI, (emlrtConstCTX)sp);
        }
        if ((static_cast<int32_T>(d) < 1) ||
            (static_cast<int32_T>(d) > H.size(0))) {
          emlrtDynamicBoundsCheckR2012b(static_cast<int32_T>(d), 1, H.size(0),
                                        &hf_emlrtBCI, (emlrtConstCTX)sp);
        }
        if (b_i + 1 > H.size(1)) {
          emlrtDynamicBoundsCheckR2012b(b_i + 1, 1, H.size(1), &if_emlrtBCI,
                                        (emlrtConstCTX)sp);
        }
        H[(static_cast<int32_T>(d) + H.size(0) * b_i) - 1] =
            H[b_i + H.size(0) * (static_cast<int32_T>(d) - 1)];
        emlrtForLoopVectorCheckR2021a(1.0, 1.0, N, mxDOUBLE_CLASS,
                                      static_cast<int32_T>(N), &k_emlrtRTEI,
                                      (emlrtConstCTX)sp);
        for (k = 0; k < unnamed_idx_1_tmp; k++) {
          if ((static_cast<int32_T>(d) < 1) ||
              (static_cast<int32_T>(d) > S.size(1))) {
            emlrtDynamicBoundsCheckR2012b(static_cast<int32_T>(d), 1, S.size(1),
                                          &cb_emlrtBCI, (emlrtConstCTX)sp);
          }
          if (k + 1 > dfhdq.size(1)) {
            emlrtDynamicBoundsCheckR2012b(k + 1, 1, dfhdq.size(1), &db_emlrtBCI,
                                          (emlrtConstCTX)sp);
          }
          b_S = 0.0;
          for (i1 = 0; i1 < 6; i1++) {
            b_S +=
                S[i1 + 6 * (static_cast<int32_T>(d) - 1)] * dfhdq[i1 + 6 * k];
          }
          if (b_i + 1 > dHdq.size(0)) {
            emlrtDynamicBoundsCheckR2012b(b_i + 1, 1, dHdq.size(0),
                                          &jf_emlrtBCI, (emlrtConstCTX)sp);
          }
          if ((static_cast<int32_T>(d) < 1) ||
              (static_cast<int32_T>(d) > dHdq.size(1))) {
            emlrtDynamicBoundsCheckR2012b(static_cast<int32_T>(d), 1,
                                          dHdq.size(1), &kf_emlrtBCI,
                                          (emlrtConstCTX)sp);
          }
          if (static_cast<int32_T>(static_cast<uint32_T>(k) + 1U) >
              dHdq.size(2)) {
            emlrtDynamicBoundsCheckR2012b(
                static_cast<int32_T>(static_cast<uint32_T>(k) + 1U), 1,
                dHdq.size(2), &lf_emlrtBCI, (emlrtConstCTX)sp);
          }
          dHdq[(b_i + dHdq.size(0) * (static_cast<int32_T>(d) - 1)) +
               dHdq.size(0) * dHdq.size(1) * k] = b_S;
          if (b_i + 1 > dHdq.size(0)) {
            emlrtDynamicBoundsCheckR2012b(b_i + 1, 1, dHdq.size(0),
                                          &mf_emlrtBCI, (emlrtConstCTX)sp);
          }
          if ((static_cast<int32_T>(d) < 1) ||
              (static_cast<int32_T>(d) > dHdq.size(1))) {
            emlrtDynamicBoundsCheckR2012b(static_cast<int32_T>(d), 1,
                                          dHdq.size(1), &nf_emlrtBCI,
                                          (emlrtConstCTX)sp);
          }
          if (static_cast<int32_T>(static_cast<uint32_T>(k) + 1U) >
              dHdq.size(2)) {
            emlrtDynamicBoundsCheckR2012b(
                static_cast<int32_T>(static_cast<uint32_T>(k) + 1U), 1,
                dHdq.size(2), &of_emlrtBCI, (emlrtConstCTX)sp);
          }
          if ((static_cast<int32_T>(d) < 1) ||
              (static_cast<int32_T>(d) > dHdq.size(0))) {
            emlrtDynamicBoundsCheckR2012b(static_cast<int32_T>(d), 1,
                                          dHdq.size(0), &pf_emlrtBCI,
                                          (emlrtConstCTX)sp);
          }
          if (b_i + 1 > dHdq.size(1)) {
            emlrtDynamicBoundsCheckR2012b(b_i + 1, 1, dHdq.size(1),
                                          &qf_emlrtBCI, (emlrtConstCTX)sp);
          }
          if (static_cast<int32_T>(static_cast<uint32_T>(k) + 1U) >
              dHdq.size(2)) {
            emlrtDynamicBoundsCheckR2012b(
                static_cast<int32_T>(static_cast<uint32_T>(k) + 1U), 1,
                dHdq.size(2), &rf_emlrtBCI, (emlrtConstCTX)sp);
          }
          dHdq[((static_cast<int32_T>(d) + dHdq.size(0) * b_i) +
                dHdq.size(0) * dHdq.size(1) * k) -
               1] = dHdq[(b_i + dHdq.size(0) * (static_cast<int32_T>(d) - 1)) +
                         dHdq.size(0) * dHdq.size(1) * k];
          if (*emlrtBreakCheckR2012bFlagVar != 0) {
            emlrtBreakCheckR2012b((emlrtConstCTX)sp);
          }
        }
        if (*emlrtBreakCheckR2012bFlagVar != 0) {
          emlrtBreakCheckR2012b((emlrtConstCTX)sp);
        }
      } else {
        exitg1 = 1;
      }
    } while (exitg1 == 0);
  }
  emlrtHeapReferenceStackLeaveFcnR2012b((emlrtConstCTX)sp);
}

// End of code generation (getdHdq_crb_coder.cpp)
