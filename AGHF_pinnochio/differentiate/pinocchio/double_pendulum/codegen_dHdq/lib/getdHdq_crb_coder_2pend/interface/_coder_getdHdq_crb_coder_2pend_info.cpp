//
// Academic License - for use in teaching, academic research, and meeting
// course requirements at degree granting institutions only.  Not for
// government, commercial, or other organizational use.
//
// _coder_getdHdq_crb_coder_2pend_info.cpp
//
// Code generation for function 'getdHdq_crb_coder_2pend'
//

// Include files
#include "_coder_getdHdq_crb_coder_2pend_info.h"
#include "emlrt.h"
#include "tmwtypes.h"

// Function Declarations
static const mxArray *emlrtMexFcnResolvedFunctionsInfo();

// Function Definitions
static const mxArray *emlrtMexFcnResolvedFunctionsInfo()
{
  const mxArray *nameCaptureInfo;
  const char_T *data[9]{
      "789ced9bcb72da481885db19e7b29824dec4ab6cb2ccc6c236d8789518c4c536601b2363"
      "934a29426a5932ad0b42c2480f31b39ced2ce715669765f220798f18"
      "1a058baa2e5446b1ab55fd6f9abf0e705addf0a9eb14809583fa0a00e015c0f56d1f8f2f"
      "a7fdda747c02a235afaf4cc73fe7fab09e82d5c8eb42fdefe9285ba6",
      "0b472e6e4cc980bf5ea958866e4aa6dbf26d081c38b0d0102a1345d5116ce9063cbbdb34"
      "c69d51be23fd6ac6d2f871518372efcc3380a30d663344779bd97a10"
      "ae7735e67a6884f5589bd33f953e739a65400e9aa66eaa1ee27838e8b996cdd57559134f"
      "349ee39b3ca7e8aa0a1d68babae442ced64d4b9635dde214cbeb2228",
      "dad0543ce419dc157495aad21765a72bca96021d716bac6d18e1757d59f2ba9e13af0b2b"
      "8a782d4b480649f9adcef5333facc89ae48cc7d0efbf25fd4a44bfa8"
      "7eaf7d332417495d6eba461bc69d797f21cceb75cc79cf8fb3e7bf988cfffcf57ef2d57a"
      "28bf1f6f57d61fd22facc7f21b11de2feee76e9de0b736a7d7fd8cdc",
      "d2347bafbf13a08e50bcf475b5cacfe671b2c067d13c00a17fa8f74fdbf73729ce39963b"
      "f98825e5f78ce887157c6399f9fdbba4df47a25f548fb92f035bbadd"
      "12240eb7c287dc788516dfe768e5e9ffdf9d770fe91756da797a55db6c962d571d99155f"
      "708c46312f374b25c653da79ba906f2226ea63f1f4eb927e1da25f54",
      "5f665f42c84645bc7293cd02ecfcca788b2b2e6fd19996e3956c6f0fede6fddd323ca8ef"
      "9ce72b8cb7b4f376612e30052eadbcfd44f48beabf81b711e032de26"
      "e31756da795b6b356e9c9addf583a1de152a5e8d3f3eca16186f69e76d8cbcc00709faa5"
      "322ff0595ec0788a2b2e4fb3dba5cd5cf946da744f756174de340bbd",
      "61b9ca784a3b4f63e5053ecb0bee9917f82c2f48d62facb4f3b6d3e8a1ea20a835bcd670"
      "bfc85ff733daf9a8cc784b3b6fe3e5053eb5bc7decbcc0677941a27e"
      "61d1cadb3704bfb5397def4c403b9e79ad9ea063946db7b39e3f4080f19676dec6c80b02"
      "90a05f2af38280e5058ca7b8e29e5f0ff77787a523d5c89c0b85420f",
      "99852ebac815194f69e769acbc206079c13df38280e505c9fa85452b6fe39e5ff3857ec6"
      "5633c7a69f6de74b5aed50af945cc0784b3b6fe3e50501b5bc7decbc"
      "20607941a27e61d1cadbb8e7dbedab23be304415fb72ebc2ce5d1c9de4843ecf7e5f403d"
      "6fff20ce1b2b2384ffb3476b5ef081e817d5ef9f17dcaed0ed8ea495",
      "a72c2fc095f4f9b5993b28d6f3a3c34ee142ae0cf9aa3080d235603ca59da74f89f3c68a"
      "2262a2d27a7ebd24fa45f5df911760d2e24a2b6fd9f91557d2e7d78c"
      "a1166f4eb5a0dd3d15366b6db766758e2f53f07f849f097bf8af",
      ""};
  nameCaptureInfo = nullptr;
  emlrtNameCaptureMxArrayR2016a(&data[0], 16864U, &nameCaptureInfo);
  return nameCaptureInfo;
}

mxArray *emlrtMexFcnProperties()
{
  mxArray *xEntryPoints;
  mxArray *xInputs;
  mxArray *xResult;
  const char_T *propFieldName[7]{
      "Version",      "ResolvedFunctions", "Checksum",    "EntryPoints",
      "CoverageInfo", "IsPolymorphic",     "PropertyList"};
  const char_T *epFieldName[6]{
      "Name",           "NumberOfInputs", "NumberOfOutputs",
      "ConstantInputs", "FullPath",       "TimeStamp"};
  xEntryPoints =
      emlrtCreateStructMatrix(1, 1, 6, (const char_T **)&epFieldName[0]);
  xInputs = emlrtCreateLogicalMatrix(1, 8);
  emlrtSetField(xEntryPoints, 0, "Name",
                emlrtMxCreateString("getdHdq_crb_coder_2pend"));
  emlrtSetField(xEntryPoints, 0, "NumberOfInputs",
                emlrtMxCreateDoubleScalar(8.0));
  emlrtSetField(xEntryPoints, 0, "NumberOfOutputs",
                emlrtMxCreateDoubleScalar(2.0));
  emlrtSetField(xEntryPoints, 0, "ConstantInputs", xInputs);
  emlrtSetField(xEntryPoints, 0, "FullPath",
                emlrtMxCreateString(
                    "/home/enninful/Desktop/Mich_PhD/DRD/differentiate/"
                    "pinocchio/double_pendulum/getdHdq_crb_coder_2pend.m"));
  emlrtSetField(xEntryPoints, 0, "TimeStamp",
                emlrtMxCreateDoubleScalar(739177.47722222225));
  xResult =
      emlrtCreateStructMatrix(1, 1, 7, (const char_T **)&propFieldName[0]);
  emlrtSetField(xResult, 0, "Version",
                emlrtMxCreateString("9.13.0.2105380 (R2022b) Update 2"));
  emlrtSetField(xResult, 0, "ResolvedFunctions",
                (mxArray *)emlrtMexFcnResolvedFunctionsInfo());
  emlrtSetField(xResult, 0, "Checksum",
                emlrtMxCreateString("yFVcZDJTR2YaMUifI5w7pG"));
  emlrtSetField(xResult, 0, "EntryPoints", xEntryPoints);
  return xResult;
}

// End of code generation (_coder_getdHdq_crb_coder_2pend_info.cpp)
