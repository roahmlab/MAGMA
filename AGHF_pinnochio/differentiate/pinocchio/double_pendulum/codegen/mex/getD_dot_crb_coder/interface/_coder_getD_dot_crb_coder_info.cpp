//
// Academic License - for use in teaching, academic research, and meeting
// course requirements at degree granting institutions only.  Not for
// government, commercial, or other organizational use.
//
// _coder_getD_dot_crb_coder_info.cpp
//
// Code generation for function 'getD_dot_crb_coder'
//

// Include files
#include "_coder_getD_dot_crb_coder_info.h"
#include "emlrt.h"
#include "tmwtypes.h"

// Function Declarations
static const mxArray *emlrtMexFcnResolvedFunctionsInfo();

// Function Definitions
static const mxArray *emlrtMexFcnResolvedFunctionsInfo()
{
  const mxArray *nameCaptureInfo;
  const char_T *data[10]{
      "789ced9b3f73e24618c645e2cba5c9c54dae499a2b6f3273c23eb071951824c018641b23"
      "63b8c9e8f46765c9acfe20248c54ddccf5c9756953e62ba44b99a4ca"
      "97c8f788f1226391eca031321ee9f66d96f58379dedd859f779e3154eea095a328ea1985"
      "ea430d8d5fcce69bb3f1132a5a8b7a6ee1e7b9e8d3a927d4c6ffea3f",
      "cd46d9325d3071d1c4140d70fb9b8a65e8a668ba1ddf06940346161c03e5465175083aba"
      "014eef4eb8e9cca8de916e275369fab8a2017970ea1994a38de61dc2"
      "bb93dbfdf803b3de8d98fb2163f66373417fc3fe406b960168609abaa97a9066c068e05a"
      "36ddd2654d38d6189a6933b4a2ab2a7080e9eaa20b685b372d59d674",
      "8b562c4f8240b081a978d033e80be0328262b982ec48826c29c0796544d6f56ec5757dbd"
      "645da1fedf4684ed6997c2508ff4f376c57e3616e6f37e90220308ef"
      "fafdbda21fc4fa45f5073fd7dbed4407bc6c3fbf8cb9bec571fefccf6fc6a7dfe6c13afd"
      "fe2abea7d7e917d663f94d30af17f7fdf91ce3b7b9a04b41afc8edf3",
      "0d8ed31b754d6139c976f8f2bc8fe3253ecbfaa030f375bdfec7fa398fbbbea7d8f52145"
      "112e6511caebe3b4263ad331f4fb75453f16eb17d5ef757e86e84251"
      "a2677b747330ebe2c5cf3fbe5c2b7ffff926f77c9d7e61659dbf2d3f2f7734cdde1bee04"
      "b0cf577abeaed699ecf0376b9fdfa438e758eecd5b2c29bfcfb07e48",
      "417f60e67ebface8f73dd62faac73c97912d5e1f0914c6dbe1437aba43af8cacf2f4b73f"
      "9d17ebf40b2beb3cbd686eb5ab96ab4ecc9acf3b065729c96d96253c"
      "4d3b4f97f24d40447d2c9efebea25f1feb17d557399710b25111eddc2c1e22f7d784fcc2"
      "ca3a6fe1a9566494c2600fee96fcdd2a3868ed9c956a84b769e7edd2",
      "5c6006dcb4f2f60dd62faa3f006f23c025bc4dc62facacf3b6d9e1ae9ca62df9c15897f8"
      "9ad7648e0e0b19ca6b3f56dec6c80b7c2a41bf4ce6053ec90b084f51"
      "c5e569e135bb55ac5e895bee89ce4fceda667930aed6094fd3ced35879814ff2827be605"
      "3ec90b92f50b2bebbced7303581f054dceeb8cf72bcce530af9d4daa",
      "84b769e76dbcbcc04f2d6f1f3b2ff0495e90a85f5869e5ed5718bfcd057def94873b9e79"
      "a91ec32358e8760b9e3f8214e16dda791b232f08a804fd3299170424"
      "2f203c4515f7fedad8df1db387aa913fe3cbe50134cb123c2f56084fd3ced358794140f2"
      "827be60501c90b92f50b2badbc8d7b7f2d9587795bcd1f997ea15b62",
      "b56643afb12e45789b76dec6cb0b82d4f2f6b1f38280e40589fa859556dec6bddfbebe38"
      "64ca6358b37bdbe776f1fcf0b8c80f19f2ff05a9e7eda7d8be913281"
      "e8bbd769cd0bbec3fa45f5fbe705d73b747d2259e529c90b50257d7f6d170f2aadd2a4d1"
      "2f9fcbb53153e74740bca4084fd3ced327d8be91a20888a869bdbff6",
      "b07e51fd21f202445a5459e52db9bfa24afafe9a37d4cad5891674a5137eabd9759b56ff"
      "a89781ef23fc0b7da269c8",
      ""};
  nameCaptureInfo = nullptr;
  emlrtNameCaptureMxArrayR2016a(&data[0], 18344U, &nameCaptureInfo);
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
                emlrtMxCreateString("getD_dot_crb_coder"));
  emlrtSetField(xEntryPoints, 0, "NumberOfInputs",
                emlrtMxCreateDoubleScalar(8.0));
  emlrtSetField(xEntryPoints, 0, "NumberOfOutputs",
                emlrtMxCreateDoubleScalar(2.0));
  emlrtSetField(xEntryPoints, 0, "ConstantInputs", xInputs);
  emlrtSetField(
      xEntryPoints, 0, "FullPath",
      emlrtMxCreateString("/home/enninful/Desktop/Mich_PhD/DRD/differentiate/"
                          "pinocchio/double_pendulum/getD_dot_crb_coder.m"));
  emlrtSetField(xEntryPoints, 0, "TimeStamp",
                emlrtMxCreateDoubleScalar(739177.64600694447));
  xResult =
      emlrtCreateStructMatrix(1, 1, 7, (const char_T **)&propFieldName[0]);
  emlrtSetField(xResult, 0, "Version",
                emlrtMxCreateString("9.13.0.2105380 (R2022b) Update 2"));
  emlrtSetField(xResult, 0, "ResolvedFunctions",
                (mxArray *)emlrtMexFcnResolvedFunctionsInfo());
  emlrtSetField(xResult, 0, "Checksum",
                emlrtMxCreateString("TFhiPcaiWiQ22wWAyDUJwG"));
  emlrtSetField(xResult, 0, "EntryPoints", xEntryPoints);
  return xResult;
}

// End of code generation (_coder_getD_dot_crb_coder_info.cpp)
