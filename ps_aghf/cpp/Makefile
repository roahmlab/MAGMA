HOSTNAME := $(shell hostname)
CXX = g++
CXXFLAGS = -std=c++14 -O3 -DPINOCCHIO_WITH_URDFDOM -fPIC
# CXXFLAGS = -std=c++14 -g -DPINOCCHIO_WITH_URDFDOM -fPIC

# Get the prefix of the active Conda environment.
CONDA_PREFIX ?= $(shell conda info --json | python -c "import sys, json; print(json.load(sys.stdin)[\"active_prefix\"])")

INCLUDE_DIRS = -I$(CONDA_PREFIX)/include/eigen3 \
               -I$(CONDA_PREFIX)/include/python3.11 \
			   -I$(CONDA_PREFIX)/include \
			   -Iinclude
PYTHON_INCLUDE = $(shell python3-config --includes)
PYTHON_SUFFIX = $(shell python3-config --extension-suffix)
LIB_DIRS = -L$(CONDA_PREFIX)/lib

LIBS = -lpinocchio -lboost_filesystem -lboost_serialization -lboost_system \
       -lurdfdom_sensor -lurdfdom_model_state -lurdfdom_model -lurdfdom_world -lconsole_bridge
  
aghf_pybind: aghf_pybind.cpp src/PybindWrapper.cpp src/TrajectoryTrackingPenalty.cpp src/ActivatedSphereAvoidancePenalty.cpp src/SphereObstacleAvoidanceBarrier.cpp src/StateLimitsBarrier.cpp src/Spatial.cpp src/ActivatedStateLimitsPenalty.cpp src/ActivatedInputLimitsPenalty.cpp src/ActivatedInputLimitsEndpointPenalty.cpp src/LowerDifferenceInequalityConstraint.cpp src/TanhActivation.cpp src/UpperDifferenceInequalityConstraint.cpp src/SphereInequalityConstraint.cpp src/BoxInequalityConstraint.cpp src/ActivatedBoxAvoidancePenalty.cpp src/ActivatedAccelLimitsEndpointPenalty.cpp \
src/ActivatedAugmentedLagrangianInputPenalty.cpp src/ActivatedAugmentedLagrangianSphereAvoidancePenalty.cpp src/ActivatedAugmentedLagrangianStateConstraints.cpp src/ActivatedAugmentedLagrangianComposite.cpp src/ActivatedAugmentedLagrangianBoxPenalty.cpp src/ActivatedAugmentedLagrangianDynamicFeasibility.cpp
	$(CXX) $(CXXFLAGS) $(PYTHON_INCLUDE) $(INCLUDE_DIRS) $(LIB_DIRS) -shared -o $@$(PYTHON_SUFFIX) $^ $(LIBS)
	mv aghf_pybind$(PYTHON_SUFFIX) ../src/ps_aghf/aghf_pybind.so

clean:
	rm -f $(TARGET)

# HOSTNAME := $(shell hostname)
# CXX = g++
# # CXXFLAGS = -std=c++14 -O3 -DPINOCCHIO_WITH_URDFDOM -fPIC
# CXXFLAGS = -std=c++14 -g -DPINOCCHIO_WITH_URDFDOM -fPIC

# # Get the prefix of the active Conda environment.
# CONDA_PREFIX ?= $(shell conda info --json | python -c "import sys, json; print(json.load(sys.stdin)[\"active_prefix\"])")

# INCLUDE_DIRS = -I$(CONDA_PREFIX)/include/eigen3 \
#                -I$(CONDA_PREFIX)/include/python3.11 \
#                -I$(CONDA_PREFIX)/include \
#                -Iinclude
# PYTHON_INCLUDE = $(shell python3-config --includes)
# PYTHON_SUFFIX = $(shell python3-config --extension-suffix)
# LIB_DIRS = -L$(CONDA_PREFIX)/lib

# LIBS = -lpinocchio -lboost_filesystem -lboost_serialization -lboost_system \
#        -lurdfdom_sensor -lurdfdom_model_state -lurdfdom_model -lurdfdom_world -lconsole_bridge

# SRC_FILES = src/PybindWrapper.cpp \
#             src/ActivatedSphereAvoidancePenalty.cpp \
#             src/Spatial.cpp \
#             src/ActivatedStateLimitsPenalty.cpp \
#             src/LowerDifferenceInequalityConstraint.cpp \
#             src/TanhActivation.cpp \
#             src/UpperDifferenceInequalityConstraint.cpp \
#             src/SphereInequalityConstraint.cpp
# 			src/TrajectoryTrackingPenalty.cpp  \
# 			src/SphereObstacleAvoidanceBarrier.cpp \
# 			src/StateLimitsBarrier.cpp \
# 			src/ActivatedInputLimitsPenalty.cpp \
# 			src/ActivatedInputLimitsEndpointPenalty.cpp \
# 			src/BoxInequalityConstraint.cpp \
# 			src/ActivatedBoxAvoidancePenalty.cpp\



# OBJ_FILES = $(SRC_FILES:.cpp=.o)

# TARGET = aghf_pybind
# OUTPUT = ../src/phlame/aghf_pybind.so

# all: $(OUTPUT)

# # Build shared library
# $(OUTPUT): aghf_pybind.o $(OBJ_FILES)
# 	$(CXX) $(CXXFLAGS) $(PYTHON_INCLUDE) $(INCLUDE_DIRS) $(LIB_DIRS) -shared -o $(TARGET)$(PYTHON_SUFFIX) $^ $(LIBS)
# 	mv $(TARGET)$(PYTHON_SUFFIX) $(OUTPUT)

# # Compile source files into object files
# %.o: %.cpp
# 	$(CXX) $(CXXFLAGS) $(PYTHON_INCLUDE) $(INCLUDE_DIRS) -c $< -o $@

# # Clean up generated files
# clean:
# 	rm -f $(OBJ_FILES) aghf_pybind.o $(TARGET)$(PYTHON_SUFFIX) $(OUTPUT)

