HOSTNAME := $(shell hostname)
CXX = g++
CXXFLAGS = -std=c++14 -O3 -DPINOCCHIO_WITH_URDFDOM -fPIC

# Get the prefix of the active Conda environment.
# CONDA_PREFIX ?= $(shell conda info --json | python -c "import sys, json; print(json.load(sys.stdin)['active_prefix'])")
CONDA_PREFIX ?= $(shell conda info --json | python -c "import sys, json; print(json.load(sys.stdin)[\"active_prefix\"])")

# INCLUDE_DIRS_particles = -I/home/cesarch/miniconda3/envs/ps_aghf/include/eigen3\
# 	-I/home/cesarch/miniconda3/envs/ps_aghf/include/python3.11\
# 	-I /home/cesarch/temp_include \
# 	-I include
# LIB_DIRS_particles = -L/home/cesarch/miniconda3/envs/ps_aghf/lib

# INCLUDE_DIRS_dondozo = -I/usr/include/eigen3 \
# 	-I/home/cesarch/installs/pino_install/include \
# 	-I/home/cesarch/anaconda3/envs/ps_aghf/include/python3.11 \
# 	-I include
# LIB_DIRS_dondozo = -L/home/cesarch/installs/pino_install/lib

#fourth line ensures that all the utils in the conda environment can be found by the makefile
# INCLUDE_DIRS = -I/usr/local/lib/pkgconfig/../../include \
#                -I/usr/include/eigen3 \
#                -I/usr/lib/x86_64-linux-gnu/pkgconfig/../../../include \
# 			   -I$(CONDA_PREFIX)/include \
# 			   -Iinclude
INCLUDE_DIRS = -I$(CONDA_PREFIX)/include/eigen3 \
               -I$(CONDA_PREFIX)/include/python3.11 \
			   -I$(CONDA_PREFIX)/include \
			   -Iinclude
PYTHON_INCLUDE = $(shell python3-config --includes)
PYTHON_SUFFIX = $(shell python3-config --extension-suffix)
LIB_DIRS = -L$(CONDA_PREFIX)/lib

LIBS = -lpinocchio -lboost_filesystem -lboost_serialization -lboost_system \
       -lurdfdom_sensor -lurdfdom_model_state -lurdfdom_model -lurdfdom_world -lconsole_bridge
  
aghf_pybind: aghf_pybind.cpp src/PybindWrapper.cpp src/ActivatedSphereAvoidanceBarrier.cpp src/SphereObstacleAvoidanceBarrier.cpp src/StateLimitsBarrier.cpp src/Spatial.cpp src/ActivatedStateLimitsBarrier.cpp src/LowerDifferenceInequalityConstraint.cpp src/TanhActivation.cpp src/UpperDifferenceInequalityConstraint.cpp src/SphereInequalityConstraint.cpp src/ActivatedInputLimitsBarrier.cpp
	$(CXX) $(CXXFLAGS) $(PYTHON_INCLUDE) $(INCLUDE_DIRS) $(LIB_DIRS) -shared -o $@$(PYTHON_SUFFIX) $^ $(LIBS)
	mv aghf_pybind$(PYTHON_SUFFIX) ../src/ps_aghf/aghf_pybind.so

# clean:
# 	rm -f $(TARGET)

# dondozo
# aghf_pybind: aghf_pybind.cpp src/PybindWrapper.cpp src/ActivatedSphereAvoidanceBarrier.cpp src/SphereObstacleAvoidanceBarrier.cpp src/StateLimitsBarrier.cpp src/Spatial.cpp src/ActivatedStateLimitsBarrier.cpp src/LowerDifferenceInequalityConstraint.cpp src/TanhActivation.cpp src/UpperDifferenceInequalityConstraint.cpp src/SphereInequalityConstraint.cpp 
# 	$(CXX) $(CXXFLAGS) $(PYTHON_INCLUDE) $(INCLUDE_DIRS_dondozo) $(LIB_DIRS_dondozo) -shared -o $@$(PYTHON_SUFFIX) $^ $(LIBS)
# 	mv aghf_pybind$(PYTHON_SUFFIX) ../psaghf/pybinding_lib/aghf_pybind$(PYTHON_SUFFIX)

# clean:
# 	rm -f $(TARGET)


# aghf_pybind: aghf_pybind.cpp src/PybindWrapper.cpp src/SphereObstacleAvoidanceBarrier.cpp src/StateLimitsBarrier.cpp src/Spatial.cpp $(CXX) $(CXXFLAGS) $(PYTHON_INCLUDE) $(INCLUDE_DIRS_dondozo) $(LIB_DIRS_dondozo) -shared -o $@$(PYTHON_SUFFIX) $^ $(LIBS)
# 	mv aghf_pybind$(PYTHON_SUFFIX) ../src/aghf/aghf_pybind$(PYTHON_SUFFIX)

# clean:
# 	rm -f $(TARGET)

# cesar's particle user
# aghf_pybind: aghf_pybind.cpp src/PybindWrapper.cpp src/ActivatedSphereAvoidanceBarrier.cpp src/SphereObstacleAvoidanceBarrier.cpp src/StateLimitsBarrier.cpp src/Spatial.cpp src/ActivatedStateLimitsBarrier.cpp src/LowerDifferenceInequalityConstraint.cpp src/TanhActivation.cpp src/UpperDifferenceInequalityConstraint.cpp src/SphereInequalityConstraint.cpp
# 	$(CXX) $(CXXFLAGS) $(PYTHON_INCLUDE) $(INCLUDE_DIRS_particles) $(LIB_DIRS_particles) -shared -o $@$(PYTHON_SUFFIX) $^ $(LIBS)
# 	mv aghf_pybind$(PYTHON_SUFFIX) ../psaghf/pybinding_lib/aghf_pybind$(PYTHON_SUFFIX)

clean:
	rm -f $(TARGET)
