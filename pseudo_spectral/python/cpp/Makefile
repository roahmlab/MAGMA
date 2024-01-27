HOSTNAME := $(shell hostname)
CXX = g++
CXXFLAGS = -std=c++14 -O3 -DPINOCCHIO_WITH_URDFDOM -fPIC

INCLUDE_DIRS_dondozo = -I/usr/include/eigen3 \
	-I/home/cesarch/installs/pino_install/include \
	-I/home/cesarch/anaconda3/envs/ps_aghf/include/python3.11 \
	-I include
LIB_DIRS_dondozo = -L/home/cesarch/installs/pino_install/lib

INCLUDE_DIRS = -I/usr/local/lib/pkgconfig/../../include \
               -I/usr/include/eigen3 \
               -I/usr/lib/x86_64-linux-gnu/pkgconfig/../../../include \
			   -Iinclude
PYTHON_INCLUDE = $(shell python3-config --includes)
PYTHON_SUFFIX = $(shell python3-config --extension-suffix)
LIB_DIRS = -L/usr/local/lib/pkgconfig/../../lib \
           -L/usr/lib/x86_64-linux-gnu/pkgconfig/../../../lib/x86_64-linux-gnu

LIBS = -lpinocchio -lboost_filesystem -lboost_serialization -lboost_system \
       -lurdfdom_sensor -lurdfdom_model_state -lurdfdom_model -lurdfdom_world -lconsole_bridge

<<<<<<< HEAD
# not dondozo
# aghf_pybind: aghf_pybind.cpp src/PybindWrapper.cpp src/SphereObstacleAvoidanceBarrier.cpp src/Spatial.cpp
# 	$(CXX) $(CXXFLAGS) $(PYTHON_INCLUDE) $(INCLUDE_DIRS) $(LIB_DIRS) -shared -o $@$(PYTHON_SUFFIX) $^ $(LIBS)
# 	mv aghf_pybind$(PYTHON_SUFFIX) ../src/aghf/aghf_pybind$(PYTHON_SUFFIX)

# clean:
# 	rm -f $(TARGET)

aghf_pybind: aghf_pybind.cpp src/PybindWrapper.cpp src/SphereObstacleAvoidanceBarrier.cpp src/Spatial.cpp
	$(CXX) $(CXXFLAGS) $(PYTHON_INCLUDE) $(INCLUDE_DIRS_dondozo) $(LIB_DIRS_dondozo) -shared -o $@$(PYTHON_SUFFIX) $^ $(LIBS)
=======
aghf_pybind: aghf_pybind.cpp src/PybindWrapper.cpp src/SphereObstacleAvoidanceBarrier.cpp src/StateLimitsBarrier.cpp src/Spatial.cpp
	$(CXX) $(CXXFLAGS) $(PYTHON_INCLUDE) $(INCLUDE_DIRS) $(LIB_DIRS) -shared -o $@$(PYTHON_SUFFIX) $^ $(LIBS)
>>>>>>> e63298554089154ef5d19e9620076c3172efa196
	mv aghf_pybind$(PYTHON_SUFFIX) ../src/aghf/aghf_pybind$(PYTHON_SUFFIX)

clean:
	rm -f $(TARGET)