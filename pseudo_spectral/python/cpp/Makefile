CXX = g++
CXXFLAGS = -std=c++11 -O3 -DPINOCCHIO_WITH_URDFDOM -fPIC
# CXXFLAGS = -std=c++11 -O2 -DPINOCCHIO_WITH_URDFDOM -fPIC
INCLUDE_DIRS = -I/usr/local/lib/pkgconfig/../../include \
               -I/usr/include/eigen3 \
               -I/usr/lib/x86_64-linux-gnu/pkgconfig/../../../include \
	        -I/home/cesarramos/anaconda3/envs/ps_aghf/include/python3.11 \
			-I include
            #    -I/usr/include/python3.10
LIB_DIRS = -L/usr/local/lib/pkgconfig/../../lib \
           -L/usr/lib/x86_64-linux-gnu/pkgconfig/../../../lib/x86_64-linux-gnu
LIBS = -lpinocchio -lboost_filesystem -lboost_serialization -lboost_system \
       -lurdfdom_sensor -lurdfdom_model_state -lurdfdom_model -lurdfdom_world -lconsole_bridge

TARGET = aghf_pybind.so
SRC = aghf_pybind.cpp src/PybindWrapper.cpp 

# example: src/Example.cpp
# 	$(CXX) $(CXXFLAGS) -g $(INCLUDE_DIRS) $(LIB_DIRS) -shared -o $@ $^ $(LIBS)

$(TARGET): $(SRC)
	$(CXX) $(CXXFLAGS) $(INCLUDE_DIRS) $(LIB_DIRS) -shared -o $@ $^ $(LIBS)

clean:
	rm -f $(TARGET)