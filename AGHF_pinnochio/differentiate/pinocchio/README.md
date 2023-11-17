# Pinocchio Differentiable Dynamics Matlab Interface

The code has been validated on Ubuntu 22.04, Matlab R2022b, gcc 12.1.0  

## Start
1. Make sure you have the following libraries installed already
```
sudo apt install libboost-all-dev
sudo apt install libeigen3-dev
sudo apt-get install liburdfdom-dev
```

2. Next, we will install pinocchio
Please refer to this [link](https://stack-of-tasks.github.io/pinocchio/download.html).
Go to "Build from source" page. 
Follow the instructions there.
Note that if you encounter any problem regarding python binding (like, eigenpy), go to the CMakeLists.txt in the main folder, change flag BUILD_PYTHON_INTERFACE to OFF, and redo all the procedures.
Specifically, run the following command
```
cmake .. -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=/usr/local -DBUILD_PYTHON_INTERFACE=OFF
```

3. In Matlab, run the following command:
```
getenv('LD_LIBRARY_PATH')
```
and see if '/usr/local/lib' is in the paths.
We assume that pinocchio has been installed here. 
By specifying its path in Matlab's system environment, Matlab will be able to find this library.

4. Start from the step0-3 matlab scripts.
Find out how to run all kinds of dynamics algorithm 'super fast' there!

## Functions

Right now we support two functions:

 - FDab: Forward Dynamics via Articulated-Body Algorithm
Refer to Section 7.3 of Roy Featherstone's book.

 - rnea: Inverse dynamics via recursive Newton-Euler algorithm.

 - Centroidal dynamics: You can refer to this [paper](https://www.researchgate.net/publication/257523149_Centroidal_dynamics_of_a_humanoid_robot).

## What's missing now

 - pinocchio urdf parser does not support continuous joints right now. You have to manually switch it back to 'revolute'.
 - not sure how to enable floating base yet. You have to manually add 6 virtual revolute joints to add a floating base.
