# Pinocchio AGHF Matlab Interface
# Built on the Differential Robot Dynamics repo by Bohao Zhang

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

4. Start from the Step 0 matlab script to initialize the path and build all the needed mex files. Remember to add the ```mex_gen_scripts``` directory to your path before proceeding to Step 1.
5. Run Step 1 to run the test script for computing N.

6. Some addditional test scripts for comparing computation times and verifying pinnochio output correctness are:
   ```verify_pino_with_2link_sym.m``` and ```AGHF_pinnochio_verification_matlab.m```

## Note

 - pinocchio urdf parser does not support continuous joints right now. You have to manually switch it back to 'revolute'.
 - not sure how to enable floating base yet. You have to manually add 6 virtual revolute joints to add a floating base.
