
## Brief
Code to compare the symbolic version of the AGHF with the analytical version. The difference lies in that the analytical version computes
the partial of the lagrangian with respect to y=[q, qd, u] using the symbolic toolbox while the analytic version does it just by multiplying
matrices.

## TODO
1. Create functions that generate the matlab scripts(functions) that compute mass matrices, C, gravity and the partial of the lagrangian[x]
2. Modify aghf arm example so that you can specify the number of joints and based on that generates or loads the appropriate symbolically
generated functions. -> Works up to n=5 because I am using Challen's code and that is also his limitation.
3. Create by hand (or using a matlab script) urdf that correspond to n-link joints with continuous revolute joints, length=1, mass=1 and
the mass at the middle of each link.[x] (I did it by hand...)
4. Modify urdf_aghf so that can run properly from an urdf.[x] -> refactored the whole codebase into a class that handles a robot read from an urdf.
5. Compare analytic and symbolic version for 2link and small values to make sure it works properly.[x] -> works properly, the only issue is that the analytic version is slow.
6. Store profile viewer and res(which containts information related to the run).
7. ... Create plots of how smax, lambda affect the results?

## Bugs?
1. The mass matrix obtained for my triple pendulum urdf is different from Challen's script.