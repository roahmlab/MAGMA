function urdf_rpy = MuJoCorpy2URDFrpy(mujoco_rpy)
% MuJoCo uses intrinsic roll pitch yaw and URDF uses extrinsic roll pitch yaw
% This function convert the MuJoCo convention to URDF convention.

if size(mujoco_rpy, 1) == 1 && size(mujoco_rpy, 2) == 3
    Xtree = eul2rotm(mujoco_rpy, 'XYZ')'; % euler angles in MuJoCo XML
elseif size(mujoco_rpy, 1) == 3 && size(mujoco_rpy, 2) == 3
    Xtree = mujoco_rpy; % 3D spatial rotation transform
elseif size(mujoco_rpy, 1) == 6 && size(mujoco_rpy, 2) == 6
    Xtree = mujoco_rpy(1:3,1:3); % full 3D spatial matrix
else
    error('input has wrong size!');
end

urdf_rpy = zeros(1,3);

urdf_rpy(1) = atan2(Xtree(2,3), Xtree(3,3));
urdf_rpy(2) = asin(-Xtree(1,3));
urdf_rpy(3) = atan2(Xtree(1,2), Xtree(1,1));

end

