function pose = get_pose_from_R_p(R, p)
pose = zeros(4, 4);
pose(end, end) = 1;
pose(1:3, 1:3) = R;
pose(1:3, 4) = p;

end
