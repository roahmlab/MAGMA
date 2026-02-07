% read trajectory-digit-forwardalot.txt
data = load("trajectory-digit-forwardalot.txt");
data_q = data(:, 1:36).';
writematrix(data_q, 'joint_positions_30.txt');
