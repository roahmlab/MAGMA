function [H,H_dot] = getD_dot_crb_coder_2pend(N, jtype, Xtree, parent, I, transmissionInertia, q, qd)

    %get number of q's to evaluate H_dot on
    qpoints = size(q,2);
    
    H = zeros(N,N,qpoints);
%     dHdq = zeros(N,N,N,qpoints);
    H_dot = zeros(N,N,qpoints);

    %loop through them and obtain H_dot for each of them 
    for i  = 1:qpoints
        [H_qi,~,H_dot_qi] = getD_dot_crb_coder_2pend_qi(N, jtype, Xtree, parent, I, transmissionInertia, q(:,i), qd(:,i));
        H(:,:,i) = H_qi;
        H_dot(:,:,i) = H_dot_qi;
    end

end