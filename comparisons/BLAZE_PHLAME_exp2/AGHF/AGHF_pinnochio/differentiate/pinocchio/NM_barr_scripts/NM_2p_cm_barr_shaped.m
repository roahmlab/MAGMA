function NM_shaped = NM_2p_cm_barr_shaped(x,xd,xdd,x_max,c_R_obs,k)
    NM = NM_2p_cm_barr(x,xd,xdd,c_R_obs,k);
%     NM = NM_2p_cm_obs_barr(x,xd,xdd,[],c_R_obs,k);
    NM_shaped = reshape(NM,[],4)';
end