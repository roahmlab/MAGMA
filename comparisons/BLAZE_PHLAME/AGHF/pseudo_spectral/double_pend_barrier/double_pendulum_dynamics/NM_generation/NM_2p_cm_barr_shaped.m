function NM_shaped = NM_2p_cm_barr_shaped(x,xd,xdd,x_max,k)
    NM = NM_2p_cm_barr(x,xd,xdd,x_max,k);
    NM_shaped = reshape(NM,[],4)';
end