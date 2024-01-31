
function [c,f,s] = get_NMT( x, t, u, DuDx, fp_urdf, k)
    NB = numel(u) / 2;
    q = u( 1 : NB);
    v = u( NB + 1 : 2 * NB);
    xdp1 = DuDx( 1 : NB);
    xdp2 = DuDx ( NB + 1 : 2 * NB);
    [dL_dx, dL_dxd] = AGHF_pdepe_terms(fp_urdf, q, v, xdp1, xdp2, k);
    
    c = ones(2*NB,1);
    f = dL_dxd;
    s = -dL_dx;
end