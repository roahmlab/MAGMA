run spectral_singlependulumODE.m;
figure; plot( t, x1 )
hold on; plot( t_sol, x_fwd( :, 1 ), 'k' )
figure; plot( t, x2 )
hold on; plot( t_sol, x_fwd( :, 2 ), 'k' )
