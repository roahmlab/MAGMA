function intmat = chebint(chebnodes,N)

% using the results from this paper https://watermark.silverchair.com/12-3-282.pdf?token=AQECAHi208BE49Ooan9kkhW_Ercy7Dm3ZL_9Cf3qfKAc485ysgAAA1YwggNSBgkqhkiG9w0BBwagggNDMIIDPwIBADCCAzgGCSqGSIb3DQEHATAeBglghkgBZQMEAS4wEQQM-E_m7wEXKkArsNRzAgEQgIIDCfgu5h6xe5B2VZmEErVzGE1WtT8tNmnc2fYhP63iVhLJbpePrL2z17Z-10ioLTeAcyKjx4VWRuu7lGfAiatN19HFUN5xzyUIGG48PmVeJIcgJ5D4ceMsX5uLdULLLY1vZPGXsrniYMMWlZL2Hca40pSDDQeaRyjBfYM9pe6sLao84_Xp2whmoXWp99g1T4928-cH-2I0AwhBQi9RFQuvV4ra7kU7BW8nEF4_8-L4OkiIFyR-TXXlzoJaE2mzQieM7hO4ea4fsFr52x1sglR6Kf6a4AsXtoLVOZnoQvVcKxwQJyrUGLwc_PRHB6Oa-Tkq80bT2MQdkbf5HvVFNjmZHAJFVq_LolBmKGgcFWSRz4ZBUBxCXLRhZ7TmqUzXWV7laJJjj_peUlPg8gxP7lc1ZkUtr2BFQjwz1YaAcBWIE2SE85RCiJj1kWDJ2HHMUZdeLCwI8v6QlFxqur_C-rkE8uGNdLWA1YLDNq4iP5djjedOeb-En1Yi2WqEmLLeE0D5-45vLlkVBtado2IucnAo47GgdKlejCtczg2HwrCDlMhz-DB1j1t-ww2P5GlT1LKoi1xngpJVxMjZv4C790X2B25-Dae25jVgCENC01PzRDgwJN0sU0wOVls7VWXGWtXvLuaoX3x7t7kgCXfYkWpgEwH3RxRAnMjCsPrdzeXMUpDyzZNx90Bzj4mWR7jTs87UvTGCyHMLBslYtpEl3L_4oZ--HkpgAdrsEjWVIKmzBi3-a3Sjo3-nLcv-mImeM_jUYfb1sLO-CAZevfUWCwc6E8n39Tvf1dvKb6_iPapQUDLFiHQkjM1oaKZup3iTgiZu_Ah4T7DujRZNl9CdvP39WpFCdQs13wz11CVj9H8XHfgS5u99sAM1sVppOl3hcopHlZ4gMLZvXT-GbQngX_tNwehXl_-djd5sbeLF0NTreXZnquTE5yf3rspaGgj7pWNgYjplDLB-L2V3Oz8EuKPc5kesDtjgGHRsSAe6rfeyHRo2rlOoEOp9zdPmChJwgrF4ZCb90RXLvPvwYA
% note intmat gives a matrix so that when you multiply it by the
% pseudospectral function you'll get the value of the integral of that
% function

% chebnodes = flip(chebnodes);

% normalization factor
barc = ones(1,N+1);
barc(1) = 2;
barc(end) = 2;

coeffs_mat = zeros( N+1 );
for k = 0:N
    coeffs_mat(k+1,:) =  2/(barc(k+1) * N) * cos( k * pi * (0:N)/N )./barc;
end

intmat_helper1 = zeros(N+2,N+1);
for j = 0:N+1
    for k = 0:N
        if (j == 0)
            if(k == 1)
                intmat_helper1(j+1,k+1) = -1/4;
            else
                intmat_helper1(j+1,k+1) = (-1)^(k+1)/(k^2-1);
            end
        elseif (j == N-1)
            if(k == N-2)
                intmat_helper1(j+1,k+1) = 1/(2*(N-1));
            elseif( k == N )
                intmat_helper1(j+1,k+1) = -1/(2*(N-1));
            end
        elseif (j == N && k == N-1)
            intmat_helper1(j+1,k+1) = 1/(2*N);
        elseif(j==N+1 && k == N)
            intmat_helper1(j+1,k+1) = 1/(2*(N+1));
        else
            if(j > 0 && j<N)
                if(j == 1)
                    intmat_helper1(j+1,j) = 1/(j);
                else
                    intmat_helper1(j+1,j) = 1/(2*j);
                end
                intmat_helper1(j+1,j+2) = -1/(2*j);
            end
        end
    end
end

intmat_helper2 = zeros(N+1,N+2);
for k = 0:N
    intmat_helper2(k+1,:) = cos( acos( chebnodes(k+1) ) * (0:N+1));
end

intmat = intmat_helper2 * intmat_helper1 * coeffs_mat;

