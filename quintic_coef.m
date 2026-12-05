function C = quintic_coef(q0, v0, a0, qf, vf, af, T)
% QUINTIC_COEF  Hệ số đa thức bậc 5 cho từng khớp (n x 6), q(t) = sum C(:,k+1) t^k
% Điều kiện biên: vị trí, vận tốc, gia tốc tại t = 0 và t = T.
q0=q0(:); v0=v0(:); a0=a0(:); qf=qf(:); vf=vf(:); af=af(:);
h = qf - q0;
c0 = q0; c1 = v0; c2 = a0/2;
c3 = ( 20*h - (8*vf + 12*v0)*T - (3*a0 -   af)*T^2) / (2*T^3);
c4 = (-30*h + (14*vf + 16*v0)*T + (3*a0 - 2*af)*T^2) / (2*T^4);
c5 = ( 12*h - 6*(vf + v0)*T     + (af - a0)*T^2)     / (2*T^5);
C = [c0 c1 c2 c3 c4 c5];
end
