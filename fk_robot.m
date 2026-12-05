function [T, Ts] = fk_robot(q, P)
% FK_ROBOT  Động học thuận theo DH (Ch.4): 0T6 = 0A1 1A2 2A3 3A4 4A5 5A6
%   T  : 0Tn (tư thế đầu kẹp so với base)
%   Ts : 4x4x(n+1), Ts(:,:,i+1) = 0Ti  (i = 0..n)
n = P.n;
Ts = zeros(4,4,n+1);
Ts(:,:,1) = eye(4);
T = eye(4);
for i = 1:n
    a = P.DH(i,1); al = P.DH(i,2); d = P.DH(i,3); th = P.DH(i,4);
    if P.jtype(i) == 'R'
        th = th + q(i);
    else
        d = d + q(i);
    end
    T = T * dh_matrix(a, al, d, th);
    Ts(:,:,i+1) = T;
end
end
