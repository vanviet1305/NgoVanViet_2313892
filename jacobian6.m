function [J, dJ] = jacobian6(q, P)
% JACOBIAN6  Jacobian hình học 6x6:  J_Pi = z_{i-1} x (p_e - p_{i-1}),  J_Oi = z_{i-1}
%   dJ = det(J)
[~, Ts] = fk_robot(q, P);
pE = Ts(1:3,4,end);
J = zeros(6, P.n);
for i = 1:P.n
    z = Ts(1:3,3,i); p = Ts(1:3,4,i);
    J(:,i) = [cross(z, pE - p); z];
end
dJ = det(J);
end
