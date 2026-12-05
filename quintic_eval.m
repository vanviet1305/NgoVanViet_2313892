function [q, qd, qdd] = quintic_eval(C, t)
% QUINTIC_EVAL  Tính q, q_dot, q_ddot của đa thức bậc 5 tại thời điểm t
tp  = [1 t t^2 t^3 t^4 t^5]';
tpd = [0 1 2*t 3*t^2 4*t^3 5*t^4]';
tpa = [0 0 2 6*t 12*t^2 20*t^3]';
q = C*tp;  qd = C*tpd;  qdd = C*tpa;
end
