function [q, qd, done] = path_eval(path, tau)
% PATH_EVAL  Tính q, q' trên quỹ đạo nhiều đoạn bậc 5 tại thời điểm tau
Tc = cumsum(path.Ts);
done = tau >= Tc(end);
tau = min(tau, Tc(end));
k = find(tau <= Tc + 1e-12, 1);
t0 = Tc(k) - path.Ts(k);
[q, qd] = quintic_eval(path.Cs{k}, tau - t0);
end
