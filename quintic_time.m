function [T, C] = quintic_time(q0, v0, qf, vf, P, Tmin)
% QUINTIC_TIME  Chọn thời gian chuyển động nhỏ nhất để quỹ đạo bậc 5 thỏa giới hạn vận tốc/gia tốc khớp
if nargin < 6, Tmin = 0.3; end
dq = abs(qf(:) - q0(:));
T = max([Tmin; 1.875*dq./P.qdmax; sqrt(5.7735*dq./P.qddmax)]);   % ước lượng rest-to-rest
for it = 1:30
    n = numel(q0);
    C = quintic_coef(q0, v0, zeros(n,1), qf, vf, zeros(n,1), T);
    r = 0;
    for t = linspace(0, T, 40)
        [~, qd, qdd] = quintic_eval(C, t);
        r = max([r; abs(qd)./P.qdmax; abs(qdd)./P.qddmax]);
    end
    if r <= 1, break; end
    T = T * max(1.05, sqrt(r));
end
end
