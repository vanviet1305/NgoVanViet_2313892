function [q, ok, Q] = ik_pick6(T, P, qref, B)
% IK_PICK6  Chọn trong (tối đa 8) nghiệm IK nghiệm hợp lệ gần cấu hình tham chiếu nhất.
% Nếu có B (vật cản): nghiệm làm robot va chạm (d < margin) bị phạt nặng.
% Các khớp quay được hơn 1 vòng (theta1, theta4..6) được cộng/trừ 2*pi để gần qref nhất.
[Q, okv] = ik_robot6(T, P);
q = qref; ok = false; best = inf;
w = [1.5; 1.5; 1; 1; 1; 0.5];
for k = find(okv)
    qk = Q(:,k);
    for j = [1 4 5 6]
        cand = qk(j) + 2*pi*(-2:2);
        cand = cand(cand >= P.qmin(j) - 1e-9 & cand <= P.qmax(j) + 1e-9);
        [~, m] = min(abs(cand - qref(j))); qk(j) = cand(m);
    end
    d = norm(w.*(qk - qref));
    if nargin >= 4 && ~isempty(B)
        dc = collision_check(qk, P, B);
        d = d + 100*(dc < 0) + 10*(dc < P.coll.margin);
    end
    if d < best, best = d; q = qk; ok = true; end
end
end
