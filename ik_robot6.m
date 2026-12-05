function [Q, ok] = ik_robot6(T, P)
% IK_ROBOT6  Động học ngược giải tích cho tay máy 6 bậc R-RRR-RR (tối đa 8 nghiệm)
%   T : 4x4 tư thế TCP mong muốn ^0T_6
%   Q : 6x8, cột k là một nghiệm (NaN nếu vô nghiệm / vượt giới hạn khớp)
%       thứ tự: [vai trước/sau] x [cổ tay lật +/-] x [khuỷu trên/dưới]
% Các bước:
%  1) Tâm khớp 6: p5 = p - d6*a
%  2) p5 nằm cách mặt phẳng cánh tay đúng d4:  s1*p5x - c1*p5y = d4  ->  2 nghiệm theta1
%  3) Trục z1 (song song z2, z3) cũng là trục y4: a.z1 = c5  ->  2 nghiệm theta5
%  4) M = R01' R = Rz(theta234) Ry(-theta5) Rz(theta6)  (Euler ZYZ)  ->  theta234, theta6
%  5) Tâm khớp 4: p3 = p5 - d5*z4 - d4*z1, giải tay 2 khâu phẳng -> 2 nghiệm theta3, rồi theta2
%  6) theta4 = theta234 - theta2 - theta3
p = T(1:3,4); R = T(1:3,1:3); a = R(:,3);
a1 = P.a1; d1 = P.d1; a2 = P.a2; a3 = P.a3; d4 = P.d4; d5 = P.d5; d6 = P.d6;
Q = nan(6, 8); ok = false(1, 8);
p5 = p - d6*a;
Rr = hypot(p5(1), p5(2));
if Rr < abs(d4), return; end
ph = atan2(p5(2), p5(1)); al = asin(d4/Rr);
th1s = [ph + al, ph + pi - al];
k = 0;
for i1 = 1:2
    t1 = th1s(i1); c1 = cos(t1); s1 = sin(t1);
    z1 = [s1; -c1; 0];
    R01 = [c1 0 s1; s1 0 -c1; 0 1 0];
    c5 = max(-1, min(1, a.'*z1));
    for i5 = 1:2
        t5 = (3 - 2*i5)*acos(c5); s5 = sin(t5);
        M = R01.' * R;
        if abs(s5) < 1e-9
            t234 = atan2(M(2,1), M(1,1)); t6 = 0;      % kỳ dị cổ tay: chọn theta6 = 0
        else
            t234 = atan2(-M(2,3)/s5, -M(1,3)/s5);
            t6   = atan2(-M(3,2)/s5, M(3,1)/s5);
        end
        z4 = [c1*sin(t234); s1*sin(t234); -cos(t234)];
        p3 = p5 - d5*z4 - d4*z1;
        O1 = [a1*c1; a1*s1; d1];
        X = (p3 - O1).'*[c1; s1; 0];  Y = p3(3) - d1;
        c3 = (X^2 + Y^2 - a2^2 - a3^2)/(2*a2*a3);
        for i3 = 1:2
            k = k + 1;
            if abs(c3) > 1, continue; end
            t3 = -(3 - 2*i3)*acos(c3);                 % i3 = 1: khuỷu trên (theta3 < 0)
            t2 = atan2(Y, X) - atan2(a3*sin(t3), a2 + a3*cos(t3));
            t4 = t234 - t2 - t3;
            q = [t1; t2; t3; t4; t5; t6];
            q = fit_limits(q, P);
            if all(isfinite(q)), Q(:,k) = q; ok(k) = true; end
        end
    end
end
end

function q = fit_limits(q, P)
% đưa từng góc về khoảng giới hạn (cộng/trừ 2*pi nếu cần); không được thì NaN
for j = 1:numel(q)
    v = wrap_pi(q(j));
    cand = v + 2*pi*(-2:2);
    cand = cand(cand >= P.qmin(j) - 1e-9 & cand <= P.qmax(j) + 1e-9);
    if isempty(cand), q(:) = nan; return; end
    [~, m] = min(abs(cand)); q(j) = cand(m);
end
end
