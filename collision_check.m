function [dmin, info] = collision_check(q, P, B)
% COLLISION_CHECK  Khoảng cách nhỏ nhất robot (chuỗi capsule) - vật cản (hộp AABB)
%   Capsule: O1-O2 (cánh tay trên), O2-O3 (cẳng tay), O3-O4, O4-O5 (cổ tay), O5-(TCP - tool_cut*a) (bộ kẹp)
[~, Ts] = fk_robot(q, P);
O = squeeze(Ts(1:3,4,:)); a = Ts(1:3,3,end);
tool_end = O(:,end) - P.coll.tool_cut*a;
S = {O(:,2), O(:,3); O(:,3), O(:,4); O(:,4), O(:,5); O(:,5), O(:,6); O(:,6), tool_end};
r = P.coll.radius;
s = linspace(0, 1, 10);
dmin = inf; info = struct('link', 0, 'box', 0);
for i = 1:size(S,1)
    A = S{i,1}; Bp = S{i,2};
    pts = A + (Bp - A)*s;
    for j = 1:size(B,1)
        d = sqrt(sum(max(abs(pts - B(j,1:3)') - B(j,4:6)', 0).^2, 1)) - r(i);
        dm = min(d);
        if dm < dmin, dmin = dm; info.link = i; info.box = j; end
    end
end
end
