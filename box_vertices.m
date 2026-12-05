function [V, Fc] = box_vertices(c, yaw, sz)
% BOX_VERTICES  8 đỉnh + 6 mặt của hộp tâm c, xoay yaw quanh z, kích thước sz = [dx dy dz]
h = sz(:)'/2;
Vl = [-1 -1 -1; 1 -1 -1; 1 1 -1; -1 1 -1; -1 -1 1; 1 -1 1; 1 1 1; -1 1 1] .* h;
R = [cos(yaw) -sin(yaw) 0; sin(yaw) cos(yaw) 0; 0 0 1];
V = Vl*R' + c(:)';
Fc = [1 2 3 4; 5 6 7 8; 1 2 6 5; 2 3 7 6; 3 4 8 7; 4 1 5 8];
end
