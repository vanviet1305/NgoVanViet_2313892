function T = transl_rotz(p, yaw)
% TRANSL_ROTZ  Ma trận biến đổi đồng nhất: tịnh tiến p, quay yaw quanh z
c = cos(yaw); s = sin(yaw);
T = [c -s 0 p(1); s c 0 p(2); 0 0 1 p(3); 0 0 0 1];
end
