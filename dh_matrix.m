function A = dh_matrix(a, alpha, d, theta)
% DH_MATRIX  Ma trận biến đổi đồng nhất giữa 2 hệ DH liên tiếp (Chương 4.3)
% A = Rot(z,theta)*Trans(z,d)*Trans(x,a)*Rot(x,alpha)
ct = cos(theta); st = sin(theta); ca = cos(alpha); sa = sin(alpha);
A = [ct -st*ca  st*sa  a*ct;
     st  ct*ca -ct*sa  a*st;
     0   sa     ca     d;
     0   0      0      1];
end
