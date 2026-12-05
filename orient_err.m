function eo = orient_err(R, Rd)
% ORIENT_ERR  Sai số hướng theo trục quay (Siciliano):  e_O = 1/2 (n x n_d + s x s_d + a x a_d)
eo = 0.5*(cross(R(:,1), Rd(:,1)) + cross(R(:,2), Rd(:,2)) + cross(R(:,3), Rd(:,3)));
end
