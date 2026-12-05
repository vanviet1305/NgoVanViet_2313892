function set_clamp(H, P, Tb, clampOn, stopUp)
% SET_CLAMP  Vẽ 2 má kẹp (đóng khi clampOn, ôm cạnh mạch theo tư thế mạch Tb) và chốt chặn (nâng khi stopUp)
M = P.pcb_model;
zt = Tb(3,4) - M.thick/2;                       % cao độ giữa chiều dày mạch
yaw = atan2(Tb(2,1), Tb(1,1));
gap = 0.010*(~clampOn);
pL = Tb * [-0.003 - gap; M.size(2)/2; 0; 1];
pR = Tb * [M.size(1) + 0.003 + gap; M.size(2)/2; 0; 1];
set(H.clampL, 'Vertices', box_vertices([pL(1:2); zt], yaw, [0.006; 0.05; 0.012]));
set(H.clampR, 'Vertices', box_vertices([pR(1:2); zt], yaw, [0.006; 0.05; 0.012]));
zb = 2*P.fixture.c(3);                          % mặt băng
zs = zb + 0.006 - 0.012*(~stopUp);
set(H.stop, 'Vertices', box_vertices([P.fixture.c(1); P.pcb.origin(2) + M.size(2) + 0.004; zs], 0, [0.03; 0.008; 0.012]));
end
