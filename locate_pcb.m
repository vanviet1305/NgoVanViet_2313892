function [T_PCB, info] = locate_pcb(P, T_true)
% LOCATE_PCB  Định vị tấm mạch bằng 3 fiducial (mục 3.2, Ch.3)
%   1) Camera chụp: mỗi fiducial cho tọa độ pixel (u, v)   (bản lý tưởng: không nhiễu)
%   2) Chiếu ngược lên mặt phẳng mạch z = z_PCB:  ^C P = [(u-u0) Z/f, (v-v0) Z/f, Z]
%   3) Đổi sang base:  ^0 P = ^0R_C ^C P + ^0P_Corg
%   4) Khớp 3 cặp điểm (hệ PCB <-> hệ base) bằng SVD  ->  ^0T_PCB
M = P.pcb_model;
if nargin < 2, T_true = transl_rotz(P.pcb.origin, P.pcb.rot); end   % tư thế thật của mạch tại trạm
sig = 0; if isfield(P.cam, 'sig_px'), sig = P.cam.sig_px; end
Rc = P.cam.R; tc = P.cam.pos;
nf = size(M.fid, 2);
Pb = zeros(3, nf); uv = zeros(2, nf);
for k = 1:nf
    pf = T_true * [M.fid(:,k); 0; 1];                    % fiducial trong base
    pc = Rc' * (pf(1:3) - tc);                           % trong hệ camera
    uv(:,k) = [P.cam.f*pc(1)/pc(3) + P.cam.u0; P.cam.f*pc(2)/pc(3) + P.cam.v0] + sig*randn(2,1);
    Z = (tc(3) - P.pcb.origin(3));                       % độ sâu tới mặt mạch (biết trước)
    pcm = [(uv(1,k) - P.cam.u0)*Z/P.cam.f; (uv(2,k) - P.cam.v0)*Z/P.cam.f; Z];
    Pb(:,k) = Rc*pcm + tc;
end
Ppcb = [M.fid; zeros(1, nf)];
[R, t, rms] = fit_rigid_transform(Ppcb, Pb);
T_PCB = [R t; 0 0 0 1];
info.uv = uv; info.Pb = Pb; info.rms = rms;
info.err = norm(T_PCB(1:3,4) - T_true(1:3,4));
info.err_th = atan2(T_PCB(2,1), T_PCB(1,1)) - atan2(T_true(2,1), T_true(1,1));
info.T_true = T_true;
end
