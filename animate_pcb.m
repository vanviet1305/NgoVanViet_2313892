function animate_pcb(L, axMain, axZoom, speed, stopFcn, frameFcn, videoFile)
% ANIMATE_PCB  Phát lại mô phỏng: cảnh toàn trạm (axMain) + cảnh phóng to quanh vị trí cắm (axZoom)
if nargin < 4 || isempty(speed), speed = 1; end
if nargin < 5 || isempty(stopFcn), stopFcn = @() false; end
if nargin < 6, frameFcn = []; end
if nargin < 7, videoFile = ''; end
P = L.P; F = L.F; nf = numel(F.t); M = P.pcb_model;
nb = P.conv.nb; if isfield(L.F, 'yb'), nb = size(L.F.yb, 1); end
H1 = draw_station(axMain, P, nb);
H2 = [];
if ~isempty(axZoom)
    H2 = draw_station(axZoom, P, nb);
    view(axZoom, 25, 18); set(H2.title, 'FontSize', 9);
end
vw = [];
if ~isempty(videoFile)
    vw = VideoWriter(videoFile, 'MPEG-4'); vw.FrameRate = 25; open(vw);
    step = max(1, round(speed/(25*P.dt*P.dec)));
else
    step = max(1, round(speed));
end
t0 = tic; last_ci = 0; kf = 1; cnt = 0;
Tf = P.dt*P.dec;                                   % thời gian giữa 2 khung log
while kf <= nf
    if stopFcn() || ~isvalid(axMain), break; end
    cnt = cnt + 1;
    update_station(H1, L, kf);
    if ~isempty(H2) && (mod(cnt, 2) == 0 || ~isempty(vw))    % cảnh phóng to: cập nhật cách khung
        update_station(H2, L, kf, 400);
        ci = min(max(F.ci(kf), 1), numel(M.comp)); bz = min(F.bi(kf), nb);
        if ci + 100*bz ~= last_ci                 % khung phóng to bám theo vị trí cắm hiện tại
            Tc = L.Ttrue{bz} * M.comp(ci).T;
            xlim(axZoom, Tc(1,4) + [-0.045 0.045]); ylim(axZoom, Tc(2,4) + [-0.045 0.045]);
            zlim(axZoom, Tc(3,4) + [-0.035 0.06]); last_ci = ci + 100*bz;
        end
        set(H2.title, 'String', sprintf('Phóng to tại %s', M.comp(ci).ref));
    end
    if ~isempty(frameFcn), frameFcn(kf); end
    if ~isempty(vw)
        drawnow; writeVideo(vw, getframe(ancestor(axMain, 'figure')));
        kf = kf + step;
    else
        drawnow limitrate;
        % bám theo thời gian thực: vẽ chậm thì bỏ qua khung, vẽ nhanh thì chờ
        last = kf;
        kt = 1 + floor(toc(t0)*speed/Tf);
        if kt <= kf
            pause(max(0, kf*Tf/speed - toc(t0)));
            kf = kf + 1;
        else
            kf = kt;
        end
    end
end
if isempty(vw) && exist('last', 'var') && last < nf && ~stopFcn() && isvalid(axMain)
    update_station(H1, L, nf);                     % luôn vẽ khung cuối
    if ~isempty(frameFcn), frameFcn(nf); end
    drawnow;
end
if ~isempty(vw), close(vw); end
end
