function R = draw_robot(ax, P)
% DRAW_ROBOT  Vẽ tay máy dạng khối 3D (chỉ để hiển thị). Mỗi khối dựng trong hệ DH {i} của khâu i
% và gắn vào hgtransform R.tf(i); update_arm chỉ cần đặt R.tf(i).Matrix = ^0T_i.
G = robot_mesh(P); n = P.n;
R.tf = gobjects(1, n); R.fing = gobjects(1, 2); R.patches = gobjects(1, numel(G));
for i = 1:n, R.tf(i) = hgtransform('Parent', ax); end
for s = 1:2, R.fing(s) = hgtransform('Parent', ax); end
for k = 1:numel(G)
    f = G(k).frame;
    if f == 0, par = ax; elseif f <= n, par = R.tf(f); else, par = R.fing(f - n); end
    R.patches(k) = patch('Parent', par, 'Vertices', G(k).V, 'Faces', G(k).F, 'FaceColor', G(k).c, ...
        'EdgeColor', 'none', 'FaceLighting', 'flat', 'AmbientStrength', 0.45, ...
        'DiffuseStrength', 0.7, 'SpecularStrength', 0.25);
end
end
