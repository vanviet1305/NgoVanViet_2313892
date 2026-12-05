function [TE, Ts] = update_arm(H, q, grip, w)
% UPDATE_ARM  Cập nhật hình vẽ tay máy và bộ kẹp theo q
%   grip : kẹp đang đóng?   w : bề rộng phần linh kiện nằm giữa hai ngón (m)
P = H.P;
[TE, Ts] = fk_robot(q, P);
if grip, half = w/2 + 0.002; else, half = w/2 + 0.006; end
if isfield(H, 'rob')
    for i = 1:P.n, set(H.rob.tf(i), 'Matrix', Ts(:,:,i+1)); end
    set(H.rob.fing(1), 'Matrix', TE * makehgtform('translate', [0  half 0]));
    set(H.rob.fing(2), 'Matrix', TE * makehgtform('translate', [0 -half 0]));
end
% hệ tọa độ DH {0}..{6} (nếu đã tạo): x đỏ, y xanh lá, z xanh dương
if isfield(H, 'frames')
    Lf = 0.09;
    Tall = Ts;
    for k = 1:size(Tall,3)
        o = Tall(1:3,4,k);
        for a = 1:3
            e = o + Lf*Tall(1:3,a,k);
            set(H.frames(k,a), 'XData', [o(1) e(1)], 'YData', [o(2) e(2)], 'ZData', [o(3) e(3)]);
        end
        set(H.flabel(k), 'Position', o' + [0.01 0.01 0.01]);
    end
end
end
