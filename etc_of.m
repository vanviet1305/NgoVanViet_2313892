function ETc = etc_of(c)
% ETC_OF  ^E T_C thiết kế: tư thế linh kiện trong hệ đầu kẹp {E} (gốc tại TCP)
%   z_E = -z_C (dụng cụ chĩa theo hướng cắm), linh kiện nằm cách TCP một đoạn hg dọc z_E.
%   Cắm đứng: y_E = -y_C (2 ngón kẹp 2 mặt hẹp).  Cắm ngang: y_E = x_C (2 ngón nằm ngang, không chạm mặt mạch).
if c.type == 'V'
    R = [1 0 0; 0 -1 0; 0 0 -1];
else
    R = [0 1 0; 1 0 0; 0 0 -1];
end
ETc = [R [0; 0; c.hg]; 0 0 0 1];
end
