function [V, X, Y, Z] = comp_shape(c, T, dpin)
% COMP_SHAPE  Hình vẽ linh kiện c tại tư thế T (^0T_C): 8 đỉnh thân hộp và các đoạn chân (nối bằng NaN)
%   Thân: tiết diện c.body (x_C, y_C), cao c.h theo +z_C;  chân: từ z_C = 0 tới -c.len (đầu chân + dpin)
if nargin < 3 || isempty(dpin), dpin = zeros(size(c.pins)); end
V0 = box_vertices([0; 0; c.h/2], 0, [c.body(:); c.h]);
V = V0*T(1:3,1:3).' + T(1:3,4).';
np = size(c.pins, 2);
a = T * [c.pins; zeros(1,np); ones(1,np)];
b = T * [c.pins + dpin; -c.len*ones(1,np); ones(1,np)];
X = [a(1,:); b(1,:); nan(1,np)]; Y = [a(2,:); b(2,:); nan(1,np)]; Z = [a(3,:); b(3,:); nan(1,np)];
X = X(:); Y = Y(:); Z = Z(:);
end
