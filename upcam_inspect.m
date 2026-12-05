function [ETc_est, info] = upcam_inspect(P, c, ETc_act, I)
% UPCAM_INSPECT  Camera nhìn lên chụp đầu chân/tiếp điểm trong hệ đầu kẹp.
%   1) Khớp mẫu chân danh định với chân đo được (Kabsch 2D) -> ^E T_C ước lượng dùng để cắm.
%   2) Kiểm tra chân cong: so từng chân với vị trí suy ra từ VIỀN THÂN linh kiện (camera thấy thân),
%      lệch > bent_tol -> loại. (Chỉ khớp mẫu chân thì linh kiện 2 chân cong vuông góc sẽ bị bỏ sót.)
np = size(c.pins, 2);
tip_C = [c.pins + I.dpin; -c.len*ones(1, np); ones(1, np)];
tip_E = ETc_act * tip_C;                                   % đầu chân thật trong hệ E
meas = tip_E(1:2,:) + P.upcam.sig_p*randn(2, np);          % camera nhìn dọc z_E
ETc = etc_of(c);
nom = ETc * [c.pins; -c.len*ones(1, np); ones(1, np)];     % vị trí chân nếu đúng thiết kế
[R2, t2] = kabsch2(nom(1:2,:), meas);
Cor = [R2 zeros(2,1) t2; 0 0 1 0; 0 0 0 1];               % hiệu chỉnh trong mặt x_E-y_E
ETc_est = Cor * ETc;
Bn = transl_rotz([P.upcam.sig_body*randn(2,1); 0], P.upcam.sig_body_th*randn);   % nhiễu đo viền thân
body = Bn * ETc_act * [c.pins; -c.len*ones(1, np); ones(1, np)];                  % chân suy từ thân
info.resid = sqrt(sum((meas - body(1:2,:)).^2, 1));
info.reject = max(info.resid) > P.upcam.bent_tol;
end

function [R, t] = kabsch2(A, B)
% khớp cứng 2D: B ~ R*A + t
ma = mean(A, 2); mb = mean(B, 2);
H = (A - ma)*(B - mb).';
[U, ~, V] = svd(H);
d = sign(det(V*U.')); if d == 0, d = 1; end
R = V*diag([1 d])*U.';
t = mb - R*ma;
end
