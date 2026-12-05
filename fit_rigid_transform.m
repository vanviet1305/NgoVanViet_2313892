function [R, t, rms] = fit_rigid_transform(Pc, Pb)
% FIT_RIGID_TRANSFORM  Tìm R, t tối ưu sao cho  Pb_k ~ R*Pc_k + t   (bình phương tối thiểu)
%   Pc, Pb : 3xN cặp điểm (trong hệ camera / hệ base), N >= 3, không thẳng hàng
%   Phương pháp SVD (Arun 1987 / Kabsch):
%     1) trừ trọng tâm   2) H = sum (Pc_k - c_c)(Pb_k - c_b)^T   3) H = U S V^T
%     4) R = V diag(1, 1, det(V U^T)) U^T     5) t = c_b - R c_c
cc = mean(Pc, 2);  cb = mean(Pb, 2);
H = (Pc - cc) * (Pb - cb)';
[U, ~, V] = svd(H);
D = diag([1, 1, sign(det(V*U'))]);       % đảm bảo det(R) = +1 (phép quay, không phải phản xạ)
R = V*D*U';
t = cb - R*cc;
res = Pb - (R*Pc + t);
rms = sqrt(mean(sum(res.^2, 1)));
end
