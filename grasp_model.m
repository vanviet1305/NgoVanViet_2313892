function [TE_pick, ETc_act, Dm] = grasp_model(P, c, T_slot, I, Etr, Ttcp)
% GRASP_MODEL  Camera khay đo tư thế linh kiện -> robot gắp theo giá trị đo -> 2 má kẹp song song
% ép linh kiện: quay về đúng hướng má kẹp và về giữa theo y_E; theo x_E còn lệch đúng bằng sai số đo.
%   TE_pick : tư thế TCP lúc gắp;  ETc_act: ^E T_C thực sau khi kẹp;  Dm: tư thế đo bởi camera khay
%   Etr  : sai số còn lại của hiệu chuẩn camera khay;  Ttcp: sai số TCP còn lại (TCP thật = TE_pick*Ttcp)
if nargin < 5, Etr = eye(4); end
if nargin < 6, Ttcp = eye(4); end
ETc = etc_of(c);
Dm = I.D * transl_rotz([P.traycam.sig_p*randn(2,1); 0], P.traycam.sig_th*randn);
TE_pick = (Etr * T_slot * Dm) / ETc;      % lệnh gắp theo giá trị camera đo (trong hệ robot)
E0 = (TE_pick * Ttcp) \ (T_slot * I.D);   % linh kiện thật trong hệ TCP thật trước khi má kẹp ép
ETc_act = ETc;                             % hướng: má kẹp ép thẳng hàng
ETc_act(1,4) = E0(1,4);                    % còn lệch dọc mặt má kẹp (x_E)
end
