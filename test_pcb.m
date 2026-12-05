% TEST_PCB  Kiểm chứng các khối tính toán của robot 6 bậc
clear; clc;
P = station_params(); M = P.pcb_model; T0 = transl_rotz(P.pcb.origin, P.pcb.rot);
% 1) FK(IK(T)) = T với 300 tư thế ngẫu nhiên trong vùng làm việc
emax = 0; nsol = 0;
for k = 1:300
    q = P.qmin + (P.qmax - P.qmin).*rand(6,1); q(3) = -deg2rad(20 + 120*rand);
    T = fk_robot(q, P); [Q, ok] = ik_robot6(T, P);
    for s = find(ok), emax = max(emax, norm(fk_robot(Q(:,s), P) - T, 'fro')); end
    nsol = nsol + sum(ok);
end
fprintf('IK giải tích: trung bình %.1f nghiệm/tư thế, max ||FK(IK(T)) - T|| = %.1e\n', nsol/300, emax);
% 2) det J (số) so với công thức đóng
q = deg2rad([20; 40; -90; 30; 60; 10]); J = jacobian6(q, P);
c = cos(q); s = sin(q); s234 = sin(q(2) + q(3) + q(4));
dF = P.a2*P.a3*s(3)*s(5)*(P.a1 + P.a2*c(2) + P.a3*cos(q(2) + q(3)) + P.d5*s234);
fprintf('det J số = %.6f, công thức đóng = %.6f\n', det(J), dF);
% 3) IK tại tư thế gắp và cắm của từng linh kiện
B = env_boxes(P, T0); Tg = comp_targets6(P, T0); qh = ik_pick6([1 0 0 P.home(1); 0 -1 0 P.home(2); 0 0 -1 P.home(3); 0 0 0 1], P, P.q_ref0);
for i = 1:numel(M.comp)
    [qi, ok] = ik_pick6(Tg(i).T_ins, P, qh, B);
    [qp, okp] = ik_pick6(Tg(i).T_pick, P, qh, B);
    [~, Ts] = fk_robot(qi, P);
    fprintf('%s (%s): IK cắm %d, IK gắp %d | det J = %+.4f | sin(θ5) = %+.2f | d_va chạm = %.1f mm\n', M.comp(i).ref, ...
        M.comp(i).type, ok, okp, det(jacobian6(qi, P)), sin(qi(5)), 1e3*collision_check(qi, P, B));
end
% 4) định vị mạch
[~, info] = locate_pcb(P, T0 * transl_rotz([0.002; -0.001; 0], deg2rad(3)));
fprintf('Định vị mạch lệch (2, -1) mm, 3°: sai số %.1f µm, %.4f°\n', 1e6*info.err, rad2deg(info.err_th));
