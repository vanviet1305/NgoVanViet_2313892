function [path, ok, info] = plan_joint_path6(q0, Tf, P, B)
% PLAN_JOINT_PATH6  Quỹ đạo khớp bậc 5 từ q0 tới tư thế TCP Tf (4x4), có kiểm tra va chạm.
% Va chạm -> thêm điểm trung gian: nâng lên z_via, bay tới phía trên đích (đã đổi hướng), hạ xuống.
n = P.n; ok = false; info = struct('via', 0, 'dmin', nan, 'qf', []);
[qf, okik] = ik_pick6(Tf, P, q0, B);
info.qf = qf;
if ~okik, path = []; return; end
[T, C] = quintic_time(q0, zeros(n,1), qf, zeros(n,1), P, 0.4);
path.Cs = {C}; path.Ts = T;
d = path_clearance(path, P, B); info.dmin = d;
if d >= P.coll.margin, ok = true; return; end
T0 = fk_robot(q0, P);
for zv = P.coll.z_via
    T1 = T0; T1(3,4) = max(zv, T0(3,4));
    T2 = Tf; T2(3,4) = max(zv, Tf(3,4));
    [q1, ok1] = ik_pick6(T1, P, q0, B);
    [q2, ok2] = ik_pick6(T2, P, qf, B);
    if ~(ok1 && ok2), continue; end
    % hạ thẳng đứng từ z_via xuống đích qua các điểm nút (IK từng nút, giữ nhánh nghiệm liên tục)
    zs = linspace(T2(3,4), Tf(3,4), 4); qk = q2; Cs = {}; Ts = [];
    [Ta, Ca] = quintic_time(q0, zeros(n,1), q1, zeros(n,1), P, 0.3);
    [Tb, Cb] = quintic_time(q1, zeros(n,1), q2, zeros(n,1), P, 0.3);
    Cs = {Ca, Cb}; Ts = [Ta Tb]; ok3 = true;
    for m = 2:numel(zs)
        Tm = Tf; Tm(3,4) = zs(m);
        [qn, okn] = ik_pick6(Tm, P, qk, B);
        if ~okn || norm(qn - qk) > 1.0, ok3 = false; break; end
        [Tc, Cc] = quintic_time(qk, zeros(n,1), qn, zeros(n,1), P, 0.3);
        Cs{end+1} = Cc; Ts(end+1) = Tc; qk = qn; %#ok<AGROW>
    end
    if ~ok3, continue; end
    q3 = qk;
    cand.Cs = Cs; cand.Ts = Ts;
    d = path_clearance(cand, P, B);
    if d >= P.coll.margin
        path = cand; ok = true; info.via = zv; info.dmin = d; info.qf = q3; return;
    end
end
% Phương án cuối: đi qua tư thế chờ (home) rồi tới đích
Th = [1 0 0 P.home(1); 0 -1 0 P.home(2); 0 0 -1 max(P.home(3), P.coll.z_via(1)); 0 0 0 1];
[qh, okh] = ik_pick6(Th, P, q0, B);
if okh
    [Ta, Ca] = quintic_time(q0, zeros(n,1), qh, zeros(n,1), P, 0.3);
    [qf2, okf] = ik_pick6(Tf, P, qh, B);
    if okf
        [Tb, Cb] = quintic_time(qh, zeros(n,1), qf2, zeros(n,1), P, 0.3);
        cand.Cs = {Ca, Cb}; cand.Ts = [Ta Tb];
        d2 = path_clearance(cand, P, B);
        if d2 >= P.coll.margin
            path = cand; ok = true; info.via = Th(3,4); info.dmin = d2; info.qf = qf2; return;
        end
        d = max(d, d2);
    end
end
path = []; info.dmin = d;
end

function d = path_clearance(path, P, B)
d = inf;
for k = 1:numel(path.Ts)
    for t = linspace(0, path.Ts(k), 60)
        d = min(d, collision_check(quintic_eval(path.Cs{k}, t), P, B));
    end
end
end
