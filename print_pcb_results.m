function s = print_pcb_results(R, P)
% PRINT_PCB_RESULTS  Bảng chỉ số đánh giá của trạm (robot 6 bậc)
M = P.pcb_model; L = {};
nc = numel(M.comp); nb = R.nb;
if P.pcb.err.on || P.tray.err.on
    L{end+1} = sprintf('(0) Điều kiện THỰC TẾ: mạch dừng lệch ±%.0f mm/±%.0f°, lỗ lệch σ = %.0f µm,', ...
        1e3*P.pcb.err.dxy, rad2deg(P.pcb.err.dth), 1e6*P.pcb.hole_sig);
    L{end+1} = sprintf('    linh kiện lệch trên khay ±%.0f mm/±%.0f°, chân cong %.0f%%', ...
        1e3*P.tray.err.dxy, rad2deg(P.tray.err.dth), 100*P.tray.err.p_bent);
    L{end+1} = sprintf('    sai số định vị mạch lớn nhất: %.1f µm, %.3f°', 1e6*max(R.loc_err(1,:)), rad2deg(max(abs(R.loc_err(2,:)))));
else
    L{end+1} = '(0) Điều kiện LÝ TƯỞNG: mạch và linh kiện nằm đúng vị trí danh định';
end
if isfield(P, 'cal') && ~isempty(P.cal) && isfield(P.cal, 'dt')
    L{end+1} = sprintf('    hiệu chuẩn: TCP còn %.0f µm; camera trên/khay/nhìn lên còn %.0f/%.0f/%.0f µm', ...
        1e6*norm(P.cal.dt), 1e6*P.cal.cam_err);
end
L{end+1} = sprintf('(1) Cắm đạt: %d/%d (%.0f%%), đạt ngay lần đầu: %.0f%%, mạch NG: %d/%d', ...
    R.n_ok, nb*nc, 100*R.rate, 100*R.fpy, R.n_ng, nb);
L{end+1} = sprintf('    loại do chân cong: %d, loại do kẹt: %d, số vị trí phải cắm lại: %d, vị trí bỏ do mạch NG: %d', ...
    R.n_bent, R.n_jamrej, R.n_retry, R.n_skip);
L{end+1} = sprintf('    %-4s %-5s %10s %8s %6s %7s %s', 'LK', 'kiểu', 'e_max(µm)', 'c(µm)', 'lại', 'F(N)', 'KQ');
for i = 1:nc
    r = R.res(:,i); c = M.comp(i);                           % giá trị xấu nhất qua các mạch
    L{end+1} = sprintf('    %-4s %-5s %10.1f %8.0f %6d %7.1f %s', c.ref, ternary(c.type == 'V', 'đứng', 'ngang'), ...
        1e6*max([r.e_max]), 1e6*c.c, max([r.tries]), max([r.F_max]), ternary(all([r.ok]), 'ĐẠT', 'KHÔNG'));
end
L{end+1} = sprintf('(2) Chu kỳ 1 mạch: %.1f s, takt %.1f s/mạch, năng suất %.0f mạch/giờ', R.t_cycle, R.takt, R.thr);
for j = 1:numel(R.cat_name)
    L{end+1} = sprintf('      %-30s %6.1f s', R.cat_name{j}, R.t_cat(j)/nb);
end
L{end+1} = sprintf('(3) Khoảng cách va chạm min: %.1f mm (>= %.0f mm), %d lần dùng điểm trung gian', ...
    1e3*R.dcoll_min, 1e3*P.coll.margin, R.n_via);
L{end+1} = sprintf('(4) Vận tốc khớp lớn nhất / giới hạn: %.0f%%; giới hạn khớp: %s', 100*max(R.use_v), ternary(R.qlim_ok, 'đạt', 'VI PHẠM'));
L{end+1} = sprintf('(5) Lực cắm lớn nhất: %.1f N', R.F_max);
s = sprintf('%s\n', L{:});
if nargout == 0, fprintf('%s', s); end
end

function r = ternary(c, a, b)
if c, r = a; else, r = b; end
end
