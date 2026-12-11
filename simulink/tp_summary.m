function S = tp_summary(S)
%TP_SUMMARY  기록 S.D ([t, gcs_tags 순서]) 에서 상태 전이 · 구간 시각 · 판정 · RMS 를 뽑아 찍는다
%   tp_auto_stop 이 부르고, 저장된 logs/run_*.mat 을 다시 볼 때도 쓴다 :
%     load logs/run_xxx.mat;  tp_summary(S);
D = S.D;  t = D(:, 1);
col = @(nm) 1 + find(strcmp(gcs_tags(), nm));
x = D(:, col('x_n'));  y = D(:, col('y_n'));  sid = D(:, col('sid'));  seg = D(:, col('seg'));
spd = hypot(D(:, col('u')), D(:, col('v')));
names = {'Gates', 'WP1Go', 'WP1Hold', 'DockLook', 'DockId', 'DockAlign', 'DockIn', 'DockStay', ...
         'DockOut', 'SearchGo', 'SearchLook', 'SearchCircle', 'WP2Go', 'WP2Hold', 'Obstacle', 'Goal', 'Done', 'DockExit', 'DockVia', 'WP2Via', 'ObsEntry', 'ObsDetour', 'ScanGo', 'ScanSpin', 'BuoyGo', 'BuoyOrbit'};
nm = @(s) stname(names, s);
ch = [1; find(diff(sid) ~= 0) + 1];
S.trans = cell(numel(ch), 3);
fprintf('\n=== 주행 요약 ===\n상태 전이 (C1 — 임무 사슬 순서)\n');
for k = 1:numel(ch)
    i = ch(k);
    S.trans(k, :) = {t(i), nm(sid(i)), seg(i)};
    fprintf('  %7.1f s  %-13s 구간 %d\n', t(i), nm(sid(i)), seg(i));
end
i1 = find(seg >= 1, 1);
S.t_start = NaN; S.t_done = NaN;
if ~isempty(i1), S.t_start = t(i1); end
iD = find(sid == 17, 1);
if ~isempty(iD), S.t_done = t(iD); end
fprintf('출발 %.1f s, 완주 %.1f s → 주행 시간 %.1f s\n', S.t_start, S.t_done, S.t_done - S.t_start);
%  위치유지 판정 (요구조건 3-2 : 5 m 안 · 0.1 m/s 이하 · 5 초)
wps = {'WP1', evalin('base', 'WP1_NE'); 'WP2', evalin('base', 'WP2_NE')};
for k = 1:2
    d = hypot(x - wps{k, 2}(1), y - wps{k, 2}(2));
    in = d <= 5 & spd <= 0.1;
    run = 0; best = 0;
    for i = 2:numel(t)
        if in(i), run = run + (t(i) - t(i-1)); else, run = 0; end
        best = max(best, run);
    end
    verdict = '미달';
    if best >= 5, verdict = '성공'; end
    fprintf('%s : 최소 거리 %.2f m, 5 m 안 · 0.1 m/s 이하 연속 최대 %.1f s → %s\n', wps{k, 1}, ...
            min(d), best, verdict);
    S.(['hold_' wps{k, 1}]) = best;
end
%  옆걸음 도킹 (B3) — DockIn 구간
kIn = sid == 7;
if any(kIn)
    psi = D(:, col('psi'));  tp = evalin('base', 'DOCK_PSI');
    epsi = abs(atan2(sin(psi(kIn) - tp), cos(psi(kIn) - tp)))*180/pi;
    uu = abs(D(kIn, col('u')));  vv = abs(D(kIn, col('v')));  tt = t(kIn);
    dtv = sum(diff(tt).*(vv(2:end) > 0.3));
    fprintf('옆걸음 도킹 : 자세오차 최대 %.1f° (≤5), |u| 최대 %.2f (≤0.25), |v|>0.3 인 시간 %.1f s (≥2)\n', ...
            max(epsi), max(uu), dtv);
    S.dock = [max(epsi) max(uu) dtv];
    fprintf('고른 베이 : %d (1 서 · 2 가운데 · 3 동),  끝 위치 북 %.1f 동 %.1f\n', ...
            D(find(kIn, 1, 'last'), col('bay')), x(find(kIn, 1, 'last')), y(find(kIn, 1, 'last')));
end
%  가상경계선
gf = evalin('base', 'GEOFENCE');
kO = seg >= 6;
inside = x >= gf(1) & x <= gf(2) & y >= gf(3) & y <= gf(4);
fprintf('장애물 구간 경계 안 비율 (구간 6·7) : %.1f %%\n', 100*mean(inside(kO & y < -30 & y > -70)));
if isfield(S, 'rms')
    fprintf('RMS : 선수각 %.2f° · u %.3f m/s · v(옆걸음) %.3f m/s · 위치(유지) %.2f m\n', ...
            S.rms.psi, S.rms.u, S.rms.v, S.rms.pos);
end
end

function o = stname(names, s)
if s >= 1 && s <= numel(names), o = names{round(s)}; else, o = 'Wait'; end
end
