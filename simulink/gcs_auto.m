function out = gcs_auto(v, t)
%GCS_AUTO  자율운항 GCS — 위성지도 위 항적 · 선체 · 선수방향 · 현재 모드, 실시간 제어 플롯 넷
%
%   gcs_auto(v, t)          모델 GCS_Log/GcsCall 이 매 스텝 부른다 (v 순서는 gcs_tags.m)
%   gcs_auto('init', mdl)   InitFcn 이 첫 스텝 전에 창을 세운다 (지도 타일 받는 동안 모델이 멎지 않게)
%   S = gcs_auto('result')  기록 · RMS (StopFcn 이 쓴다)
%
%   화면
%     왼쪽    위성지도 — 코스 지점 · 경로 · 가상경계선 · 항적 · 선체(선수 방향선) · 목표점
%             위에 현재 상태(Stateflow 상태 이름) · 구간 · 경과 시간
%     오른쪽  D4 선수각 psi_cmd vs psi [deg]       D5 전후속도 u_cmd vs u [m/s]
%             D6 횡속도 v_cmd vs v [m/s]            D7 위치 x_cmd vs x · y_cmd vs y [m]
%             각 그래프 제목에 요구조건 구간의 RMS 를 주행 중에 갱신한다
%   RMS 를 재는 구간 (요구조건 4-D-2)
%     D4 · D5  항로추종 · 접근 · 선회 · 장애물 모드에서, 상태가 바뀐 뒤 3 초를 뺀 정상 구간
%     D6       옆걸음 (DockIn · DockOut)
%     D7       위치유지 (WP1Hold · WP2Hold · DockStay)

persistent G
if nargin == 0, out = []; if ~isempty(G) && isvalid(G.fig), out = G.fig; end, return, end
if ischar(v) || isstring(v)
    switch char(v)
        case 'init',   G = build();  out = G.fig;
        case 'result', out = result(G);
    end
    return
end
out = 1;
if isempty(G), G = build(); end
v = double(v(:)).';
if v(18) < 0.5, return, end                      % 센서가 들어오기 전
G.n = G.n + 1;
if G.n > size(G.D, 1), G.D(end + 6000, 1) = 0; end
G.D(G.n, :) = [t, v];
if v(17) ~= G.sidPrev, G.tSid = t; G.sidPrev = v(17); end
G.ok(G.n) = (t - G.tSid) > 3;                    % 상태가 바뀐 뒤 3 초는 과도 구간
if ~G.on || ~isvalid(G.fig), return, end
if t - G.tDraw < G.every, return, end
G.tDraw = t;
draw(G, v, t);
end

% =====================================================================
function G = build()
G.on    = logical(B('animate', 1));
G.every = B('animate_every', 0.5);
G.win   = B('gcs_window', 120);
G.lat0  = B('lat0', 35.1862095);  G.lon0 = B('lon0', 128.5665903);
[G.dLat, G.dLon] = deg_per_m(G.lat0);
G.D = zeros(20000, 1 + numel(gcs_tags()));
G.ok = false(20000, 1);
G.n = 0;  G.tDraw = -inf;  G.sidPrev = -1;  G.tSid = 0;
G.fig = [];
if ~G.on, return, end
old = findall(0, 'Tag', 'TP_auto_gcs');  delete(old);
scr = get(0, 'ScreenSize');
w = min(1600, scr(3) - 40);  h = min(900, scr(4) - 100);
G.fig = figure('Name', 'TP_auto GCS — KABOAT 종합임무 (해양누리공원)', 'NumberTitle', 'off', ...
               'Tag', 'TP_auto_gcs', 'Color', 'w', 'Position', [scr(3) - w - 10, 50, w, h]);
%  위성지도
G.gx = geoaxes(G.fig, 'Position', [0.05 0.07 0.45 0.80]);
G.basemap = 'none';
for b = {B('basemap_name', 'satellite'), 'satellite', 'topographic', 'streets-light', 'none'}
    try, geobasemap(G.gx, b{1}); drawnow; G.basemap = b{1}; break, catch, end
end
hold(G.gx, 'on');
vw = B('gcs_view', [-60 45 -95 30]);
[la, lo] = ll(G, vw(1:2), vw(3:4));
geolimits(G.gx, la, lo);
G.gx.LatitudeLabel.String = '';  G.gx.LongitudeLabel.String = '';
%  코스 — 게이트 · WP 링 · 도크 · 탐색 부표 · 장애물 경로 · 가상경계선
gne = B('GATE_NE', zeros(0, 2));
for k = 1:size(gne, 1)
    [a1, o1] = ll(G, gne(k, 1), gne(k, 2) + 4.5);  [a2, o2] = ll(G, gne(k, 1), gne(k, 2) - 4.5);
    geoplot(G.gx, a1, o1, 'o', 'MarkerFaceColor', 'r', 'MarkerEdgeColor', 'w', 'MarkerSize', 6);
    geoplot(G.gx, a2, o2, 'o', 'MarkerFaceColor', 'g', 'MarkerEdgeColor', 'w', 'MarkerSize', 6);
end
th = linspace(0, 2*pi, 60);
for wp = {B('WP1_NE', [10 0]), B('WP2_NE', [-14 -20])}
    [a, o] = ll(G, wp{1}(1) + 5*cos(th), wp{1}(2) + 5*sin(th));
    geoplot(G.gx, a, o, '-', 'Color', [1 0.6 0.15], 'LineWidth', 1.5);
end
bay = B('BAY_E', [-8.6 0 8.6]);
[a, o] = ll(G, [22.5 29.8 29.8 22.5], [-13.2 -13.2 13.2 13.2]);
geoplot(G.gx, a, o, '-', 'Color', [0.3 0.4 1], 'LineWidth', 2);
for k = 1:3
    [a, o] = ll(G, [22.5 29.8], bay(k) + [4.3 4.3]); geoplot(G.gx, a, o, '-', 'Color', [0.3 0.4 1]);
end
snc = B('SEARCH_NEC', zeros(0, 3));
cmap = containers.Map({1, 2, 5}, {[1 0.1 0.1], [0.1 0.8 0.2], [1 0.9 0.1]});
for k = 1:size(snc, 1)
    [a, o] = ll(G, snc(k, 1), snc(k, 2));
    geoplot(G.gx, a, o, 'o', 'MarkerFaceColor', cmap(snc(k, 3)), 'MarkerEdgeColor', 'w', 'MarkerSize', 8);
    [a, o] = ll(G, snc(k, 1) + 5*cos(th), snc(k, 2) + 5*sin(th));
    geoplot(G.gx, a, o, ':', 'Color', cmap(snc(k, 3)));
end
gf = B('GEOFENCE', [-46 -8 -70 -30]);
[a, o] = ll(G, gf([1 2 2 1 1]), gf([3 3 4 4 3]));
geoplot(G.gx, a, o, '-', 'Color', [1 0.15 0.15], 'LineWidth', 1.5);
obs = B('OBS_NE', zeros(0, 2));
[a, o] = ll(G, obs(:, 1), obs(:, 2));
geoplot(G.gx, a, o, '--', 'Color', [1 1 1], 'LineWidth', 1);
G.hTrail = geoplot(G.gx, NaN, NaN, '-', 'Color', [1 0.9 0.1], 'LineWidth', 2);
G.hHull  = geoplot(G.gx, NaN, NaN, '-', 'Color', [0.1 0.95 1], 'LineWidth', 2.2);
G.hHead  = geoplot(G.gx, NaN, NaN, '-', 'Color', [1 0.2 0.2], 'LineWidth', 2);
G.hTgt   = geoplot(G.gx, NaN, NaN, 'x', 'Color', [1 0.3 1], 'MarkerSize', 12, 'LineWidth', 2.5);
G.hTitle = annotation(G.fig, 'textbox', [0.05 0.89 0.45 0.10], 'String', '대기', ...
    'FontSize', 15, 'FontWeight', 'bold', 'EdgeColor', 'none', 'Interpreter', 'none');
%  실시간 플롯 넷
ttl = {'D4 선수각 [deg]', 'D5 전후속도 u [m/s]', 'D6 횡속도 v [m/s]', 'D7 위치 [m]'};
for k = 1:4
    G.ax(k) = axes(G.fig, 'Position', [0.57 0.77 - (k-1)*0.235 0.41 0.17]); %#ok<LAXES>
    hold(G.ax(k), 'on'); grid(G.ax(k), 'on'); box(G.ax(k), 'on');
    title(G.ax(k), ttl{k}, 'FontSize', 10);
end
G.hPsiC = plot(G.ax(1), NaN, NaN, 'r--', 'LineWidth', 1.3);  G.hPsi = plot(G.ax(1), NaN, NaN, 'b-', 'LineWidth', 1.3);
G.hUC   = plot(G.ax(2), NaN, NaN, 'r--', 'LineWidth', 1.3);  G.hU   = plot(G.ax(2), NaN, NaN, 'b-', 'LineWidth', 1.3);
G.hVC   = plot(G.ax(3), NaN, NaN, 'r--', 'LineWidth', 1.3);  G.hV   = plot(G.ax(3), NaN, NaN, 'b-', 'LineWidth', 1.3);
G.hXC   = plot(G.ax(4), NaN, NaN, 'r--', 'LineWidth', 1.1);  G.hX   = plot(G.ax(4), NaN, NaN, 'b-', 'LineWidth', 1.3);
G.hYC   = plot(G.ax(4), NaN, NaN, 'm--', 'LineWidth', 1.1);  G.hY   = plot(G.ax(4), NaN, NaN, 'g-', 'LineWidth', 1.3);
legend(G.ax(1), {'\psi_{cmd}', '\psi'}, 'Location', 'northwest', 'FontSize', 8);
legend(G.ax(2), {'u_{cmd}', 'u'}, 'Location', 'northwest', 'FontSize', 8);
legend(G.ax(3), {'v_{cmd}', 'v'}, 'Location', 'northwest', 'FontSize', 8);
legend(G.ax(4), {'x_{cmd}(북)', 'x', 'y_{cmd}(동)', 'y'}, 'Location', 'northwest', 'FontSize', 8);
xlabel(G.ax(4), '시간 [s]');
set(findall(G.fig, '-property', 'FontName'), 'FontName', 'Malgun Gothic');   % 한글 글꼴 (기본 글꼴은 한글이 네모로 깨짐)
drawnow;
end

% =====================================================================
function draw(G, v, t)
D = G.D(1:G.n, :);  T = D(:, 1);
[a, o] = ll(G, D(:, 2), D(:, 3));
set(G.hTrail, 'LatitudeData', a, 'LongitudeData', o);
Lh = 2.45*2.5;  Bh = 1.23*2.5;                   % 선체 (2.5 배 확대)
bx = Lh*[-1 -1 0.45 1 0.45 -1];  by = Bh*[1 -1 -1 0 1 1];
c = cos(v(3)); s = sin(v(3));
[a, o] = ll(G, v(1) + bx*c - by*s, v(2) + bx*s + by*c);
set(G.hHull, 'LatitudeData', a, 'LongitudeData', o);
[a, o] = ll(G, v(1) + [0 2.2*Lh]*c, v(2) + [0 2.2*Lh]*s);
set(G.hHead, 'LatitudeData', a, 'LongitudeData', o);
[a, o] = ll(G, v(13), v(14));
set(G.hTgt, 'LatitudeData', a, 'LongitudeData', o);
set(G.hTitle, 'String', sprintf('%s   |   구간 %d %s   |   t = %5.1f s\n선수각 %+6.1f°  속력 %.2f m/s  추력 L %+4.0f R %+4.0f B %+4.0f N', ...
    state_name(v(17)), v(16), seg_name(v(16)), t, v(3)*180/pi, hypot(v(4), v(5)), v(7), v(8), v(9)));
i0 = find(T >= t - G.win, 1);  E = D(i0:end, :);  TT = E(:, 1);
wr = @(x) atan2(sin(x), cos(x))*180/pi;
ps = wr(E(:, 4)); pc = wr(E(:, 11));
ps([false; abs(diff(ps)) > 180]) = NaN;  pc([false; abs(diff(pc)) > 180]) = NaN;
set(G.hPsi, 'XData', TT, 'YData', ps);  set(G.hPsiC, 'XData', TT, 'YData', pc);
set(G.hU, 'XData', TT, 'YData', E(:, 5)); set(G.hUC, 'XData', TT, 'YData', E(:, 12));
set(G.hV, 'XData', TT, 'YData', E(:, 6)); set(G.hVC, 'XData', TT, 'YData', E(:, 13));
set(G.hX, 'XData', TT, 'YData', E(:, 2)); set(G.hXC, 'XData', TT, 'YData', E(:, 14));
set(G.hY, 'XData', TT, 'YData', E(:, 3)); set(G.hYC, 'XData', TT, 'YData', E(:, 15));
R = rms_all(G);
title(G.ax(1), sprintf('D4 선수각 [deg]   RMS %.2f° (기준 ≤ 5)', R.psi), 'FontSize', 10);
title(G.ax(2), sprintf('D5 전후속도 u [m/s]   RMS %.3f (기준 ≤ 0.2)', R.u), 'FontSize', 10);
title(G.ax(3), sprintf('D6 횡속도 v [m/s]   옆걸음 RMS %.3f (기준 ≤ 0.15)', R.v), 'FontSize', 10);
title(G.ax(4), sprintf('D7 위치 [m]   위치유지 RMS %.2f (기준 ≤ 1.0)', R.pos), 'FontSize', 10);
te = 20*ceil(max(t, 1)/20);  xl = [max(0, te - G.win), te];
if ~isequal(get(G.ax(1), 'XLim'), xl), set(G.ax, 'XLim', xl); end
drawnow limitrate;
end

function R = rms_all(G)
D = G.D(1:G.n, :);  ok = G.ok(1:G.n);
md = D(:, 16);  sid = D(:, 18);
e_psi = atan2(sin(D(:, 11) - D(:, 4)), cos(D(:, 11) - D(:, 4)))*180/pi;
%  정상상태 — 명령이 변하는 중(선수각 명령 > 3 deg/s, 속도 명령 > 0.1 m/s^2, 1 초 평균)인 순간을 뺀다
dt = max(median(diff(D(:, 1))), 1e-3);  w = max(1, round(1/dt));
rp = abs(movmean([0; atan2(sin(diff(D(:, 11))), cos(diff(D(:, 11))))]/dt, w))*180/pi;
ru = abs(movmean([0; diff(D(:, 12))]/dt, w));
k1  = ok & ismember(md, [1 2 5 6]) & rp < 3;
k1u = ok & ismember(md, [1 2 5 6]) & ru < 0.1;
k2 = ok & ismember(sid, [7 9]);
k3 = ok & ismember(sid, [3 8 14]);
R.psi = rmsk(e_psi, k1);
R.u   = rmsk(D(:, 12) - D(:, 5), k1u);
R.v   = rmsk(D(:, 13) - D(:, 6), k2);
R.pos = rmsk(hypot(D(:, 14) - D(:, 2), D(:, 15) - D(:, 3)), k3);
end

function r = rmsk(x, k)
if any(k), r = sqrt(mean(x(k).^2)); else, r = NaN; end
end

function S = result(G)
S = struct('n', 0);
if isempty(G) || G.n < 2, return, end
S.n = G.n;  S.D = G.D(1:G.n, :);  S.ok = G.ok(1:G.n);  S.rms = rms_all(G);
if isfield(G, 'basemap'), S.basemap = G.basemap; end
end

% =====================================================================
function s = state_name(sid)
names = {'Gates', 'WP1Go', 'WP1Hold', 'DockLook', 'DockId', 'DockAlign', 'DockIn', 'DockStay', ...
         'DockOut', 'SearchGo', 'SearchLook', 'SearchCircle', 'WP2Go', 'WP2Hold', 'Obstacle', 'Goal', 'Done', 'DockExit', 'DockVia', 'WP2Via', 'ObsEntry', 'ObsDetour', 'ScanGo', 'ScanSpin', 'BuoyGo', 'BuoyOrbit'};
if sid >= 1 && sid <= numel(names), s = names{round(sid)}; else, s = 'Wait'; end
end

function s = seg_name(seg)
names = {'항로추종', '위치유지 WP1', '도킹', '탐색', '위치유지 WP2', '장애물회피', '종료 게이트'};
if seg >= 1 && seg <= 7, s = names{round(seg)}; else, s = '출발 대기'; end
end

function [lat, lon] = ll(G, x_n, y_n)
lat = G.lat0 + x_n*G.dLat;  lon = G.lon0 + y_n*G.dLon;
end

function [dLat, dLon] = deg_per_m(lat0)
a = 6378137.0;  f = 1/298.257223563;  e2 = f*(2 - f);
W = 1 - e2*sind(lat0)^2;
dLat = rad2deg(1/(a*(1 - e2)/W^1.5));
dLon = rad2deg(1/(a/sqrt(W)*cosd(lat0)));
end

function val = B(nm, def)
val = def;
try
    if evalin('base', sprintf('exist(''%s'',''var'')', nm)) == 1, val = evalin('base', nm); end
catch
end
end
