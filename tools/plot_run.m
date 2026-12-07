function plot_run(f, out)
%PLOT_RUN  logs/run_*.mat 하나를 그림 두 장으로 — 코스 위 항적, 명령 대비 실제
%   plot_run                      가장 최근 기록
%   plot_run('logs/run_x.mat')    지정한 기록.  그림은 같은 이름의 _track.png · _plots.png
root = fileparts(fileparts(mfilename('fullpath')));
if nargin < 1 || isempty(f)
    d = dir(fullfile(root, 'logs', 'run_*.mat'));
    [~, i] = max([d.datenum]);  f = fullfile(d(i).folder, d(i).name);
end
if nargin < 2, out = erase(f, '.mat'); end
evalin('base', 'run(''setup.m'')');
B = @(v) evalin('base', v);
L = load(f);  D = L.S.D;  tg = gcs_tags();
c = @(nm) D(:, 1 + find(strcmp(tg, nm)));
t = D(:, 1);  x = c('x_n');  y = c('y_n');  sid = c('sid');

fig = figure('Visible', 'off', 'Position', [0 0 1300 1000], 'Color', 'w');
set(fig, 'DefaultAxesFontName', 'Malgun Gothic', 'DefaultTextFontName', 'Malgun Gothic');
ax = axes(fig); hold(ax, 'on'); axis(ax, 'equal'); grid(ax, 'on');
P = @(n, e, varargin) plot(ax, e, n, varargin{:});      % 가로 동, 세로 북
g = B('GATE_NE');
P(g(:, 1), g(:, 2) + 4.5, 'ro', 'MarkerFaceColor', 'r');  P(g(:, 1), g(:, 2) - 4.5, 'go', 'MarkerFaceColor', 'g');
th = linspace(0, 2*pi, 60);
for w = {B('WP1_NE'), B('WP2_NE')}
    P(w{1}(1), w{1}(2), 'o', 'Color', [1 .5 0], 'MarkerFaceColor', [1 .5 0]);
    P(w{1}(1) + 5*cos(th), w{1}(2) + 5*sin(th), '-', 'Color', [1 .5 0]);
end
P([22.5 29.8 29.8 22.5], [-13.2 -13.2 13.2 13.2], 'b-', 'LineWidth', 2);
for e = [-12.9 -4.3 4.3 12.9], P([22.5 29.8], [e e], 'b-', 'LineWidth', 2); end
s = B('SEARCH_NEC');  cc = {[1 0 0], [0 .7 0], [], [], [.9 .8 0]};
for k = 1:3
    P(s(k, 1), s(k, 2), 'o', 'MarkerFaceColor', cc{s(k, 3)}, 'Color', 'k', 'MarkerSize', 8);
    P(s(k, 1) + 5*cos(th), s(k, 2) + 5*sin(th), ':', 'Color', cc{s(k, 3)});
end
gf = B('GEOFENCE');  P(gf([1 2 2 1 1]), gf([3 3 4 4 3]), 'r-', 'LineWidth', 1.5);
br = [-34 -33.5; -44 -20.5; -54 -33.5; -64 -20.5];
for k = 1:4, P(br(k, 2) + [-11 11], br(k, 1)*[1 1], '-', 'Color', [.8 .7 0], 'LineWidth', 4); end
dm = [-34 -11; -44 -43; -54 -11; -64 -43; -31.8 -26; -31.8 -40; -49 -44.8; -59 -10.2; -67.5 -14];
P(dm(:, 2), dm(:, 1), 'o', 'Color', [.5 .5 .5], 'MarkerSize', 9);
og = B('OBS_GOAL');  P(og(1), og(2), 'kp', 'MarkerSize', 14, 'MarkerFaceColor', 'k');   % 장애물 구간 최종점
scatter(ax, y, x, 6, sid, 'filled');  colormap(ax, turbo(23)); clim(ax, [-0.5 22.5]); cb = colorbar(ax); cb.Label.String = 'sid';
xlabel(ax, '동 [m]'); ylabel(ax, '북 [m]');
[~, fn] = fileparts(f);
title(ax, sprintf('%s — 항적 (색 = Stateflow 상태 sid)', fn), 'FontSize', 9, 'Interpreter', 'none');
exportgraphics(fig, [out '_track.png'], 'Resolution', 90);  close(fig);

fig = figure('Visible', 'off', 'Position', [0 0 1300 1100], 'Color', 'w');
set(fig, 'DefaultAxesFontName', 'Malgun Gothic', 'DefaultTextFontName', 'Malgun Gothic');
wr = @(a) atan2(sin(a), cos(a))*180/pi;
ax = subplot(5, 1, 1, 'Parent', fig); plot(ax, t, wr(c('psi_ref')), 'r--', t, wr(c('psi')), 'b'); ylabel(ax, '\psi [deg]'); grid(ax, 'on');
ax = subplot(5, 1, 2, 'Parent', fig); plot(ax, t, c('u_ref'), 'r--', t, c('u'), 'b'); ylabel(ax, 'u [m/s]'); grid(ax, 'on');
ax = subplot(5, 1, 3, 'Parent', fig); plot(ax, t, c('v_ref'), 'r--', t, c('v'), 'b'); ylabel(ax, 'v [m/s]'); grid(ax, 'on');
ax = subplot(5, 1, 4, 'Parent', fig); plot(ax, t, c('FL'), t, c('FR'), t, c('FB')); ylabel(ax, 'F [N]'); legend(ax, 'L', 'R', 'B'); grid(ax, 'on');
ax = subplot(5, 1, 5, 'Parent', fig); plot(ax, t, sid, 'k', t, c('obs_d'), 'm'); ylim(ax, [0 20]); ylabel(ax, 'sid / obs_d'); grid(ax, 'on');
xlabel(ax, 't [s]');
exportgraphics(fig, [out '_plots.png'], 'Resolution', 80);  close(fig);
fprintf('그림 : %s_track.png, %s_plots.png\n', out, out);
end
