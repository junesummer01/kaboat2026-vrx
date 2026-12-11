function R = eval_search(f, cw)
% eval_search  탐색 구간(구간 4) 선회를 실제 부표 위치 기준으로 채점한다 (채점 전용 — 제어에는 쓰지 않음)
%   R = eval_search('logs/run_xxx.mat')
%   R = eval_search(f, cw)   cw = 시계방향이어야 할 부표 비트 (1 빨강 2 초록 4 노랑) — 대화 명령으로 방향을 정했을 때
%   선회 상태(SearchCircle sid 12, BuoyOrbit sid 26)마다: 가장 가까운 실제 부표, 그 부표 기준 회전각,
%   평균·최소·최대 거리, 회전 방향이 규정(빨강·초록 시계, 노랑 반시계)과 맞는지
root = fileparts(fileparts(mfilename('fullpath')));
if nargin < 2, cw = 3; end                    % 규정: 빨강·초록 시계, 노랑 반시계
if nargin < 1 || isempty(f)
    d = dir(fullfile(root, 'logs', 'run_*.mat'));  [~, i] = max([d.datenum]);
    f = fullfile(d(i).folder, d(i).name);
end
evalin('base', sprintf('run(''%s'')', fullfile(root, 'setup.m')));
B = evalin('base', 'SEARCH_NEC');            % 실제 부표 [북 동 색]
L = load(f);  D = L.S.D;  tags = gcs_tags();
c = @(n) D(:, 1 + find(strcmp(tags, n)));
x = c('x_n');  y = c('y_n');  sid = c('sid');  t = D(:, 1);
on = sid == 12 | sid == 26;
e = diff([0; on; 0]);  s0 = find(e == 1);  s1 = find(e == -1) - 1;
names = containers.Map({1, 2, 5}, {'빨강', '초록', '노랑'});
R = struct('color', {}, 'turn_deg', {}, 'r_mean', {}, 'r_min', {}, 'r_max', {}, 'dir_ok', {}, 't', {});
fprintf('%s\n', f);
for k = 1:numel(s0)
    idx = s0(k):s1(k);
    mx = mean(x(idx));  my = mean(y(idx));
    [~, b] = min(hypot(B(:, 1) - mx, B(:, 2) - my));
    a = unwrap(atan2(y(idx) - B(b, 2), x(idx) - B(b, 1)));
    turn = rad2deg(a(end) - a(1));                 % + = 북→동 방향 (NED 에서 시계)
    r = hypot(x(idx) - B(b, 1), y(idx) - B(b, 2));
    q = find([1 2 5] == B(b, 3));                    % 1 빨강 2 초록 3 노랑
    want = 2*mod(floor(cw / 2^(q-1)), 2) - 1;        % +1 시계, -1 반시계
    R(end+1) = struct('color', names(B(b, 3)), 'turn_deg', turn, 'r_mean', mean(r), 'r_min', min(r), ...
                      'r_max', max(r), 'dir_ok', sign(turn) == want && abs(turn) >= 360, 't', t(idx(1))); %#ok<AGROW>
    fprintf('  %5.1f s  %s 부표 (%s 이어야 함)  회전 %+6.0f deg  거리 평균 %.2f · 최소 %.2f · 최대 %.2f m  %s\n', ...
            t(idx(1)), names(B(b, 3)), ifelse(want > 0, '시계', '반시계'), turn, mean(r), min(r), max(r), ...
            ifelse(R(end).dir_ok, '통과', '미달'));
end
end

function s = ifelse(c, a, b)
if c, s = a; else, s = b; end
end
