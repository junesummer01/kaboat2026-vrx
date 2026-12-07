function gcs_replay(f, t_snap, out)
%GCS_REPLAY  저장된 기록을 GCS 창(gcs_auto)에 다시 흘려 t_snap 시점 화면을 PNG 로 남긴다
%   gcs_replay('docs/results/run_20261203_221808.mat', 455, 'docs/gcs/gcs_obstacle.png')
%   시뮬레이터 없이 돈다. 위성지도 타일을 받으려면 인터넷이 필요하다 (없으면 지도 없이 그린다)
root = fileparts(fileparts(mfilename('fullpath')));
addpath(root, fullfile(root, 'simulink'));
evalin('base', sprintf('run(''%s'')', fullfile(root, 'setup.m')));
assignin('base', 'animate', 1);  assignin('base', 'animate_every', 1.0);
L = load(f);  D = L.S.D;
fig = gcs_auto('init', 'TP_auto');
set(fig, 'Position', [0 0 1600 900]);
k = find(D(:, 1) <= t_snap, 1, 'last');
for i = 1:k
    gcs_auto(D(i, 2:end), D(i, 1));
end
set(findall(fig, '-property', 'FontName'), 'FontName', 'Malgun Gothic');   % batch 기본 글꼴은 한글이 깨진다
drawnow;
d = fileparts(out);  if ~isempty(d) && ~isfolder(d), mkdir(d); end
exportgraphics(fig, out, 'Resolution', 100);
fprintf('GCS 화면 (t = %.1f s) : %s\n', D(k, 1), out);
close(fig);
end
