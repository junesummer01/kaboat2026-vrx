function gcs_video(f, out, fps)
% gcs_video  기록(.mat)을 GCS 에 다시 재생해 실시간 속도 mp4 로 저장
%   gcs_video('logs/run_xxx.mat', 'gcs_replay.mp4', 5)
if nargin < 3, fps = 5; end
root = fileparts(fileparts(mfilename('fullpath')));
addpath(root, fullfile(root, 'simulink'));
evalin('base', sprintf('run(''%s'')', fullfile(root, 'setup.m')));
assignin('base', 'animate', 1);  assignin('base', 'animate_every', 1 / fps);
L = load(f);  D = L.S.D;
fig = gcs_auto('init', 'TP_auto');
set(fig, 'Units', 'pixels', 'Position', [20 60 1600 900], 'WindowState', 'normal');
drawnow;
vw = VideoWriter(out, 'MPEG-4');  vw.FrameRate = fps;  vw.Quality = 90;
open(vw);
tNext = D(1, 1);
for i = 1:size(D, 1)
    gcs_auto(D(i, 2:end), D(i, 1));
    if D(i, 1) >= tNext
        drawnow;
        writeVideo(vw, getframe(fig));
        tNext = tNext + 1 / fps;
    end
end
for k = 1:3 * fps, writeVideo(vw, getframe(fig)); end   % 끝 화면 3 s
close(vw);  close(fig);
fprintf('GCS 재생 영상: %s (%.1f s 기록)\n', out, D(end, 1));
end
