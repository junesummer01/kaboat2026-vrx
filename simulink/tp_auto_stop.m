function S = tp_auto_stop(mdl)
%TP_AUTO_STOP  TP_auto 의 StopFcn — 추력 0, 기록 저장, 주행 요약 (상태 전이 로그 · 구간 시각 · RMS)
%   VRX 추진기는 명령이 끊기면 마지막 값을 유지한다. 그래서 끝에서 0 을 보낸다.
mdl = char(mdl);
here = fileparts(get_param(mdl, 'FileName'));
root = fileparts(here);
try
    nd = ros2node(sprintf('/tp_auto_stop_%d', randi(9999)));
    for side = {'left', 'right', 'bow'}
        pb = ros2publisher(nd, ['/wamv/thrusters/' side{1} '/thrust'], 'std_msgs/Float64');
        msg = ros2message(pb);  msg.data = 0;
        for k = 1:5, send(pb, msg); pause(0.04); end
    end
    clear pb nd
    fprintf('\n[%s] 추력 셋을 0 으로 돌려놓았다\n', mdl);
catch e
    warning('TP_auto:stop', '추력 0 을 보내지 못했다 (%s)', e.message);
end

S = gcs_auto('result');
if ~isfield(S, 'D') && evalin('base', 'exist(''log_tp'',''var'')') == 1
    S.D = evalin('base', 'log_tp');  S.n = size(S.D, 1);
end
if ~isfield(S, 'D') || size(S.D, 1) < 2, return, end
S = tp_summary(S);
stamp = datestr(now, 'yyyymmdd_HHMMSS'); %#ok<TNOW1,DATST>
logdir = fullfile(root, 'logs');
if ~isfolder(logdir), mkdir(logdir); end
f = fullfile(logdir, ['run_' stamp '.mat']);
tags = gcs_tags(); %#ok<NASGU>
RTF = NaN; try, RTF = evalin('base', 'TP_RTF'); catch, end %#ok<NASGU>
save(f, 'S', 'tags', 'RTF');
fid = fopen(fullfile(logdir, ['run_' stamp '_transitions.csv']), 'w');
fprintf(fid, 't_s,state,segment\n');
for k = 1:size(S.trans, 1)
    fprintf(fid, '%.2f,%s,%d\n', S.trans{k, 1}, S.trans{k, 2}, S.trans{k, 3});
end
fclose(fid);
fprintf('[%s] 기록 저장 : %s (+ _transitions.csv)\n', mdl, f);
assignin('base', 'TP_last', S);
end
