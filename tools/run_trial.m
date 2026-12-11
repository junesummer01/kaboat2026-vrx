function S = run_trial(T_max, gcs)
%RUN_TRIAL  출발선에서 한 번 연속 시행한다 (WSL 에서 run_all.sh 가 떠 있어야 함)
%   S = run_trial            최대 900 s, GCS 창 띄움
%   S = run_trial(600, 0)    최대 600 s, GCS 창 없이 (자동 반복 시험용)
%   완주(Done) 10 초 뒤 모델이 스스로 멈춘다. 기록은 logs/run_*.mat · *_transitions.csv
if nargin < 1, T_max = 900; end
if nargin < 2, gcs = 1; end
root = fileparts(fileparts(mfilename('fullpath')));
addpath(root, fullfile(root, 'simulink'), fullfile(root, 'tools'));
setenv('TP_NO_GCS', num2str(~gcs));
c = onCleanup(@() setenv('TP_NO_GCS', ''));
clean_cache();          % 남은 빌드 캐시가 버스 정의와 어긋나 시작부터 멈추는 일을 막는다
load_system(fullfile(root, 'simulink', 'TP_auto.slx'));
sim('TP_auto', 'StopTime', num2str(T_max));
S = evalin('base', 'TP_last');
end
