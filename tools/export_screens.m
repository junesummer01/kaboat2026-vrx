function export_screens()
%EXPORT_SCREENS  제출물 7 — Simulink 화면 캡처 (최상위 · 유도 · 제어 · 추력배분 · Stateflow 차트 …) 를 docs/ 에
root = fileparts(fileparts(mfilename('fullpath')));
addpath(root, fullfile(root, 'simulink'));
out = fullfile(root, 'docs', 'simulink');
if ~isfolder(out), mkdir(out); end
m = 'TP_auto';
load_system(fullfile(root, 'simulink', [m '.slx']));
sys = {m, [m '/Navigation'], [m '/Perception'], [m '/Mission'], [m '/Mission/MissionChart'], ...
       [m '/Guidance'], [m '/Control'], [m '/Allocation'], [m '/Thrusters'], [m '/GCS_Log']};
for k = 1:numel(sys)
    f = fullfile(out, [strrep(strrep(sys{k}, [m '/'], ''), '/', '_') '.png']);
    if k == 1, f = fullfile(out, '00_top.png'); end
    print(['-s' sys{k}], '-dpng', '-r110', f);
    fprintf('  %s\n', f);
end
close_system(m, 0);
end
