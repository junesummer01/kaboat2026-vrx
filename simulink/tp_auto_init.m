function tp_auto_init(mdl)
%TP_AUTO_INIT  TP_auto 의 InitFcn — Run 을 누르면 먼저 돈다
%   1. setup.m 을 돌려 값을 베이스 워크스페이스에 깐다
%   2. ROS 2 Domain ID 를 맞춘다 (Simulink 블록은 MATLAB 설정의 ROS 네트워크 프로필을 본다)
%   3. 가제보 토픽 · 인지 노드 토픽이 보이는지 확인하고, RTF 를 재어 페이싱 비율로 둔다
%   4. GCS 창을 첫 스텝 전에 세운다
mdl  = char(mdl);
here = fileparts(get_param(mdl, 'FileName'));
root = fileparts(here);
addpath(here, root);
evalin('base', 'run(''setup.m'')');
evalin('base', 'clear log_tp');
B = @(v) evalin('base', v);

%% 2. Domain ID
dom = B('ros_domain_id');
setenv('ROS_DOMAIN_ID', dom);
try
    prof = getpref('ROS_Toolbox', 'ROS_NetworkAddress_Profiles');
    if double(prof{1}.DomainID) ~= str2double(dom)
        fprintf('[%s] Simulink ROS 2 프로필 DomainID %d -> %s 로 바꾼다 (MATLAB 전체 설정)\n', ...
                mdl, prof{1}.DomainID, dom);
        prof{1}.DomainID = str2double(dom);
        setpref('ROS_Toolbox', 'ROS_NetworkAddress_Profiles', prof);
    end
catch
    %  프로필이 없는 새 설치 — Simulink 도 환경변수를 따른다
end

%% 3. 토픽 확인 · RTF
fprintf('\n[%s] ROS_DOMAIN_ID = %s, 토픽 확인\n', mdl, dom);
need = {'/wamv/thrusters/bow/thrust', '/wamv/sensors/gps/gps/fix', ...
        '/wamv/sensors/position/ground_truth_odometry'};
%  DDS 탐색은 몇 초 걸린다 — 가제보를 막 띄운 직후면 일부만 보인다. 15 초까지 다시 찾는다
w0 = tic;
while true
    tl = ros2('topic', 'list');
    miss = need(~ismember(need, tl));
    if isempty(miss) || toc(w0) > 15, break, end
    pause(1);
end
if ~isempty(miss)
    error('TP_auto:notopic', ['가제보 토픽이 안 보인다 : %s\n' ...
          '  WSL 에서 bash run_all.sh 를 먼저 띄웠는가, ROS_DOMAIN_ID 가 %s 인가'], strjoin(miss, ', '), dom);
end
perc = {'/tp/gate', '/tp/search', '/tp/placard', '/tp/obstacle'};
pm = perc(~ismember(perc, tl));
if ~isempty(pm)
    warning('TP_auto:noperc', '인지 노드 토픽이 안 보인다 : %s — run_all.sh 의 인지 노드를 확인', strjoin(pm, ', '));
end
nd = ros2node(sprintf('/tp_auto_rtf_%d', randi(9999)));
sb = ros2subscriber(nd, need{3}, 'nav_msgs/Odometry');
m0 = receive(sb, 15);  w = tic;
pause(4);
m1 = receive(sb, 15);  tw = toc(w);
st = @(m) double(m.header.stamp.sec) + double(m.header.stamp.nanosec)*1e-9;
RTF = (st(m1) - st(m0))/tw;
clear sb nd
assignin('base', 'TP_RTF', RTF);
set_param(mdl, 'EnablePacing', 'on', 'PacingRate', sprintf('%.3f', min(max(RTF, 0.1), 1.0)));
fprintf('[%s] 배 위치 (북 %.1f, 동 %.1f) m, RTF %.3f → 페이싱 비율\n', mdl, ...
        m0.pose.pose.position.y, m0.pose.pose.position.x, RTF);

%% 4. GCS
if B('animate')
    gcs_auto('init', mdl);
end
fprintf('[%s] 출발 — 배는 첫 추력과 함께 풀린다 (release_node)\n', mdl);
end
