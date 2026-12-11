function clean_cache()
%CLEAN_CACHE  Simulink 빌드 캐시를 지운다 (run_trial 이 시작할 때 자동으로 부름)
%   남은 캐시(slprj · TP_auto.slxc · +bus_conv_fcns)가 ROS 메시지 버스 정의와 어긋나면
%   "Subscriber ... number of fields does not match" 오류로 시작부터 멈춘다.
%   캐시는 저장소 맨 위(시뮬레이션을 돌린 폴더)와 simulink/ 두 곳에 생긴다.
%   Simulink 창에서 직접 Run 할 때는 그 전에  clean_cache  를 한 번 치면 된다.
root = fileparts(fileparts(mfilename('fullpath')));
m = 'TP_auto';
if bdIsLoaded(m)
    if strcmp(get_param(m, 'Dirty'), 'on')
        warning('clean_cache:dirty', '%s 에 저장 안 한 변경이 있어 닫지 않음 — 캐시만 지운다', m);
    else
        close_system(m, 0);
    end
end
n = 0;
for d = {root, fullfile(root, 'simulink'), pwd}
    for f = {'slprj', '+bus_conv_fcns'}
        p = fullfile(d{1}, f{1});
        if exist(p, 'dir'), rmdir(p, 's'); n = n + 1; end
    end
    p = fullfile(d{1}, [m '.slxc']);
    if exist(p, 'file'), delete(p); n = n + 1; end
end
fprintf('[clean_cache] 빌드 캐시 %d 개 지움\n', n);
end
