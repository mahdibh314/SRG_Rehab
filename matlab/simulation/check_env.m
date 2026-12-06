% check_env.m - verifie MATLAB, Simulink, toolboxes
fprintf('MATLAB : %s\n', version);
tb = {'Simulink','Simulink'; 'Control System Toolbox','Control_Toolbox'};
for k = 1:size(tb,1)
    fprintf('%-26s : %s\n', tb{k,1}, string(license('test', tb{k,2})));
end