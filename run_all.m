function run_all()
% RUN_ALL  Rejoue tous les tests MATLAB, regenere donnees et figures, ecrit results/run_all_log.txt
%   Utilisation : run_all   (depuis la racine du projet)
    startup_srg;
    root = fileparts(mfilename('fullpath'));
    logf = fullfile(root, 'results', 'run_all_log.txt');
    if ~exist(fileparts(logf), 'dir'), mkdir(fileparts(logf)); end
    if exist(logf, 'file'), delete(logf); end
    diary(logf);
    fprintf('SRG-Rehab - run_all - %s - MATLAB %s\n', datestr(now, 'yyyy-mm-dd HH:MM'), version);

        tests  = {'test_kinematics', 'test_free_motion', 'test_actuator', 'test_assistance', ...
              'test_adaptive', 'test_resistance', 'test_haptics', 'test_sensitivity', ...
              'scan_step_overshoot', 'scan_kd_cosine'};
    status = cell(numel(tests), 1);
    for k = 1:numel(tests)
        fprintf('\n===== %s =====\n', tests{k});
        try
            run_isolated(tests{k});
            status{k} = 'OK';
        catch err
            status{k} = ['ECHEC : ' err.message];
            fprintf('%s\n', err.message);
        end
    end

    fprintf('\n===== BILAN =====\n');
    for k = 1:numel(tests)
        fprintf('%-18s %s\n', tests{k}, status{k});
    end
    diary off;
end

function run_isolated(name)
% Chaque test s'execute dans son propre espace de travail (ils commencent par "clear").
    eval(name);
end