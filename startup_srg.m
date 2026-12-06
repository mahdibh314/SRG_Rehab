% startup_srg.m - ajoute le projet au chemin MATLAB
root = fileparts(mfilename('fullpath'));
addpath(genpath(fullfile(root,'matlab')));
addpath(fullfile(root,'simulink'));
cd(root);
fprintf('SRG-Rehab : chemins charges (%s)\n', root);