% --------------------------------------------------------------------------
% Settings for gait1018 (i.e. 2D model) that deviate from the PredSim defaults
%
% Original author: Lars D'Hondt
% Original date: 12/August/2024
% --------------------------------------------------------------------------

S.subject.name = 'gait1018';

% This model has no arms
S.subject.base_joints_arms = []; 

% Achilles tendon stiffness
S.subject.tendon_stiff_scale = {{'soleus','gastroc'},0.5};

%% Add ankle exoskeleton
% select orthosis function
exo1.function_name = 'ankleExoZhang2017';

% set path to downloaded function - CHANGE THIS
exo1.dependencies_path = 'C:\Users\menth\Documents\Programmas\GitHub\PredSim\WearableDevices\ankleExoZhang2017_dependencies';

% set parameters of assistance profile
exo1.peak_torque = 20; % [Nm]
exo1.peak_time = 52.9; % [%]
exo1.rise_time = 26.2; % [%]
exo1.fall_time = 9.8;  % [%]

% add orthosis on right side
exo1.left_right = 'r';
S.orthosis.settings{1} = exo1;

% add the same orthosis on left side
exo1.left_right = 'l';
S.orthosis.settings{2} = exo1;
