% 2024.12.13
% optimization landscape of output-feedback dynamic LQR (OD-LQR)
% Jie Li
% jieli18@163.com
clc,clear;
close all;
format long;
% time = datestr(datetime, 'mmdd_HHMMss');
% mkdir(time);
results = 'results';
% mkdir(results);
FontName = 'Times New Roman';
FontSizeLabel = 20;
FontSizeLegend = 16;
FontSizeTick = 18;
FontSizeText = 16;

% case number
prob = 6;


%% environment class
env = struct();
env.outlier = inf;

% dimension of state, control, observation
env.num_state = 2;
env.num_observation = 1;
env.num_control = 1;

% parameters of discrete dynamics
env.A = [1.1, 0.1; 
         0.0, 1.1];
env.B = [0.0; 
         0.1];
env.C = [1.0, 1.0];

% weighting matrices of utility function
env.Q = 0.25 * eye(env.num_state);
env.R = 0.20 * eye(env.num_control);
env.zeros_Q = zeros(env.num_state, env.num_state);
env.zeros_R = zeros(env.num_control, env.num_control);

% parameters of initial states
if prob == 1
    env.Y11 = [0.1, 0.0;
               0.0, 0.1];
    env.Y12 = zeros(env.num_state, env.num_state);
    env.Y22 = [0.1, 0.0;
               0.0, 0.1];
    env.Y = [env.Y11,  env.Y12;
             env.Y12', env.Y22];
    env.x_space_ctr = linspace(2.5, 6.5, 41);
    env.y_space_ctr = linspace(2.5, 6.5, 41);
    env.x_space_obs = linspace(-2.5, 1.5, 41);  % -2.57, 1.43 || -2.56, 1.44
    env.y_space_obs = linspace(-0.1, 3.9, 41);  % -0.17, 3.83 || -0.16, 3.84
    env.max_z_ctr = 35.0;
    env.max_z_obs = 8.0;
    env.cbar_posi_ctr = [0.30, 0.58, 0.02, 0.30];
    env.cbar_posi_obs = [0.77, 0.28, 0.02, 0.30];
elseif prob == 2
    env.Y11 = [1.0, 0.0;
               0.0, 1.0];
    env.Y12 = [1.0, 0.0;
               0.0, 1.0];
    env.Y22 = [2.0, 0.0;
               0.0, 2.0];
    env.Y = [env.Y11,  env.Y12;
             env.Y12', env.Y22];
    env.x_space_ctr = linspace(2.5, 6.5, 41);
    env.y_space_ctr = linspace(2.5, 6.5, 41);
    env.x_space_obs = linspace(-2.5, 1.5, 1001);  % -2.57, 1.43 || -2.56, 1.44
    env.y_space_obs = linspace(-0.1, 3.9, 1001);  % -0.17, 3.83 || -0.16, 3.84
    env.max_z_ctr = 300.0;
    env.max_z_obs = 120.0;
    env.cbar_posi_ctr = [0.30, 0.58, 0.02, 0.30];
    env.cbar_posi_obs = [0.77, 0.28, 0.02, 0.30];
elseif prob == 3
    env.Y11 = [1.0, 0.0;
               0.0, 1.0];
    env.Y12 = [1.0, -0.1;
               -0.1, 1.0];
    env.Y22 = [2.0, 0.0;
               0.0, 2.0];
    env.Y = [env.Y11,  env.Y12;
             env.Y12', env.Y22];
    env.x_space_ctr = linspace(2.5, 6.5, 41);
    env.y_space_ctr = linspace(2.5, 6.5, 41);
    env.x_space_obs = linspace(-2.5, 1.5, 1001);  % -2.57, 1.43 || -2.56, 1.44
    env.y_space_obs = linspace(-0.1, 3.9, 1001);  % -0.17, 3.83 || -0.16, 3.84
    env.max_z_ctr = 300.0;
    env.max_z_obs = 120.0;
    env.cbar_posi_ctr = [0.30, 0.58, 0.02, 0.30];
    env.cbar_posi_obs = [0.77, 0.28, 0.02, 0.30];
elseif prob == 4
    env.Y11 = [1.0, 0.0;
               0.0, 1.0];
    env.Y12 = [0.0, -1.0;
               0.0, 0.0];
    env.Y22 = [2.0, 0.0;
               0.0, 2.0];
    env.Y = [env.Y11,  env.Y12;
             env.Y12', env.Y22];
    env.x_space_ctr = linspace(2.5, 6.5, 41);
    env.y_space_ctr = linspace(2.5, 6.5, 41);
    env.x_space_obs = linspace(-2.5, 1.5, 1001);  % -2.57, 1.43 || -2.56, 1.44
    env.y_space_obs = linspace(-0.1, 3.9, 1001);  % -0.17, 3.83 || -0.16, 3.84
    env.max_z_ctr = 300.0;
    env.max_z_obs = 120.0;
    env.cbar_posi_ctr = [0.30, 0.58, 0.02, 0.30];
    env.cbar_posi_obs = [0.77, 0.28, 0.02, 0.30];
elseif prob == 5
    env.Y11 = [1.0, 0.0;
               0.0, 1.0];
    env.Y12 = [0.0, -2.0;
               -1.0, 0.0];
    env.Y22 = [2.0, 0.0;
               0.0, 2.0];
    env.Y = [env.Y11,  env.Y12;
             env.Y12', env.Y22];
    env.x_space_ctr = linspace(2.5, 6.5, 41);
    env.y_space_ctr = linspace(2.5, 6.5, 41);
    env.x_space_obs = linspace(-2.5, 1.5, 1001);  % -2.57, 1.43 || -2.56, 1.44
    env.y_space_obs = linspace(-0.1, 3.9, 1001);  % -0.17, 3.83 || -0.16, 3.84
    env.max_z_ctr = 300.0;
    env.max_z_obs = 120.0;
    env.cbar_posi_ctr = [0.30, 0.58, 0.02, 0.30];
    env.cbar_posi_obs = [0.77, 0.28, 0.02, 0.30];
elseif prob == 6
    env.Y11 = [2.0, 0.0;
               0.0, 2.0];
    env.Y12 = [1.0, 0.0;
               0.0, 1.0];
    env.Y22 = [1.0, 0.0;
               0.0, 1.0];
    env.Y = [env.Y11,  env.Y12;
             env.Y12', env.Y22];
    env.x_space_ctr = linspace(2.5, 6.5, 201);
    env.y_space_ctr = linspace(2.5, 6.5, 201);
    env.x_space_obs = linspace(-2.5, 1.5, 1001);  % -2.57, 1.43 || -2.56, 1.44
    env.y_space_obs = linspace(-0.1, 3.9, 1001);  % -0.17, 3.83 || -0.16, 3.84
    env.max_z_ctr = 300.0;
    env.max_z_obs = 120.0;
    env.cbar_posi_ctr = [0.30, 0.58, 0.02, 0.30];
    env.cbar_posi_obs = [0.77, 0.28, 0.02, 0.30];
else
    error('error prob');
end

[optimal_S, eigen_opt_ctr, optimal_K] = dare(env.A, env.B, env.Q, env.R);
[optimal_Omega, eigen_opt_obs, optimal_L_tr] = dare(env.A', env.C', env.Y22, env.zeros_R);
optimal_L = optimal_L_tr';
perf_opt = get_perf(env, optimal_K, optimal_L);

disp('optimal_K = ');
disp(optimal_K);
disp('optimal_L = ');
disp(optimal_L);
fprintf('perf_opt = %f\n', perf_opt);


%% generate data
perf_min = 1e4;
ite_K = optimal_K;
ite_L = optimal_L;

for i = 1:length(env.x_space_ctr)
    for j = 1:length(env.y_space_ctr)
        for m = 1:length(env.x_space_obs)
            for n = 1:length(env.y_space_obs)
                general_K = [env.x_space_ctr(i), env.y_space_ctr(j)];
                general_L = [env.x_space_obs(m); env.y_space_obs(n)];
                perf_ite = get_perf(env, general_K, general_L);
                if perf_ite < perf_min
                    perf_min = perf_ite
                    ite_K = general_K;
                    ite_L = general_L;
                end
            end
        end
    end
end

