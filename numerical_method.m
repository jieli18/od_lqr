% 2025.04.10
% numerical method for output-feedback dynamic LQR (OD-LQR)
% Jie Li
% jieli18@163.com
clc,clear;
close all;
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
prob = 0;
num_inner_loop = 20;
num_outer_loop = 10;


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

env.B_hat = [env.B; zeros(env.num_state, env.num_control)];
env.C_hat = [zeros(env.num_observation, env.num_state), -env.C];
env.F_hat = [zeros(env.num_state, env.num_state), eye(env.num_state)];
env.F_bar = [eye(env.num_state), -eye(env.num_state)];

% weighting matrices of utility function
env.Q = 0.25 * eye(env.num_state);
env.R = 0.20 * eye(env.num_control);
env.zeros_Q = zeros(env.num_state, env.num_state);
env.zeros_R = zeros(env.num_control, env.num_control);

% parameters of initial states
if prob == 0
    env.Y11 = [2.0, 0.0;
               0.0, 2.0];
    env.Y12 = [0.1, 0.0;
               0.0, 0.1];
    env.Y22 = [1.0, 0.0;
               0.0, 1.0];
    env.Y = [env.Y11,  env.Y12;
             env.Y12', env.Y22];
    env.x_space_ctr = linspace(2.5, 6.5, 101);
    env.y_space_ctr = linspace(2.5, 6.5, 101);
%     env.x_space_obs = linspace(-2.5, 1.5, 101);  % -2.57, 1.43 || -2.56, 1.44
%     env.y_space_obs = linspace(-0.1, 3.9, 101);  % -0.17, 3.83 || -0.16, 3.84
    env.x_space_obs = linspace(-3.3, 0.7, 101);
    env.y_space_obs = linspace(0.7, 4.7, 101);
    env.range_x_ctr = 2;
    env.range_y_ctr = 2;
    env.range_x_obs = 2;
    env.range_y_obs = 2;
%     env.max_z_ctr = 180.0;
%     env.max_z_obs = 120.0;
%     env.max_grad_obs = 300.0;
%     env.max_grad_ctr = 200.0;
    env.max_z_ctr = 180.0;
    env.max_z_obs = 180.0;
    env.max_grad_obs = 200.0;
    env.max_grad_ctr = 200.0;
    env.min_z_ctr = 100.0;
    env.min_z_obs = 100.0;
    env.min_grad_obs = 0.0;
    env.min_grad_ctr = 0.0;
    env.cbar_posi_ctr = [0.30, 0.58, 0.02, 0.30];
%     env.cbar_posi_obs = [0.77, 0.28, 0.02, 0.30];
    env.cbar_posi_obs = [0.75, 0.58, 0.02, 0.22];
end


[optimal_S, eigen_opt_ctr, optimal_K] = dare(env.A, env.B, env.Q, env.R);
[optimal_Omega, eigen_opt_obs, optimal_L_tr] = dare(env.A', env.C', env.Y22, env.zeros_R);
optimal_L = optimal_L_tr';
perf_opt = get_perf(env, optimal_K, optimal_L);
perf_obs_opt = perf_opt;
perf_ctr_opt = perf_opt;
grad_obs_opt = get_norm_grad_obs(env, optimal_K, optimal_L);
grad_ctr_opt = get_norm_grad_ctr(env, optimal_K, optimal_L);

disp('optimal_L = ');
disp(optimal_L);
disp('optimal_K = ');
disp(optimal_K);
fprintf('perf_opt = %f\n', perf_opt);
opt_x_obs = optimal_L(1);
opt_y_obs = optimal_L(2);
opt_x_ctr = optimal_K(1);
opt_y_ctr = optimal_K(2);


for outer_ = 1:num_outer_loop
%% optimize observer
    % rough generation
    inner_ = 1;
    [data_x_obs, data_y_obs] = meshgrid(env.x_space_obs, env.y_space_obs);
    data_z_obs = env.outlier * ones(size(data_x_obs));
    grad_z_obs = env.outlier * ones(size(data_x_obs));
    for i = 1:length(env.x_space_obs)
        for j = 1:length(env.y_space_obs)
            dx = env.x_space_obs(i);
            dy = env.y_space_obs(j);
            general_L = [dx; dy];
    %         fprintf('%f = %f, %f = %f\n', dx, data_x_obs(j, i), dy, data_y_obs(j, i));
            data_z_obs(j, i) = get_perf(env, optimal_K, general_L);
            grad_z_obs(j, i) = get_norm_grad_obs(env, optimal_K, general_L);
        end
    end

    [perf_obs, idx] = min(data_z_obs(:));
    [minRow, minCol] = ind2sub(size(data_z_obs), idx);
    min_x_obs = data_x_obs(minRow, minCol);
    min_y_obs = data_y_obs(minRow, minCol);
    grad_obs_min = get_norm_grad_obs(env, optimal_K, [min_x_obs; min_y_obs]);
    fprintf('outer %d, inner %d: perf_obs = %f, grad_obs_min = %f\n', ...
        outer_, inner_, perf_obs, grad_obs_min);

    % fine generation
    for inner_ = 2:num_inner_loop
        env.range_x_obs = env.range_x_obs / 5;
        env.range_y_obs = env.range_y_obs / 5;
        fine_x_space_obs = linspace(min_x_obs - env.range_x_obs, ...
            min_x_obs + env.range_x_obs, 41);
        fine_y_space_obs = linspace(min_y_obs - env.range_y_obs, ...
            min_y_obs + env.range_y_obs, 41);
        [fine_data_x_obs, fine_data_y_obs] = meshgrid(fine_x_space_obs, fine_y_space_obs);
        fine_data_z_obs = env.outlier * ones(size(fine_data_x_obs));
        for i = 1:length(fine_x_space_obs)
            for j = 1:length(fine_y_space_obs)
                dx = fine_x_space_obs(i);
                dy = fine_y_space_obs(j);
                general_L = [dx; dy];
                fine_data_z_obs(j, i) = get_perf(env, optimal_K, general_L);
            end
        end

        [perf_obs, idx] = min(fine_data_z_obs(:));
        [minRow, minCol] = ind2sub(size(fine_data_z_obs), idx);
        min_x_obs = fine_data_x_obs(minRow, minCol);
        min_y_obs = fine_data_y_obs(minRow, minCol);
        grad_obs_min = get_norm_grad_obs(env, optimal_K, [min_x_obs; min_y_obs]);
        fprintf('outer %d, inner %d: perf_obs = %f, grad_obs_min = %f\n', ...
            outer_, inner_, perf_obs, grad_obs_min);
    end
    optimal_L = [min_x_obs; min_y_obs];


    %% optimize controller
    % rough generation
    inner_ = 1;
    [data_x_ctr, data_y_ctr] = meshgrid(env.x_space_ctr, env.y_space_ctr);
    data_z_ctr = env.outlier * ones(size(data_x_ctr));
    grad_z_ctr = env.outlier * ones(size(data_x_ctr));

    for i = 1:length(env.x_space_ctr)
        for j = 1:length(env.y_space_ctr)
            dx = env.x_space_ctr(i);
            dy = env.y_space_ctr(j);
            general_K = [dx, dy];
    %         fprintf('%f = %f, %f = %f\n', dx, data_x_ctr(j, i), dy, data_y_ctr(j, i));
            data_z_ctr(j, i) = get_perf(env, general_K, optimal_L);
            grad_z_ctr(j, i) = get_norm_grad_ctr(env, general_K, optimal_L);
        end
    end

    [perf_ctr, idx] = min(data_z_ctr(:));
    [minRow, minCol] = ind2sub(size(data_z_ctr), idx);
    min_x_ctr = data_x_ctr(minRow, minCol);
    min_y_ctr = data_y_ctr(minRow, minCol);
    grad_ctr_min = get_norm_grad_ctr(env, [min_x_ctr, min_y_ctr], optimal_L);
    fprintf('outer %d, inner %d: perf_ctr = %f, grad_ctr_min = %f\n', ...
        outer_, inner_, perf_ctr, grad_ctr_min);

    % fine generation
    for inner_ = 2:num_inner_loop
        env.range_x_ctr = env.range_x_ctr / 5;
        env.range_y_ctr = env.range_y_ctr / 5;
        fine_x_space_ctr = linspace(min_x_ctr - env.range_x_ctr, ...
            min_x_ctr + env.range_x_ctr, 41);
        fine_y_space_ctr = linspace(min_y_ctr - env.range_y_ctr, ...
            min_y_ctr + env.range_y_ctr, 41);
        [fine_data_x_ctr, fine_data_y_ctr] = meshgrid(fine_x_space_ctr, fine_y_space_ctr);
        fine_data_z_ctr = env.outlier * ones(size(fine_data_x_ctr));
        for i = 1:length(fine_x_space_ctr)
            for j = 1:length(fine_y_space_ctr)
                dx = fine_x_space_ctr(i);
                dy = fine_y_space_ctr(j);
                general_K = [dx, dy];
                fine_data_z_ctr(j, i) = get_perf(env, general_K, optimal_L);
            end
        end

        [perf_ctr, idx] = min(fine_data_z_ctr(:));
        [minRow, minCol] = ind2sub(size(fine_data_z_ctr), idx);
        min_x_ctr = fine_data_x_ctr(minRow, minCol);
        min_y_ctr = fine_data_y_ctr(minRow, minCol);
        grad_ctr_min = get_norm_grad_ctr(env, [min_x_ctr, min_y_ctr], optimal_L);
        fprintf('outer %d, inner %d: perf_ctr = %f, grad_ctr_min = %f\n', ...
            outer_, inner_, perf_ctr, grad_ctr_min);
    end
    optimal_K = [min_x_ctr, min_y_ctr];
end

