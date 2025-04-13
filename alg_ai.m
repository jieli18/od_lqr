% 2024.12.24
% asynchronous iteration for output-feedback dynamic LQR (OD-LQR)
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
prob = 0;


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
    env.x_space_obs = linspace(-2.5, 1.5, 101);  % -2.57, 1.43 || -2.56, 1.44
    env.y_space_obs = linspace(-0.1, 3.9, 101);  % -0.17, 3.83 || -0.16, 3.84
    env.max_z_ctr = 180.0;
    env.max_z_obs = 180.0;
    env.cbar_posi_ctr = [0.30, 0.58, 0.02, 0.30];
    env.cbar_posi_obs = [0.77, 0.28, 0.02, 0.30];
elseif prob == 1
    env.Y11 = [0.1, 0.0;
               0.0, 0.1];
    env.Y12 = zeros(env.num_state, env.num_state);
    env.Y22 = [0.1, 0.0;
               0.0, 0.1];
    env.Y = [env.Y11,  env.Y12;
             env.Y12', env.Y22];
    env.x_space_ctr = linspace(2.5, 6.5, 41);
    env.y_space_ctr = linspace(2.5, 6.5, 41);
    env.x_space_obs = linspace(-2.5, 1.5, 1001);  % -2.57, 1.43 || -2.56, 1.44
    env.y_space_obs = linspace(-0.1, 3.9, 1001);  % -0.17, 3.83 || -0.16, 3.84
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


%% run algorithm
% initialization
num_ite = 100;
ite_K = optimal_K;
ite_L = optimal_L;

for i = 1:num_ite
    krk = ite_K' * env.R * ite_K;
    A_cl = [env.A - env.B * ite_K, env.B * ite_K;
            env.zeros_Q, env.A - ite_L * env.C];
    Q_cl = [env.Q + krk, -krk;
            -krk, krk];

    eig_K = eig(env.A - env.B * ite_K);
    eig_L = eig(env.A - ite_L * env.C);
    eig_values = [eig_K(:); eig_L(:)];

    if any(abs(eig_values) > 1)
        fprintf('unstable!');
    end

    try
        ite_S = dlyap(A_cl', Q_cl);
        S_11 = ite_S(1:env.num_state, 1:env.num_state);
        S_12 = ite_S(1:env.num_state, (env.num_state+1):(2*env.num_state));
        S_21 = ite_S((env.num_state+1):(2*env.num_state), 1:env.num_state);
        S_22 = ite_S((env.num_state+1):(2*env.num_state), (env.num_state+1):(2*env.num_state));
    catch
        fprintf('errof ite_S!');
    end
    try
        ite_Omega = dlyap(A_cl, env.Y);
        Omega_11 = ite_Omega(1:env.num_state, 1:env.num_state);
        Omega_12 = ite_Omega(1:env.num_state, (env.num_state+1):(2*env.num_state));
        Omega_21 = ite_Omega((env.num_state+1):(2*env.num_state), 1:env.num_state);
        Omega_22 = ite_Omega((env.num_state+1):(2*env.num_state), (env.num_state+1):(2*env.num_state));
        Sigma_22 = Omega_11 - Omega_12 - Omega_21 + Omega_22;
    catch
        fprintf('errof ite_Omega!');
    end

    perf_S = trace(ite_S * env.Y);
    perf_Omega = trace(ite_Omega * Q_cl);

    if abs(perf_S - perf_Omega) < 1e-6
%         fprintf('ite %d: perf_S = %f, perf_Omega = %f\n', ...
%             i, perf_S, perf_Omega);
    else
        error('error perf');
    end

    nabla_K = 2 * (env.R + env.B' * S_11 * env.B) * ite_K * Sigma_22 ...
        - 2 * env.B' * S_11 * env.A * (Omega_11 - Omega_12) ...
        - 2 * env.B' * S_12 * (env.A - ite_L * env.C) * (Omega_12' - Omega_22);
    nabla_L = -2 * S_12' * (env.A - env.B * ite_K) * Omega_12 * env.C' ...
        -2 * S_12' * env.B * ite_K * Omega_22 * env.C' ...
        -2 * S_22 * (env.A - ite_L * env.C) * Omega_22 * env.C';
    fprintf('ite %d: nabla_K = %f, nabla_L = %f\n', ...
        i, norm(nabla_K), norm(nabla_L));

    R_K = env.R + env.B' * S_11 * env.B;
    K_circ = R_K \ env.B' * S_11 * env.A ...
        + R_K \ env.B' * (S_11 + S_12) * env.A * (Omega_12' - Omega_22) / Sigma_22;
    L_circ = env.A * Omega_22 * env.C' / (env.C * Omega_22 * env.C') ...
        + S_22 \ S_12' * env.A * Omega_12 * env.C' / (env.C * Omega_22 * env.C');

    M = env.B' * S_12 / S_22 * S_12' * env.B;
    N = (Omega_12 - Omega_22) * env.C' / (env.C * Omega_22 * env.C') ...
        * env.C * (Omega_12' - Omega_22);
    G_K = K_circ - R_K \ env.B' * S_12 * L_circ ...
        * env.C * (Omega_12' - Omega_22) / Sigma_22;

    U = S_12' * env.B / R_K * env.B' * S_12;
    V = env.C * (Omega_12' - Omega_22) / Sigma_22 ...
        * (Omega_12 - Omega_22) * env.C';
    G_L = L_circ - S_22 \ S_12' * env.B * K_circ * (Omega_12 - Omega_22) ...
        * env.C' / (env.C * Omega_22 * env.C');

    if mod(i, 2) == 0
        ite_K = dlyap(R_K \ M, N / Sigma_22, G_K);
    else
        ite_L = dlyap(S_22 \ U, V / (env.C * Omega_22 * env.C'), G_L);
    end
%     disp('ite_K = ');
%     disp(ite_K);
%     disp('ite_L = ');
%     disp(ite_L);
    nabla_K = 2 * (env.R + env.B' * S_11 * env.B) * ite_K * Sigma_22 ...
        - 2 * env.B' * S_11 * env.A * (Omega_11 - Omega_12) ...
        - 2 * env.B' * S_12 * (env.A - ite_L * env.C) * (Omega_12' - Omega_22);
    nabla_L = -2 * S_12' * (env.A - env.B * ite_K) * Omega_12 * env.C' ...
        -2 * S_12' * env.B * ite_K * Omega_22 * env.C' ...
        -2 * S_22 * (env.A - ite_L * env.C) * Omega_22 * env.C';
    fprintf('ite %d: nabla_K = %f, nabla_L = %f\n\n', ...
        i, norm(nabla_K), norm(nabla_L));
end

disp('ite_K = ');
disp(ite_K);
disp('ite_L = ');
disp(ite_L);
perf = get_perf(env, ite_K, ite_L);
fprintf('perf = %f\n', perf);
grad_obs = get_norm_grad_obs(env, ite_K, ite_L);
fprintf('grad_obs_min = %f\n', grad_obs);
grad_ctr = get_norm_grad_ctr(env, ite_K, ite_L);
fprintf('grad_ctr_min = %f\n', grad_ctr);

