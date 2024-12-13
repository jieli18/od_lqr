% 2024.12.13
% optimization landscape of output-feedback dynamic LQR (OD-LQR)
% Jie Li
% jieli18@163.com
clc,clear;
close all;
% time = datestr(datetime, 'mmdd_HHMMss');
% mkdir(time);
results = 'results';
mkdir(results);
FontName = 'Times New Roman';
FontSizeLabel = 20;
FontSizeLegend = 16;
FontSizeTick = 18;
FontSizeText = 16;


%% environment class
prob = 1;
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
    env.x_space_ctr = linspace(3.0, 7.0, 41);
    env.y_space_ctr = linspace(2.5, 6.5, 41);
    env.x_space_obs = linspace(-2.9, 1.1, 41);
    env.y_space_obs = linspace(0.0, 4.0, 41);
    env.max_z_ctr = 35.0;
    env.max_z_obs = 10.0;
    env.cbar_posi_ctr = [0.28, 0.58, 0.02, 0.30];
    env.cbar_posi_obs = [0.78, 0.28, 0.02, 0.30];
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
% optimize controller
[data_x_ctr, data_y_ctr] = meshgrid(env.x_space_ctr, env.y_space_ctr);
data_z_ctr = env.outlier * ones(size(data_x_ctr));

for i = 1:length(env.x_space_ctr)
    for j = 1:length(env.y_space_ctr)
        dx = env.x_space_ctr(i);
        dy = env.y_space_ctr(j);
        general_K = [dx, dy];
%         fprintf('%f = %f, %f = %f\n', dx, data_x_ctr(j, i), dy, data_y_ctr(j, i));
        data_z_ctr(j, i) = get_perf(env, general_K, optimal_L);
    end
end

opt_x_ctr = optimal_K(1);
opt_y_ctr = optimal_K(2);
[perf_ctr, idx] = min(data_z_ctr(:));
[minRow, minCol] = ind2sub(size(data_z_ctr), idx);
min_x_ctr = data_x_ctr(minRow, minCol);
min_y_ctr = data_y_ctr(minRow, minCol);

% optimize observer
[data_x_obs, data_y_obs] = meshgrid(env.x_space_obs, env.y_space_obs);
data_z_obs = env.outlier * ones(size(data_x_obs));

for i = 1:length(env.x_space_obs)
    for j = 1:length(env.y_space_obs)
        dx = env.x_space_obs(i);
        dy = env.y_space_obs(j);
        general_L = [dx; dy];
%         fprintf('%f = %f, %f = %f\n', dx, data_x_obs(j, i), dy, data_y_obs(j, i));
        data_z_obs(j, i) = get_perf(env, optimal_K, general_L);
    end
end

opt_x_obs = optimal_L(1);
opt_y_obs = optimal_L(2);
[perf_obs, idx] = min(data_z_obs(:));
[minRow, minCol] = ind2sub(size(data_z_obs), idx);
min_x_obs = data_x_obs(minRow, minCol);
min_y_obs = data_y_obs(minRow, minCol);


%% plot figures
figure('Position',[250, 500, 400, 300]);
data_z_ctr(isinf(data_z_ctr)) = NaN;
levels_ctr = linspace(min(data_z_ctr(:)), env.max_z_ctr, 8);
contourf(data_x_ctr, data_y_ctr, data_z_ctr, levels_ctr);
cbar = colorbar;
cbar.Position = env.cbar_posi_ctr;
colormap(parula);

hold on;
text(opt_x_ctr, opt_y_ctr, sprintf('%.4f', perf_opt), 'Color', 'r', ...
    'FontName', FontName, 'FontSize', FontSizeText, ...
    'VerticalAlignment', 'bottom', 'HorizontalAlignment', 'left');
text(min_x_ctr, min_y_ctr, sprintf('%.4f', perf_ctr), 'Color', 'g', ...
    'FontName', FontName, 'FontSize', FontSizeText, ...
    'VerticalAlignment', 'bottom', 'HorizontalAlignment', 'left');
optScatter = scatter(opt_x_ctr, opt_y_ctr, 'r', 'o', 'filled');
minScatter = scatter(min_x_ctr, min_y_ctr, 'g', '*');
lgd_ctr = legend([optScatter, minScatter], {'LQR controller', 'minimum point'});
set(lgd_ctr, 'FontName', FontName, 'FontSize', FontSizeLegend);
hold off;

ax = gca;
% ax.OuterPosition = [0, 0, 1, 1];
ax.FontName = FontName;
ax.FontSize = FontSizeTick;
xticks(ceil(min(env.x_space_ctr)):1:floor(max(env.x_space_ctr)));
yticks(ceil(min(env.y_space_ctr)):1:floor(max(env.y_space_ctr)));
ax.XAxis.TickLabelFormat = '%.1f';
ax.YAxis.TickLabelFormat = '%.1f';
xlabel('$k_{1}$', 'FontName', FontName, 'FontSize', FontSizeLabel, 'Interpreter', 'latex');
ylabel('$k_{2}$', 'FontName', FontName, 'FontSize', FontSizeLabel, 'Interpreter', 'latex');

saveas(gcf, strcat(results, '\', sprintf('case_%d_ctr.png', prob)));
saveas(gcf, strcat(results, '\', sprintf('case_%d_ctr.pdf', prob)));

figure('Position',[700, 500, 400, 300]);
data_z_obs(isinf(data_z_obs)) = NaN;
levels_obs = linspace(min(data_z_obs(:)), env.max_z_obs, 8);
contourf(data_x_obs, data_y_obs, data_z_obs, levels_obs);
cbar = colorbar;
cbar.Position = env.cbar_posi_obs;
colormap(parula);

hold on;
text(opt_x_obs, opt_y_obs, sprintf('%.4f', perf_opt), 'Color', 'r', ...
    'FontName', FontName, 'FontSize', FontSizeText, ...
    'VerticalAlignment', 'top', 'HorizontalAlignment', 'left');
text(min_x_obs, min_y_obs, sprintf('%.4f', perf_obs), 'Color', 'g', ...
    'FontName', FontName, 'FontSize', FontSizeText, ...
    'VerticalAlignment', 'bottom', 'HorizontalAlignment', 'left');
optScatter = scatter(opt_x_obs, opt_y_obs, 'r', 'o', 'filled');
minScatter = scatter(min_x_obs, min_y_obs, 'g', '*');
lgd_obs = legend([optScatter, minScatter], {'optimal observer', 'minimum point'});
set(lgd_obs, 'FontName', FontName, 'FontSize', FontSizeLegend);
hold off;

ax = gca;
% ax.OuterPosition = [0, 0, 1, 1];
ax.FontName = FontName;
ax.FontSize = FontSizeTick;
xticks(ceil(min(env.x_space_obs)):1:floor(max(env.x_space_obs)));
yticks(ceil(min(env.y_space_obs)):1:floor(max(env.y_space_obs)));
ax.XAxis.TickLabelFormat = '%.1f';
ax.YAxis.TickLabelFormat = '%.1f';
xlabel('$l_{1}$', 'FontName', FontName, 'FontSize', FontSizeLabel, 'Interpreter', 'latex');
ylabel('$l_{2}$', 'FontName', FontName, 'FontSize', FontSizeLabel, 'Interpreter', 'latex');

saveas(gcf, strcat(results, '\', sprintf('case_%d_obs.png', prob)));
saveas(gcf, strcat(results, '\', sprintf('case_%d_obs.pdf', prob)));

