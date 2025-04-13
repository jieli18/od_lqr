% 2024.12.13
% optimization landscape of output-feedback dynamic LQR (OD-LQR)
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
prob = 6;
num_part = 10;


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
%     env.cbar_posi_ctr = [0.30, 0.58, 0.02, 0.30];
    env.cbar_posi_ctr = [0.88, 0.24, 0.02, 0.30];
%     env.cbar_posi_obs = [0.77, 0.28, 0.02, 0.30];
    env.cbar_posi_obs = [0.88, 0.24, 0.02, 0.30];
end
if prob == 1
    env.Y11 = [0.1, 0.0;
               0.0, 0.1];
    env.Y12 = zeros(env.num_state, env.num_state);
    env.Y22 = [0.1, 0.0;
               0.0, 0.1];
    env.Y = [env.Y11,  env.Y12;
             env.Y12', env.Y22];
    env.x_space_ctr = linspace(2.5, 6.5, 101);
    env.y_space_ctr = linspace(2.5, 6.5, 101);
    env.x_space_obs = linspace(-2.5, 1.5, 101);  % -2.57, 1.43 || -2.56, 1.44
    env.y_space_obs = linspace(-0.1, 3.9, 101);  % -0.17, 3.83 || -0.16, 3.84
    env.range_x_ctr = (6.5 - 2.5) / 2;
    env.range_y_ctr = (6.5 - 2.5) / 2;
    env.range_x_obs = (1.5 + 2.5) / 2;
    env.range_y_obs = (3.9 + 0.1) / 2;
    env.max_z_ctr = 35.0;
    env.max_z_obs = 8.0;
    env.max_grad_obs = 35.0;
    env.max_grad_ctr = 20.0;
    env.cbar_posi_ctr = [0.30, 0.58, 0.02, 0.30];
    env.cbar_posi_obs = [0.77, 0.28, 0.02, 0.30];
end
if prob == 2
    env.Y11 = [1.0, 0.0;
               0.0, 1.0];
    env.Y12 = [1.0, 0.0;
               0.0, 1.0];
    env.Y22 = [2.0, 0.0;
               0.0, 2.0];
    env.Y = [env.Y11,  env.Y12;
             env.Y12', env.Y22];
    env.x_space_ctr = linspace(2.5, 6.5, 101);
    env.y_space_ctr = linspace(2.5, 6.5, 101);
    env.x_space_obs = linspace(-2.5, 1.5, 101);  % -2.57, 1.43 || -2.56, 1.44
    env.y_space_obs = linspace(-0.1, 3.9, 101);  % -0.17, 3.83 || -0.16, 3.84
    env.range_x_ctr = (6.5 - 2.5) / 2;
    env.range_y_ctr = (6.5 - 2.5) / 2;
    env.range_x_obs = (1.5 + 2.5) / 2;
    env.range_y_obs = (3.9 + 0.1) / 2;
    env.max_z_ctr = 200.0;
    env.max_z_obs = 120.0;
    env.max_grad_obs = 300.0;
    env.max_grad_ctr = 200.0;
    env.cbar_posi_ctr = [0.30, 0.58, 0.02, 0.30];
    env.cbar_posi_obs = [0.77, 0.28, 0.02, 0.30];
end
if prob == 3
    env.Y11 = [1.0, 0.0;
               0.0, 1.0];
    env.Y12 = [1.0, -0.1;
               -0.1, 1.0];
    env.Y22 = [2.0, 0.0;
               0.0, 2.0];
    env.Y = [env.Y11,  env.Y12;
             env.Y12', env.Y22];
    env.x_space_ctr = linspace(2.5, 6.5, 101);
    env.y_space_ctr = linspace(2.5, 6.5, 101);
    env.x_space_obs = linspace(-2.5, 1.5, 101);  % -2.57, 1.43 || -2.56, 1.44
    env.y_space_obs = linspace(-0.1, 3.9, 101);  % -0.17, 3.83 || -0.16, 3.84
    env.range_x_ctr = (6.5 - 2.5) / 2;
    env.range_y_ctr = (6.5 - 2.5) / 2;
    env.range_x_obs = (1.5 + 2.5) / 2;
    env.range_y_obs = (3.9 + 0.1) / 2;
    env.max_z_ctr = 300.0;
    env.max_z_obs = 120.0;
    env.max_grad_obs = 300.0;
    env.max_grad_ctr = 200.0;
    env.cbar_posi_ctr = [0.30, 0.58, 0.02, 0.30];
    env.cbar_posi_obs = [0.77, 0.28, 0.02, 0.30];
end
if prob == 4
    env.Y11 = [1.0, 0.0;
               0.0, 1.0];
    env.Y12 = [0.0, -1.0;
               0.0, 0.0];
    env.Y22 = [2.0, 0.0;
               0.0, 2.0];
    env.Y = [env.Y11,  env.Y12;
             env.Y12', env.Y22];
    env.x_space_ctr = linspace(2.5, 6.5, 101);
    env.y_space_ctr = linspace(2.5, 6.5, 101);
    env.x_space_obs = linspace(-2.5, 1.5, 101);  % -2.57, 1.43 || -2.56, 1.44
    env.y_space_obs = linspace(-0.1, 3.9, 101);  % -0.17, 3.83 || -0.16, 3.84
    env.range_x_ctr = (6.5 - 2.5) / 2;
    env.range_y_ctr = (6.5 - 2.5) / 2;
    env.range_x_obs = (1.5 + 2.5) / 2;
    env.range_y_obs = (3.9 + 0.1) / 2;
    env.max_z_ctr = 300.0;
    env.max_z_obs = 120.0;
    env.max_grad_obs = 300.0;
    env.max_grad_ctr = 200.0;
    env.cbar_posi_ctr = [0.30, 0.58, 0.02, 0.30];
    env.cbar_posi_obs = [0.77, 0.28, 0.02, 0.30];
end
if prob == 5
    env.Y11 = [1.0, 0.0;
               0.0, 1.0];
    env.Y12 = [0.0, -2.0;
               -1.0, 0.0];
    env.Y22 = [2.0, 0.0;
               0.0, 2.0];
    env.Y = [env.Y11,  env.Y12;
             env.Y12', env.Y22];
    env.x_space_ctr = linspace(2.5, 6.5, 101);
    env.y_space_ctr = linspace(2.5, 6.5, 101);
    env.x_space_obs = linspace(-2.5, 1.5, 101);  % -2.57, 1.43 || -2.56, 1.44
    env.y_space_obs = linspace(-0.1, 3.9, 101);  % -0.17, 3.83 || -0.16, 3.84
    env.range_x_ctr = (6.5 - 2.5) / 2;
    env.range_y_ctr = (6.5 - 2.5) / 2;
    env.range_x_obs = (1.5 + 2.5) / 2;
    env.range_y_obs = (3.9 + 0.1) / 2;
    env.max_z_ctr = 300.0;
    env.max_z_obs = 120.0;
    env.max_grad_obs = 300.0;
    env.max_grad_ctr = 200.0;
    env.cbar_posi_ctr = [0.30, 0.58, 0.02, 0.30];
    env.cbar_posi_obs = [0.77, 0.28, 0.02, 0.30];
end
if prob == 6
    env.Y11 = [2.0, 0.0;
               0.0, 2.0];
    env.Y12 = [1.0, 0.0;
               0.0, 1.0];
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
%     env.cbar_posi_ctr = [0.30, 0.58, 0.02, 0.30];
    env.cbar_posi_ctr = [0.88, 0.24, 0.02, 0.30];
%     env.cbar_posi_obs = [0.77, 0.28, 0.02, 0.30];
    env.cbar_posi_obs = [0.88, 0.24, 0.02, 0.30];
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


%% generate data
% optimize observer
opt_x_obs = optimal_L(1);
opt_y_obs = optimal_L(2);

% rough generation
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
fprintf('rough: perf_obs = %f, grad_obs_min = %f\n', perf_obs, grad_obs_min);

% fine generation
for part = 2:num_part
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
    fprintf('fine: perf_obs = %f, grad_obs_min = %f\n', perf_obs, grad_obs_min);
end


% optimize controller
opt_x_ctr = optimal_K(1);
opt_y_ctr = optimal_K(2);

% rough generation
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
fprintf('rough: perf_ctr = %f, grad_ctr_min = %f\n', perf_ctr, grad_ctr_min);

% fine generation
for part = 2:num_part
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
    fprintf('fine: perf_ctr = %f, grad_ctr_min = %f\n', perf_ctr, grad_ctr_min);
end


%% plot figure 1
figure('Position',[250, 500, 400, 300]);
data_z_obs(isinf(data_z_obs)) = NaN;
% levels_obs = linspace(min(data_z_obs(:)), env.max_z_obs, 8);
levels_obs = linspace(env.min_z_obs, env.max_z_obs, 8);
contourf(data_x_obs, data_y_obs, data_z_obs, levels_obs);
cbar = colorbar;
cbar.Position = env.cbar_posi_obs;
colormap(parula);
bar_pos = cbar.Position;
annotation('textbox', ...
    [bar_pos(1)+bar_pos(3)+0.04, bar_pos(2)+bar_pos(4)+0.13, 0.0, 0.0], ...
    'String', 'cost', ...
    'HorizontalAlignment', 'center', ...
    'EdgeColor', 'none', ...
    'FontName', FontName, ...
    'FontSize', FontSizeLegend+2);

hold on;
text(opt_x_obs, opt_y_obs, sprintf('%.4f', perf_obs_opt), 'Color', 'r', ...
    'FontName', FontName, 'FontSize', FontSizeText, ...
    'VerticalAlignment', 'bottom', 'HorizontalAlignment', 'left');
text(min_x_obs, min_y_obs, sprintf('%.4f', perf_obs), 'Color', 'g', ...
    'FontName', FontName, 'FontSize', FontSizeText, ...
    'VerticalAlignment', 'top', 'HorizontalAlignment', 'left');
optScatter = scatter(opt_x_obs, opt_y_obs, 'r', 'o', 'filled');
minScatter = scatter(min_x_obs, min_y_obs, 'g', '*');
lgd_obs = legend([optScatter, minScatter], {'optimal observer', 'minimum point'});
set(lgd_obs, 'FontName', FontName, 'FontSize', FontSizeLegend, 'Location', 'northwest');
hold off;

ax = gca;
% ax.OuterPosition = [0, 0, 1, 1];
ax.Position = [0.18 0.22 0.68 0.72];
ax.FontName = FontName;
ax.FontSize = FontSizeTick;
xticks(ceil(min(env.x_space_obs)):1:floor(max(env.x_space_obs)));
yticks(ceil(min(env.y_space_obs)):1:floor(max(env.y_space_obs)));
ax.XAxis.TickLabelFormat = '%.1f';
ax.YAxis.TickLabelFormat = '%.1f';
xlabel('$l_{1}$', 'FontName', FontName, 'FontSize', FontSizeLabel, 'Interpreter', 'latex');
ylabel('$l_{2}$', 'FontName', FontName, 'FontSize', FontSizeLabel, 'Interpreter', 'latex');

fig = gcf;
fig.PaperPositionMode = 'auto';
fig_pos = fig.PaperPosition;
fig.PaperSize = [fig_pos(3), fig_pos(4)];
saveas(gcf, strcat(results, '\', sprintf('case_%d_obs.png', prob)));
% print(strcat(results, '\', sprintf('case_%d_obs.pdf', prob)),'-dpdf','-r300','-painters')
saveas(gcf, strcat(results, '\', sprintf('case_%d_obs.pdf', prob)));


%% plot figure 2
figure('Position',[700, 500, 400, 300]);
grad_z_obs(isinf(grad_z_obs)) = NaN;
% levels_obs = linspace(min(grad_z_obs(:)), env.max_grad_obs, 8);
levels_obs = linspace(env.min_grad_obs, env.max_grad_obs, 8);
contourf(data_x_obs, data_y_obs, grad_z_obs, levels_obs);
cbar = colorbar;
cbar.Position = env.cbar_posi_obs;
colormap(parula);
bar_pos = cbar.Position;
annotation('textbox', ...
    [bar_pos(1)+bar_pos(3)+0.04, bar_pos(2)+bar_pos(4)+0.13, 0.0, 0.0], ...
    'String', 'norm', ...
    'HorizontalAlignment', 'center', ...
    'EdgeColor', 'none', ...
    'FontName', FontName, ...
    'FontSize', FontSizeLegend+2);

hold on;
text(opt_x_obs, opt_y_obs, sprintf('%.4f', grad_obs_opt), 'Color', 'r', ...
    'FontName', FontName, 'FontSize', FontSizeText, ...
    'VerticalAlignment', 'bottom', 'HorizontalAlignment', 'left');
text(min_x_obs, min_y_obs, sprintf('%.4f', grad_obs_min), 'Color', 'g', ...
    'FontName', FontName, 'FontSize', FontSizeText, ...
    'VerticalAlignment', 'top', 'HorizontalAlignment', 'left');
optScatter = scatter(opt_x_obs, opt_y_obs, 'r', 'o', 'filled');
minScatter = scatter(min_x_obs, min_y_obs, 'g', '*');
lgd_obs = legend([optScatter, minScatter], {'optimal observer', 'minimum point'});
set(lgd_obs, 'FontName', FontName, 'FontSize', FontSizeLegend, 'Location', 'northwest');
hold off;

ax = gca;
% ax.OuterPosition = [0, 0, 1, 1];
ax.Position = [0.18 0.22 0.68 0.72];
ax.FontName = FontName;
ax.FontSize = FontSizeTick;
xticks(ceil(min(env.x_space_obs)):1:floor(max(env.x_space_obs)));
yticks(ceil(min(env.y_space_obs)):1:floor(max(env.y_space_obs)));
ax.XAxis.TickLabelFormat = '%.1f';
ax.YAxis.TickLabelFormat = '%.1f';
xlabel('$l_{1}$', 'FontName', FontName, 'FontSize', FontSizeLabel, 'Interpreter', 'latex');
ylabel('$l_{2}$', 'FontName', FontName, 'FontSize', FontSizeLabel, 'Interpreter', 'latex');

fig = gcf;
fig.PaperPositionMode = 'auto';
fig_pos = fig.PaperPosition;
fig.PaperSize = [fig_pos(3), fig_pos(4)];
saveas(gcf, strcat(results, '\', sprintf('grad_%d_obs.png', prob)));
% print(strcat(results, '\', sprintf('grad_%d_obs.pdf', prob)),'-dpdf','-r300','-painters')
saveas(gcf, strcat(results, '\', sprintf('grad_%d_obs.pdf', prob)));


%% plot figure 3
figure('Position',[250, 100, 400, 300]);
data_z_ctr(isinf(data_z_ctr)) = NaN;
% levels_ctr = linspace(min(data_z_ctr(:)), env.max_z_ctr, 8);
levels_ctr = linspace(env.min_z_ctr, env.max_z_ctr, 8);
contourf(data_x_ctr, data_y_ctr, data_z_ctr, levels_ctr);
cbar = colorbar;
cbar.Position = env.cbar_posi_ctr;
colormap(parula);
bar_pos = cbar.Position;
annotation('textbox', ...
    [bar_pos(1)+bar_pos(3)+0.04, bar_pos(2)+bar_pos(4)+0.13, 0.0, 0.0], ...
    'String', 'cost', ...
    'HorizontalAlignment', 'center', ...
    'EdgeColor', 'none', ...
    'FontName', FontName, ...
    'FontSize', FontSizeLegend+2);

hold on;
text(opt_x_ctr, opt_y_ctr, sprintf('%.4f', perf_ctr_opt), 'Color', 'r', ...
    'FontName', FontName, 'FontSize', FontSizeText, ...
    'VerticalAlignment', 'bottom', 'HorizontalAlignment', 'left');
text(min_x_ctr, min_y_ctr, sprintf('%.4f', perf_ctr), 'Color', 'g', ...
    'FontName', FontName, 'FontSize', FontSizeText, ...
    'VerticalAlignment', 'top', 'HorizontalAlignment', 'left');
optScatter = scatter(opt_x_ctr, opt_y_ctr, 'r', 'o', 'filled');
minScatter = scatter(min_x_ctr, min_y_ctr, 'g', '*');
lgd_ctr = legend([optScatter, minScatter], {'LQR controller', 'minimum point'});
set(lgd_ctr, 'FontName', FontName, 'FontSize', FontSizeLegend, 'Location', 'northwest');
hold off;

ax = gca;
% ax.OuterPosition = [0, 0, 1, 1];
ax.Position = [0.18 0.22 0.68 0.72];
ax.FontName = FontName;
ax.FontSize = FontSizeTick;
xticks(ceil(min(env.x_space_ctr)):1:floor(max(env.x_space_ctr)));
yticks(ceil(min(env.y_space_ctr)):1:floor(max(env.y_space_ctr)));
ax.XAxis.TickLabelFormat = '%.1f';
ax.YAxis.TickLabelFormat = '%.1f';
xlabel('$k_{1}$', 'FontName', FontName, 'FontSize', FontSizeLabel, 'Interpreter', 'latex');
ylabel('$k_{2}$', 'FontName', FontName, 'FontSize', FontSizeLabel, 'Interpreter', 'latex');

fig = gcf;
fig.PaperPositionMode = 'auto';
fig_pos = fig.PaperPosition;
fig.PaperSize = [fig_pos(3), fig_pos(4)];
saveas(gcf, strcat(results, '\', sprintf('case_%d_ctr.png', prob)));
saveas(gcf, strcat(results, '\', sprintf('case_%d_ctr.pdf', prob)));


%% plot figure 4
figure('Position',[700, 100, 400, 300]);
grad_z_ctr(isinf(grad_z_ctr)) = NaN;
% levels_ctr = linspace(min(grad_z_ctr(:)), env.max_grad_ctr, 8);
levels_ctr = linspace(env.min_grad_ctr, env.max_grad_ctr, 8);
contourf(data_x_ctr, data_y_ctr, grad_z_ctr, levels_ctr);
cbar = colorbar;
cbar.Position = env.cbar_posi_ctr;
colormap(parula);
bar_pos = cbar.Position;
annotation('textbox', ...
    [bar_pos(1)+bar_pos(3)+0.04, bar_pos(2)+bar_pos(4)+0.13, 0.0, 0.0], ...
    'String', 'norm', ...
    'HorizontalAlignment', 'center', ...
    'EdgeColor', 'none', ...
    'FontName', FontName, ...
    'FontSize', FontSizeLegend+2);

hold on;
text(opt_x_ctr, opt_y_ctr, sprintf('%.4f', grad_ctr_opt), 'Color', 'r', ...
    'FontName', FontName, 'FontSize', FontSizeText, ...
    'VerticalAlignment', 'bottom', 'HorizontalAlignment', 'left');
text(min_x_ctr, min_y_ctr, sprintf('%.4f', grad_ctr_min), 'Color', 'g', ...
    'FontName', FontName, 'FontSize', FontSizeText, ...
    'VerticalAlignment', 'top', 'HorizontalAlignment', 'left');
optScatter = scatter(opt_x_ctr, opt_y_ctr, 'r', 'o', 'filled');
minScatter = scatter(min_x_ctr, min_y_ctr, 'g', '*');
lgd_ctr = legend([optScatter, minScatter], {'LQR controller', 'minimum point'});
set(lgd_ctr, 'FontName', FontName, 'FontSize', FontSizeLegend, 'Location', 'northwest');
hold off;

ax = gca;
% ax.OuterPosition = [0, 0, 1, 1];
ax.Position = [0.18 0.22 0.68 0.72];
ax.FontName = FontName;
ax.FontSize = FontSizeTick;
xticks(ceil(min(env.x_space_ctr)):1:floor(max(env.x_space_ctr)));
yticks(ceil(min(env.y_space_ctr)):1:floor(max(env.y_space_ctr)));
ax.XAxis.TickLabelFormat = '%.1f';
ax.YAxis.TickLabelFormat = '%.1f';
xlabel('$k_{1}$', 'FontName', FontName, 'FontSize', FontSizeLabel, 'Interpreter', 'latex');
ylabel('$k_{2}$', 'FontName', FontName, 'FontSize', FontSizeLabel, 'Interpreter', 'latex');

fig = gcf;
fig.PaperPositionMode = 'auto';
fig_pos = fig.PaperPosition;
fig.PaperSize = [fig_pos(3), fig_pos(4)];
saveas(gcf, strcat(results, '\', sprintf('grad_%d_ctr.png', prob)));
saveas(gcf, strcat(results, '\', sprintf('grad_%d_ctr.pdf', prob)));

