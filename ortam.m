%% 10x10 Grid Environment Plot (Robot Path Planning)
clear; clc; close all;

% Grid size
grid_size = 10;

% Start, Goal, and Obstacle coordinates (row, col) -> (Y, X)
start_node = [1, 1];
goal_node  = [10, 10];
obstacles  = [
    3, 7;
    4, 9;
    7, 3;
    9, 4;
    9, 9;
    1, 9;
    9, 1;
    8, 10
];

% Create figure window
figure('Color', 'w', 'Position', [200, 100, 650, 650]);
hold on;

% 1. Draw all cells (10x10)
for r = 1:grid_size
    for c = 1:grid_size
        % x-axis is column (c), y-axis is row (r)
        rectangle('Position', [c-0.5, r-0.5, 1, 1], ...
                  'FaceColor', [1 1 1], ...
                  'EdgeColor', [0.3 0.3 0.3], ...
                  'LineWidth', 1);
    end
end

% 2. Draw obstacles in dark gray
for i = 1:size(obstacles, 1)
    r = obstacles(i, 1);
    c = obstacles(i, 2);
    rectangle('Position', [c-0.5, r-0.5, 1, 1], ...
              'FaceColor', [0.2 0.2 0.2], ...
              'EdgeColor', [0 0 0], ...
              'LineWidth', 1.2);
end

% 3. Draw Start node in green
rectangle('Position', [start_node(2)-0.5, start_node(1)-0.5, 1, 1], ...
          'FaceColor', [0.2 0.75 0.3], ...
          'EdgeColor', [0 0.4 0], ...
          'LineWidth', 1.5);
text(start_node(2), start_node(1), 'S', ...
     'Color', 'w', 'FontSize', 14, 'FontWeight', 'bold', ...
     'HorizontalAlignment', 'center', 'VerticalAlignment', 'middle');

% 4. Draw Goal node in red
rectangle('Position', [goal_node(2)-0.5, goal_node(1)-0.5, 1, 1], ...
          'FaceColor', [0.85 0.2 0.2], ...
          'EdgeColor', [0.5 0 0], ...
          'LineWidth', 1.5);
text(goal_node(2), goal_node(1), 'G', ...
     'Color', 'w', 'FontSize', 14, 'FontWeight', 'bold', ...
     'HorizontalAlignment', 'center', 'VerticalAlignment', 'middle');

% Axis settings
axis equal;
axis([0.5, grid_size+0.5, 0.5, grid_size+0.5]);
set(gca, 'XTick', 1:grid_size, 'YTick', 1:grid_size, ...
         'FontSize', 11, 'FontWeight', 'bold', 'Box', 'on', 'LineWidth', 1.5);

% Title and Axis Labels (English)
xlabel('X (Column)', 'FontSize', 12, 'FontWeight', 'bold');
ylabel('Y (Row)', 'FontSize', 12, 'FontWeight', 'bold');
title('10\times10 Grid Environment and Obstacle Layout', 'FontSize', 14, 'FontWeight', 'bold');

% Dummy patches for Legend
h1 = patch(NaN, NaN, [0.2 0.75 0.3], 'EdgeColor', [0 0.4 0]);
h2 = patch(NaN, NaN, [0.85 0.2 0.2], 'EdgeColor', [0.5 0 0]);
h3 = patch(NaN, NaN, [0.2 0.2 0.2], 'EdgeColor', [0 0 0]);
legend([h1, h2, h3], {'Start (1,1)', 'Goal (10,10)', 'Obstacle'}, ...
       'Location', 'northoutside', 'Orientation', 'horizontal', 'FontSize', 11);

hold off;

% Save as high-resolution PNG (for the paper)
% print('10x10_Grid_Environment', '-dpng', '-r300');