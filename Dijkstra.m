%% 10x10 Izgara Ortaminda Dijkstra Algoritmasi (MATLAB 2016 Uyumlu)
clc;
clear;
close all;

%% 1. Problem ve Izgara Ortami Tanimlamalari (EAS ve KKO ile birebir ayni)
grid_size = 10;
start_node = [1, 1];   % S (x, y)
goal_node  = [10, 10]; % G (x, y)

obstacles = [
    3, 7;
    4, 9;
    7, 3;
    9, 4;
    9, 9;
    1, 9;
    9, 1;
    8, 10
];

obs_map = zeros(grid_size, grid_size);
for i = 1:size(obstacles, 1)
    obs_map(obstacles(i, 1), obstacles(i, 2)) = 1;
end

% 8 komsuluk: [dx, dy, maliyet]
moves = [
     1,  0, 1;
    -1,  0, 1;
     0,  1, 1;
     0, -1, 1;
     1,  1, sqrt(2);
     1, -1, sqrt(2);
    -1,  1, sqrt(2);
    -1, -1, sqrt(2)
];

num_nodes = grid_size * grid_size;
start_idx = sub2ind([grid_size, grid_size], start_node(1), start_node(2));
goal_idx  = sub2ind([grid_size, grid_size], goal_node(1), goal_node(2));
adj_dirs  = [1,0; -1,0; 0,1; 0,-1];

%% 2. Dijkstra Algoritmasi Ana Dongusu
tic;
g_score = inf(1, num_nodes);
parent  = zeros(1, num_nodes);
closed  = false(1, num_nodes);
open_list = start_idx;

g_score(start_idx) = 0;

dijk_exp = 0;
while ~isempty(open_list)
    [~, min_pos] = min(g_score(open_list));
    current_idx = open_list(min_pos);
    open_list(min_pos) = [];

    if current_idx == goal_idx
        break;
    end

    closed(current_idx) = true;
    dijk_exp = dijk_exp + 1;

    [cx, cy] = ind2sub([grid_size, grid_size], current_idx);

    is_adj_obs = false;
    for d = 1:4
        ax = cx + adj_dirs(d, 1);
        ay = cy + adj_dirs(d, 2);
        if ax >= 1 && ax <= grid_size && ay >= 1 && ay <= grid_size
            if obs_map(ax, ay) == 1
                is_adj_obs = true;
                break;
            end
        end
    end

    for mv = 1:size(moves, 1)
        dx = moves(mv, 1);
        dy = moves(mv, 2);
        nx = cx + dx;
        ny = cy + dy;

        if nx < 1 || nx > grid_size || ny < 1 || ny > grid_size
            continue;
        end
        if obs_map(nx, ny) == 1
            continue;
        end
        if is_adj_obs && (abs(dx) == 1 && abs(dy) == 1)
            continue;
        end
        v = sub2ind([grid_size, grid_size], nx, ny);
        if closed(v)
            continue;
        end

        tentative_g = g_score(current_idx) + moves(mv, 3);
        if tentative_g < g_score(v)
            parent(v) = current_idx;
            g_score(v) = tentative_g;
            if ~ismember(v, open_list)
                open_list(end+1) = v;
            end
        end
    end
end
dijk_time = toc;
dijk_len = g_score(goal_idx);

dijk_path = [];
if ~isinf(dijk_len)
    curr = goal_idx;
    while curr ~= 0
        [px, py] = ind2sub([grid_size, grid_size], curr);
        dijk_path = [px, py; dijk_path];
        curr = parent(curr);
    end
end

%% 3. Sonuclari Command Window'a Yazdir
fprintf('=============================================\n');
fprintf('Dijkstra Algoritmasi Sonuclari (10x10 Izgara)\n');
fprintf('=============================================\n');
fprintf('En kisa yol uzunlugu (L*): %.4f birim\n', dijk_len);
fprintf('Kesfedilen dugum sayisi  : %d\n', dijk_exp);
fprintf('Toplam calisma suresi    : %.4f saniye\n', dijk_time);
fprintf('En iyi yol dugum sayisi  : %d\n', size(dijk_path, 1));
fprintf('En iyi yol (x,y):\n');
disp(dijk_path);

%% 4. Sekil: Dijkstra En Iyi Yol
figure('Name', 'Dijkstra En Iyi Yol', 'Color', 'w');
hold on;
axis([0.5, grid_size + 0.5, 0.5, grid_size + 0.5]);
axis square;
set(gca, 'XTick', 1:grid_size, 'YTick', 1:grid_size);
grid on;
xlabel('X (Column)');
ylabel('Y (Row)');
title(sprintf('10\\times10 Izgarada Dijkstra En Iyi Yol (L* = %.4f)', dijk_len));

for i = 1:size(obstacles, 1)
    ox = obstacles(i, 1);
    oy = obstacles(i, 2);
    rectangle('Position', [ox-0.5, oy-0.5, 1, 1], 'FaceColor', [0.2 0.2 0.2], 'EdgeColor', 'k');
end

rectangle('Position', [start_node(1)-0.5, start_node(2)-0.5, 1, 1], 'FaceColor', [0.1 0.7 0.2], 'EdgeColor', 'k');
text(start_node(1), start_node(2), 'S', 'Color', 'w', 'FontWeight', 'bold', 'HorizontalAlignment', 'center');

rectangle('Position', [goal_node(1)-0.5, goal_node(2)-0.5, 1, 1], 'FaceColor', [0.8 0.1 0.1], 'EdgeColor', 'k');
text(goal_node(1), goal_node(2), 'G', 'Color', 'w', 'FontWeight', 'bold', 'HorizontalAlignment', 'center');

if ~isempty(dijk_path)
    plot(dijk_path(:, 1), dijk_path(:, 2), '-m', 'LineWidth', 2.5, 'Marker', 'o', 'MarkerFaceColor', 'y', 'MarkerSize', 6);
end
hold off;