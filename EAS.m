%% 10x10 Izgara Ortaminda Elitist Karinca Sistemi (EAS) ile Robot Yol Planlamasi
clc;
clear;
close all;

%% 1. Problem ve Izgara Ortami Tanimlamalari (Bolum 2.1)
grid_size = 10;
start_node = [1, 1];   % S (x, y)
goal_node  = [10, 10]; % G (x, y)

% Engel hucreleri (x, y) koordinatlari - Sekil 1 ile birebir ayni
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

%% 2. Algoritma Parametreleri
m     = 30;    % Karinca sayisi
alpha = 1;     % Feromon agirlik katsayisi
beta  = 2;     % Sezgisel bilgi agirlik katsayisi
rho   = 0.5;   % Buharlasma orani
Q     = 1;     % Feromon sabit katsayisi
tau0  = 0.1;   % Baslangic feromon yogunlugu
e     = 7;     % Elitist karinca agirlik katsayisi
T_max = 50;    % Maksimum iterasyon sayisi

%% 3. Feromon Matrisi ve Sezgisel Bilgi (Bolum 2.2)
num_nodes = grid_size * grid_size;
tau = ones(num_nodes, num_nodes) * tau0;

eta_node = zeros(1, num_nodes);
for x = 1:grid_size
    for y = 1:grid_size
        idx = sub2ind([grid_size, grid_size], x, y);
        d_jG = sqrt((x - goal_node(1))^2 + (y - goal_node(2))^2);
        eta_node(idx) = 1 / (d_jG + eps);
    end
end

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

%% 4. EAS Ana Dongusu
best_length = inf;
best_path = [];
best_path_idx = [];
best_iter = 0;
convergence = zeros(T_max, 1);

% Son iterasyondaki tum karincalarin yollarini kaydetmek icin
last_iter_paths = cell(m, 1);
last_iter_reached = false(m, 1);

start_idx = sub2ind([grid_size, grid_size], start_node(1), start_node(2));
goal_idx  = sub2ind([grid_size, grid_size], goal_node(1), goal_node(2));

rng(42); % Tekrarlanabilir sonuclar icin rastgelelik tohumu

tic;
for t = 1:T_max
    ant_paths = cell(m, 1);
    ant_lengths = inf(m, 1);

    for k = 1:m
        current_node = start_node;
        current_idx = start_idx;
        path = current_node;
        path_idx = current_idx;
        visited = false(1, num_nodes);
        visited(current_idx) = true;
        total_len = 0;

        while current_idx ~= goal_idx
            cx = current_node(1);
            cy = current_node(2);

            is_adj_obs = false;
            adj_dirs = [1,0; -1,0; 0,1; 0,-1];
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
            neighbors = [];
            neighbor_idx = [];
            neighbor_cost = [];

            for mv = 1:size(moves, 1)
                dx = moves(mv, 1);
                dy = moves(mv, 2);
                cost = moves(mv, 3);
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
                nidx = sub2ind([grid_size, grid_size], nx, ny);
                if visited(nidx)
                    continue;
                end

                neighbors = [neighbors; nx, ny];
                neighbor_idx = [neighbor_idx, nidx];
                neighbor_cost = [neighbor_cost, cost];
            end

            if isempty(neighbor_idx)
                total_len = inf;
                break;
            end

            probs = zeros(1, length(neighbor_idx));
            for j = 1:length(neighbor_idx)
                j_idx = neighbor_idx(j);
                probs(j) = (tau(current_idx, j_idx)^alpha) * (eta_node(j_idx)^beta);
            end
            probs = probs / sum(probs);

            sel = find(cumsum(probs) >= rand(), 1, 'first');
            next_node = neighbors(sel, :);
            next_idx = neighbor_idx(sel);
            step_cost = neighbor_cost(sel);

            path = [path; next_node];
            path_idx = [path_idx, next_idx];
            visited(next_idx) = true;
            total_len = total_len + step_cost;

            current_node = next_node;
            current_idx = next_idx;
        end

        % Son iterasyonda (t == T_max) tum karinca yollarini sakla
        if t == T_max
            last_iter_paths{k} = path;
            last_iter_reached(k) = (current_idx == goal_idx);
        end

        if current_idx == goal_idx
            ant_paths{k} = path_idx;
            ant_lengths(k) = total_len;
            if total_len < best_length
                best_length = total_len;
                best_path = path;
                best_path_idx = path_idx;
                best_iter = t;
            end
        end
    end

    % Feromon buharlasmasi - Denklem (2)
    tau = (1 - rho) * tau;

    % Karincalarin feromon katkisi - Denklem (4)
    for k = 1:m
        if ~isinf(ant_lengths(k))
            p_idx = ant_paths{k};
            delta_tau = Q / ant_lengths(k);
            for s = 1:(length(p_idx) - 1)
                u = p_idx(s);
                v = p_idx(s + 1);
                tau(u, v) = tau(u, v) + delta_tau;
                tau(v, u) = tau(v, u) + delta_tau;
            end
        end
    end

    % Elitist takviye - Denklem (3)
    if ~isinf(best_length)
        delta_tau_star = Q / best_length;
        for s = 1:(length(best_path_idx) - 1)
            u = best_path_idx(s);
            v = best_path_idx(s + 1);
            tau(u, v) = tau(u, v) + e * delta_tau_star;
            tau(v, u) = tau(v, u) + e * delta_tau_star;
        end
    end

    convergence(t) = best_length;
end
elapsed_time = toc;

%% 5. Sonuclari Yazdir
fprintf('=============================================\n');
fprintf('EAS Algoritmasi Sonuclari (10x10 Izgara)\n');
fprintf('=============================================\n');
fprintf('En kisa yol uzunlugu (L*): %.4f birim\n', best_length);
fprintf('Ilk ulasilan iterasyon   : %d\n', best_iter);
fprintf('Toplam calisma suresi    : %.4f saniye\n', elapsed_time);
fprintf('En iyi yol dugum sayisi  : %d\n', size(best_path, 1));
fprintf('Son turda hedefe ulasan  : %d / %d karinca\n', sum(last_iter_reached), m);
fprintf('En iyi yol (x,y):\n');
disp(best_path);

%% 6. Sekil 1: En Iyi Yol Grafigi
figure('Name', 'EAS En Iyi Yol', 'Color', 'w');
hold on;
axis([0.5, grid_size + 0.5, 0.5, grid_size + 0.5]);
axis square;
set(gca, 'XTick', 1:grid_size, 'YTick', 1:grid_size);
grid on;
xlabel('X (Column)');
ylabel('Y (Row)');
title(sprintf('10\\times10 Izgarada EAS En Iyi Yol (L* = %.4f)', best_length));

for i = 1:size(obstacles, 1)
    ox = obstacles(i, 1);
    oy = obstacles(i, 2);
    rectangle('Position', [ox-0.5, oy-0.5, 1, 1], 'FaceColor', [0.2 0.2 0.2], 'EdgeColor', 'k');
end

rectangle('Position', [start_node(1)-0.5, start_node(2)-0.5, 1, 1], 'FaceColor', [0.1 0.7 0.2], 'EdgeColor', 'k');
text(start_node(1), start_node(2), 'S', 'Color', 'w', 'FontWeight', 'bold', 'HorizontalAlignment', 'center');

rectangle('Position', [goal_node(1)-0.5, goal_node(2)-0.5, 1, 1], 'FaceColor', [0.8 0.1 0.1], 'EdgeColor', 'k');
text(goal_node(1), goal_node(2), 'G', 'Color', 'w', 'FontWeight', 'bold', 'HorizontalAlignment', 'center');

if ~isempty(best_path)
    plot(best_path(:, 1), best_path(:, 2), '-b', 'LineWidth', 2.5, 'Marker', 'o', 'MarkerFaceColor', 'y', 'MarkerSize', 6);
end
hold off;

%% 7. Sekil 2: Yakinsama Grafigi
figure('Name', 'EAS Yakinsama Grafigi', 'Color', 'w');
plot(1:T_max, convergence, '-r', 'LineWidth', 2);
grid on;
xlabel('Iterasyon Sayisi (t)');
ylabel('En Iyi Yol Uzunlugu (L*)');
title('EAS Algoritmasi Yakinsama Egrisi');

%% 8. Sekil 3: Son Iterasyondaki Tum Karincalarin Yollari (t = T_max)
figure('Name', 'EAS Son Iterasyon Karinca Yollari', 'Color', 'w');
hold on;
axis([0.5, grid_size + 0.5, 0.5, grid_size + 0.5]);
axis square;
set(gca, 'XTick', 1:grid_size, 'YTick', 1:grid_size);
grid on;
xlabel('X (Column)');
ylabel('Y (Row)');
title(sprintf('EAS Son Iterasyon (t = %d) - Tum Karincalarin Hareketi (%d/%d Ulasti)', ...
    T_max, sum(last_iter_reached), m));

for i = 1:size(obstacles, 1)
    ox = obstacles(i, 1);
    oy = obstacles(i, 2);
    rectangle('Position', [ox-0.5, oy-0.5, 1, 1], 'FaceColor', [0.2 0.2 0.2], 'EdgeColor', 'k');
end

rectangle('Position', [start_node(1)-0.5, start_node(2)-0.5, 1, 1], 'FaceColor', [0.1 0.7 0.2], 'EdgeColor', 'k');
text(start_node(1), start_node(2), 'S', 'Color', 'w', 'FontWeight', 'bold', 'HorizontalAlignment', 'center');

rectangle('Position', [goal_node(1)-0.5, goal_node(2)-0.5, 1, 1], 'FaceColor', [0.8 0.1 0.1], 'EdgeColor', 'k');
text(goal_node(1), goal_node(2), 'G', 'Color', 'w', 'FontWeight', 'bold', 'HorizontalAlignment', 'center');

for k = 1:m
    p = last_iter_paths{k};
    if isempty(p)
        continue;
    end
    if last_iter_reached(k)
        % Hedefe ulasanlar (gri ince cizgi)
        plot(p(:, 1), p(:, 2), '-', 'Color', [0.4 0.4 0.4], 'LineWidth', 1.2);
    else
        % Cikmaz sokakta kalanlar (turuncu kesikli cizgi)
        plot(p(:, 1), p(:, 2), '--', 'Color', [0.9 0.4 0.1], 'LineWidth', 1.2);
    end
end

if ~isempty(best_path)
    plot(best_path(:, 1), best_path(:, 2), '-b', 'LineWidth', 2.5);
end
hold off;