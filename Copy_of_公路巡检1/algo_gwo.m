function path = algo_gwo(pts, max_iter, num_wolves)
%% algo_gwo - 灰狼优化算法 (Grey Wolf Optimizer) 用于三维路径规划
% 
% 参考文献: Mirjalili, S., et al. "Grey Wolf Optimizer", Advances in Engineering Software, 2014.
% 逻辑: 模拟狼群围捕猎物。Alpha, Beta, Delta 狼引导搜索。
% 适配: 将连续空间的 GWO 适配为离散 TSP 路径优化问题 (基于排序编码)。

    if nargin < 2, max_iter = 100; end
    if nargin < 3, num_wolves = 30; end

    N = size(pts, 1);
    dim = N; % 维度等于点的数量 (优化访问顺序)
    
    % 初始化狼群位置 (0-1之间的随机数，代表排序优先级)
    Positions = rand(num_wolves, dim);
    
    % 初始化 Alpha, Beta, Delta
    Alpha_pos = zeros(1, dim); Alpha_score = inf;
    Beta_pos = zeros(1, dim);  Beta_score = inf;
    Delta_pos = zeros(1, dim); Delta_score = inf;
    
    for iter = 1:max_iter
        a = 2 - iter * (2 / max_iter); % 线性收敛因子 2 -> 0
        
        for i = 1:num_wolves
            % 1. 解码当前狼的位置 -> 路径
            [~, route_idx] = sort(Positions(i, :));
            
            % 2. 计算适应度 (路径长度)
            % 这里简化为欧氏距离，因为 GWO 主要对比几何路径能力
            current_len = 0;
            for k = 1:N-1
                current_len = current_len + norm(pts(route_idx(k), :) - pts(route_idx(k+1), :));
            end
            
            % 3. 更新 Alpha, Beta, Delta
            if current_len < Alpha_score
                Alpha_score = current_len; Alpha_pos = Positions(i, :);
            elseif current_len < Beta_score
                Beta_score = current_len; Beta_pos = Positions(i, :);
            elseif current_len < Delta_score
                Delta_score = current_len; Delta_pos = Positions(i, :);
            end
        end
        
        % 4. 位置更新 (GWO 核心公式)
        for i = 1:num_wolves
            for j = 1:dim
                % 对 Alpha 的包围
                r1 = rand; r2 = rand;
                A1 = 2*a*r1 - a; C1 = 2*r2;
                D_alpha = abs(C1*Alpha_pos(j) - Positions(i,j));
                X1 = Alpha_pos(j) - A1*D_alpha;
                
                % 对 Beta 的包围
                r1 = rand; r2 = rand;
                A2 = 2*a*r1 - a; C2 = 2*r2;
                D_beta = abs(C2*Beta_pos(j) - Positions(i,j));
                X2 = Beta_pos(j) - A2*D_beta;
                
                % 对 Delta 的包围
                r1 = rand; r2 = rand;
                A3 = 2*a*r1 - a; C3 = 2*r2;
                D_delta = abs(C3*Delta_pos(j) - Positions(i,j));
                X3 = Delta_pos(j) - A3*D_delta;
                
                % 更新位置
                Positions(i,j) = (X1 + X2 + X3) / 3;
            end
        end
    end
    
    % 输出最优路径
    [~, best_route_idx] = sort(Alpha_pos);
    path = pts(best_route_idx, :);
    
    % GWO 同样缺乏通信高度感知，设为固定安全高度
    path(:, 3) = path(:, 3) + 50;
end