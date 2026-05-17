% A* Algorithm for UAV Path Planning

% Define the 2D grid world
% Create a grid world with obstacles (1 = obstacle, 0 = free space)
function matlab_code()
    % Define grid size
    gridSize = 20; % 20x20 grid
    
    % Create an empty grid
    %gridMap = zeros(gridSize, gridSize);
    
    % Add some obstacles (you can customize this)
    % Method 1: Manual obstacle placement
    %gridMap(5:10, 5) = 1;  % Vertical wall
    %gridMap(5, 5:15) = 1;  % Horizontal wall
    %gridMap(10:15, 15) = 1; % Another wall
    %gridMap(15, 10:15) = 1; % Another wall
    
    gridMap = (rand(gridSize, gridSize) < 0.3); % 30% of cells are obstacles
   
    start = [1, 2];
    goal = [20, 18];
    
    if gridMap(start(1), start(2)) == 1
        error('Start position is inside an obstacle');
    end
    
    if gridMap(goal(1), goal(2)) == 1
        error('Goal position is inside an obstacle');
    end
    
    % Run A* algorithm
    [path, expanded] = astar(gridMap, start, goal);
    
    % Visualize the results
    visualizePath(gridMap, start, goal, path, expanded);
end

% A* Algorithm Implementation
function [path, expanded] = astar(gridMap, start, goal)
    % Reads the grid dimensions
    [rows, cols] = size(gridMap);
    
    % Initialize
    openSet = [];  %keeps track of plaecs we wanna explaore next
    closedSet = false(rows, cols); %remembers places weve already fully explored
    expanded = false(rows, cols); %which all position it considered while finding path
    
    % Cost arrays
    gScore = inf(rows, cols); % Cost from start to current
    gScore(start(1), start(2)) = 0;
    
    fScore = inf(rows, cols); % Estimated cost from start to goal through current
    fScore(start(1), start(2)) = heuristic(start, goal);
    
    % Parent pointers for path reconstruction
    parent = zeros(rows, cols, 2);
    
    % Add start to open set
    openSet = [openSet; start];
    
    % Define possible movements (8-connectivity)
    movements = [-1 -1; -1 0; -1 1; 0 -1; 0 1; 1 -1; 1 0; 1 1];
    movementCost = [sqrt(2), 1, sqrt(2), 1, 1, sqrt(2), 1, sqrt(2)]; % Diagonal cost = sqrt(2)
    
    % Main loop
    while ~isempty(openSet)
        % Find the node with lowest estimated cost
        [~, minIdx] = min(fScore(sub2ind(size(fScore), openSet(:,1), openSet(:,2))));
        current = openSet(minIdx, :);
        
        % Check if we've reached the goal
        if isequal(current, goal)
            % We found the path
            path = reconstructPath(parent, start, goal);
            return;
        end
        
        % Remove current from openSet
        openSet(minIdx, :) = [];
        
        % Add current to closedSet
        closedSet(current(1), current(2)) = true;
        
        % Mark as expanded for visualization
        expanded(current(1), current(2)) = true;
        
        % Explore neighbors
        for i = 1:size(movements, 1)
            neighbor = current + movements(i, :);
            
            % SKIP NEIGHBOURS THAT ARE OUTSIDE MAP, INSODE OBSTACLES AND
            % ALREADY EXPLORED
            if neighbor(1) < 1 || neighbor(1) > rows || neighbor(2) < 1 || neighbor(2) > cols
                continue; % Outside grid
            end
            
            if gridMap(neighbor(1), neighbor(2)) == 1
                continue; % Obstacle
            end
            
            if closedSet(neighbor(1), neighbor(2))
                continue; % Already explored
            end
            
            % Calculate HOW costly it is to reach goal
            tentativeGScore = gScore(current(1), current(2)) + movementCost(i);
            
            % Check if this is a better path
            if tentativeGScore < gScore(neighbor(1), neighbor(2))
                % Record this path
                parent(neighbor(1), neighbor(2), :) = current;
                gScore(neighbor(1), neighbor(2)) = tentativeGScore;
                fScore(neighbor(1), neighbor(2)) = tentativeGScore + heuristic(neighbor, goal);
                
                % Add to openSet aadding new places to explore
                if ~any(openSet(:,1) == neighbor(1) & openSet(:,2) == neighbor(2))
                    openSet = [openSet; neighbor];
                end
            end
        end
    end
    
    % If we get here, no path was found
    path = [];
    warning('No path found from start to goal.');
end
%two helper funtions
% Manhattan distance heuristic.. This function tells you how many steps it would take to walk from your spot to your friend's spot if you can only walk up, down, left, or right (no diagonal moves).
function h = heuristic(a, b)
    h = abs(a(1) - b(1)) + abs(a(2) - b(2));
end

% Reconstruct the path from the parent matrix- basically remebers all
% possible ways to get to a goal
function path = reconstructPath(parent, start, goal)
    path = goal;
    current = goal;
    
    while ~isequal(current, start)
        current = squeeze(parent(current(1), current(2), :))';
        path = [current; path];
    end
end

% Visualize the path and exploration
function visualizePath(gridMap, start, goal, path, expanded)
    figure;
    hold on;
    
    % Plot the grid
    imagesc(gridMap);
    colormap([1 1 1; 0 0 0]); % White for free space, black for obstacles
    
    % Plot expanded nodes
    [rows, cols] = find(expanded);
    plot(cols, rows, 'c.', 'MarkerSize', 10);
    
    % Plot the path
    if ~isempty(path)
        plot(path(:, 2), path(:, 1), 'r-', 'LineWidth', 2);
        plot(path(:, 2), path(:, 1), 'ro', 'MarkerSize', 6);
    end
    
    % Plot start and goal
    plot(start(2), start(1), 'go', 'MarkerSize', 10, 'LineWidth', 2);
    plot(goal(2), goal(1), 'mo', 'MarkerSize', 10, 'LineWidth', 2);
    
    % Customize the plot
    set(gca, 'GridLineStyle', '-');
    set(gca, 'XGrid', 'on', 'YGrid', 'on');
    
    axis equal;
    axis([0.5 size(gridMap, 2)+0.5 0.5 size(gridMap, 1)+0.5]);
    title('A* Path Planning for UAV');
    legend('Expanded Nodes', 'Path', 'Path Points', 'Start', 'Goal', 'Location', 'Best');
    xlabel('X');
    ylabel('Y');
    
    hold off;
end
