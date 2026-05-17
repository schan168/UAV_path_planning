function nextPosition = simpleMPC(currentPos, path, obstacles, lookahead)
    if isempty(path) || size(path, 1) < 2
        nextPosition = currentPos;
        return;
    end
    
    numPoints = min(lookahead, size(path, 1)-1);
    waypoints = path(2:numPoints+1, :);
    
    futureObstacles = cell(numPoints, 1);
    for i = 1:numPoints
        futureObstacles{i} = obstacles(:, 1:2) + i * obstacles(:, 3:4);
    end
    
    for i = 1:numPoints
        nextPos = waypoints(i, :);
        collisionFound = false;
        
        for j = 1:size(obstacles, 1)
            predictedPos = round(futureObstacles{i}(j, :));
            
            if all(nextPos == predictedPos)
                collisionFound = true;
                break;
            end
        end
        
        if ~collisionFound
            nextPosition = nextPos;
            return;
        end
    end
    
    nextPosition = waypoints(1, :);
end