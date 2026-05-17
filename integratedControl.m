function nextPosition = integratedControl(currentPos, path, obstacles, staticMap)
    persistent net;
    if isempty(net)
        if exist('avoidanceNN.mat', 'file')
            load('avoidanceNN.mat', 'net');
        else
            net = trainAvoidanceNN();
        end
    end
    
    mpcNextPos = simpleMPC(currentPos, path, obstacles, 5);
    
    emergencySituation = false;
    for i = 1:size(obstacles, 1)
        distance = norm(currentPos - obstacles(i, 1:2));
        if distance < 2
            emergencySituation = true;
            break;
        end
    end
    
    if emergencySituation
        nnInput = zeros(1, 9);
        nnInput(1:2) = currentPos;
        
        for i = 1:min(3, size(obstacles, 1))
            idx = 3 + (i-1)*3;
            nnInput(idx:idx+2) = [obstacles(i, 1:2), obstacles(i, 3:4)];
        end
        
        avoidDirection = predict(net, nnInput);
        
        nnNextPos = currentPos + round(avoidDirection);
        
        gridSize = size(staticMap, 1);
        nnNextPos = max(1, min(gridSize, nnNextPos));
        
        if staticMap(round(nnNextPos(1)), round(nnNextPos(2))) == 0
            nextPosition = nnNextPos;
        else
            nextPosition = currentPos;
        end
    else
        nextPosition = mpcNextPos;
    end
end