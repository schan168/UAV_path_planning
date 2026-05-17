function net = trainAvoidanceNN()
    numSamples = 1000;
    
    inputs = zeros(numSamples, 9);
    
    outputs = zeros(numSamples, 2);
    
    for i = 1:numSamples
        uavX = randi(20);
        uavY = randi(20);
        
        obsX = randi(20);
        obsY = randi(20);
        obsVx = randi(3) - 2;
        obsVy = randi(3) - 2;
        
        inputs(i, :) = [uavX, uavY, obsX, obsY, obsVx, obsVy, 0, 0, 0];
        
        futureObsX = obsX + obsVx;
        futureObsY = obsY + obsVy;
        
        avoidX = uavX - futureObsX;
        avoidY = uavY - futureObsY;
        
        magnitude = sqrt(avoidX^2 + avoidY^2);
        if magnitude > 0
            avoidX = avoidX / magnitude;
            avoidY = avoidY / magnitude;
        end
        
        outputs(i, :) = [avoidX, avoidY];
    end
    
    layers = [
        featureInputLayer(9)
        fullyConnectedLayer(20)
        reluLayer
        fullyConnectedLayer(2)
        regressionLayer
    ];
    
    options = trainingOptions('adam', ...
        'MaxEpochs', 30, ...
        'Verbose', true, ...
        'Plots', 'training-progress');
    
    net = trainNetwork(inputs, outputs, layers, options);
    
    save('avoidanceNN.mat', 'net');
end