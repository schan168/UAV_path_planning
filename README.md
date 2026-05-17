# UAV Path Planning

This repository contains MATLAB code for UAV path planning and obstacle avoidance.

## Included Files
- `matlab_code.m`: A* path planning demo and visualization
- `simpleMPC.m`: MPC-style local waypoint selection with obstacle prediction
- `trainAvoidanceNN.m`: Trains neural network for emergency avoidance and saves `avoidanceNN.mat`
- `integratedControl.m`: Combines MPC and NN avoidance logic
- `MAE 598 - Project Document.pdf`: Project documentation/report
- `.gitignore`: Git ignore rules for MATLAB generated files

## Requirements
- MATLAB (R2021a or newer recommended)
- Deep Learning Toolbox

## Run Steps
1. Open this folder in MATLAB.
2. Run A* planning demo:

```matlab
matlab_code
```

3. Train avoidance model:

```matlab
net = trainAvoidanceNN;
```

4. Use integrated controller:

```matlab
nextPos = integratedControl(currentPos, path, obstacles, staticMap);
```

## Suggested GitHub Repository Name
`uav_path_planning`
