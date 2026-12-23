function overlap = rectanglesOverlap(robotPose, robotLength, robotWidth, ...
                                     obstacleCentre, obstacleLength, obstacleWidth)
%RECTANGLESOVERLAP Exact 2-D oriented-rectangle intersection using SAT.
% The robot rectangle rotates with robotPose(3); the obstacle is axis-aligned.

    theta = robotPose(3);
    robotForward = [cos(theta); sin(theta)];
    robotLateral = [-sin(theta); cos(theta)];
    worldX = [1; 0];
    worldY = [0; 1];
    delta = obstacleCentre(:)-robotPose(1:2);
    axesToCheck = [robotForward, robotLateral, worldX, worldY];
    robotHalf = [robotLength/2, robotWidth/2];
    obstacleHalf = [obstacleLength/2, obstacleWidth/2];
    overlap = true;

    for i = 1:4
        axis = axesToCheck(:,i);
        separation = abs(dot(delta, axis));
        robotRadius = robotHalf(1)*abs(dot(robotForward,axis)) ...
                    + robotHalf(2)*abs(dot(robotLateral,axis));
        obstacleRadius = obstacleHalf(1)*abs(dot(worldX,axis)) ...
                       + obstacleHalf(2)*abs(dot(worldY,axis));
        if separation > robotRadius+obstacleRadius+1e-12
            overlap = false;
            return;
        end
    end
end
