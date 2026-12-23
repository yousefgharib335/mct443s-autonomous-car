function clearance = rectangleClearance(robotPose, robotLength, robotWidth, ...
                                        obstacleCentre, obstacleLength, obstacleWidth)
%RECTANGLECLEARANCE Euclidean distance between two non-overlapping rectangles.
% Returns zero during overlap/touching.

    if rectanglesOverlap(robotPose, robotLength, robotWidth, ...
                         obstacleCentre, obstacleLength, obstacleWidth)
        clearance = 0;
        return;
    end
    theta = robotPose(3);
    R = [cos(theta), -sin(theta); sin(theta), cos(theta)];
    robotLocal = [-robotLength/2 -robotWidth/2; ...
                   robotLength/2 -robotWidth/2; ...
                   robotLength/2  robotWidth/2; ...
                  -robotLength/2  robotWidth/2]';
    robotPoly = bsxfun(@plus, (R*robotLocal)', robotPose(1:2)');
    obsX = obstacleCentre(1); obsY = obstacleCentre(2);
    obstaclePoly = [obsX-obstacleLength/2, obsY-obstacleWidth/2; ...
                    obsX+obstacleLength/2, obsY-obstacleWidth/2; ...
                    obsX+obstacleLength/2, obsY+obstacleWidth/2; ...
                    obsX-obstacleLength/2, obsY+obstacleWidth/2];

    clearance = inf;
    for i = 1:4
        clearance = min(clearance, pointPolygonEdgeDistance(robotPoly(i,:), obstaclePoly));
        clearance = min(clearance, pointPolygonEdgeDistance(obstaclePoly(i,:), robotPoly));
    end
end

function best = pointPolygonEdgeDistance(point, polygon)
    best = inf;
    for edge = 1:4
        a = polygon(edge,:);
        b = polygon(mod(edge,4)+1,:);
        segment = b-a;
        denominator = dot(segment,segment);
        if denominator <= eps
            projection = a;
        else
            fraction = max(0,min(1,dot(point-a,segment)/denominator));
            projection = a+fraction*segment;
        end
        best = min(best, norm(point-projection));
    end
end
