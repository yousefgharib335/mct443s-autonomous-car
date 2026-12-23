function scan = lidarSensor(pose, p)
%LIDARSENSOR Simulate a 2-D LiDAR scan by ray casting against rectangular boxes.
% Output ranges are measured from the LiDAR origin, in the robot frame.

    angles = linspace(p.lidarMinAngle,p.lidarMaxAngle,p.lidarSamples);
    ranges = p.lidarMaxRange*ones(size(angles));
    theta = pose(3);
    originX = pose(1) + p.lidarMountX*cos(theta);
    originY = pose(2) + p.lidarMountX*sin(theta);

    for k = 1:numel(angles)
        globalAngle = theta + angles(k);
        dx = cos(globalAngle);
        dy = sin(globalAngle);
        nearest = p.lidarMaxRange;
        for j = 1:size(p.obstacles,1)
            cx = p.obstacles(j,1); cy = p.obstacles(j,2);
            xmin = cx-p.obstacleLength/2; xmax = cx+p.obstacleLength/2;
            ymin = cy-p.obstacleWidth/2;  ymax = cy+p.obstacleWidth/2;
            [hit,t] = rayBoxIntersection(originX,originY,dx,dy,xmin,xmax,ymin,ymax);
            if hit && t >= p.lidarMinRange && t < nearest
                nearest = t;
            end
        end
        ranges(k) = nearest;
    end
    scan = struct('angles',angles,'ranges',ranges, ...
                  'rangeMin',p.lidarMinRange,'rangeMax',p.lidarMaxRange);
end

function [hit,tNear] = rayBoxIntersection(ox,oy,dx,dy,xmin,xmax,ymin,ymax)
    tmin = -inf; tmax = inf;
    if abs(dx) < 1e-12
        if ox < xmin || ox > xmax, hit=false; tNear=inf; return; end
    else
        tx1 = (xmin-ox)/dx; tx2 = (xmax-ox)/dx;
        tmin = max(tmin,min(tx1,tx2));
        tmax = min(tmax,max(tx1,tx2));
    end
    if abs(dy) < 1e-12
        if oy < ymin || oy > ymax, hit=false; tNear=inf; return; end
    else
        ty1 = (ymin-oy)/dy; ty2 = (ymax-oy)/dy;
        tmin = max(tmin,min(ty1,ty2));
        tmax = min(tmax,max(ty1,ty2));
    end
    hit = (tmax >= max(tmin,0));
    if hit, tNear = max(tmin,0); else, tNear = inf; end
end
