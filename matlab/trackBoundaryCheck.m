function [violation, halfWidth, clearance] = trackBoundaryCheck(pose, task, p)
%TRACKBOUNDARYCHECK Conservative oriented-rectangle outer-edge check.
% Task 2 checks the two external road edges. The centre divider is not
% treated as an outer boundary because the required manoeuvre crosses it.

    theta = pose(3);
    halfWidth = abs(cos(theta))*p.vehicleWidth/2 ...
              + abs(sin(theta))*p.vehicleLength/2;
    if task == 1
        roadHalfWidth = p.laneWidth/2;
    elseif task == 2
        roadHalfWidth = p.laneWidth;
    else
        error('trackBoundaryCheck:InvalidTask', 'task must be 1 or 2.');
    end
    clearance = roadHalfWidth - p.tapeWidth/2 - abs(pose(2)) - halfWidth;
    violation = clearance <= 0;
end
