function imageGray = cameraSensor(pose, p, task)
%CAMERASENSOR Render a virtual grayscale view of the complete road.
% Task 1: both boundaries of the single lane.
% Task 2: both outer boundaries AND the shared centre marking are rendered;
%         the camera does not receive the controller's selected lane.

    if nargin < 3
        task = 1;
    end
    H = p.cameraHeight;
    W = p.cameraWidth;
    imageGray = uint8(220 * ones(H, W));
    focal = (W/2) / tan(p.cameraFOV/2);
    firstRow = max(1, floor(p.cameraRowStart*H));
    lastRow  = min(H, ceil(p.cameraRowEnd*H));
    cx = (W+1)/2;

    if task == 1
        roadBoundaries = [-p.laneWidth/2, p.laneWidth/2];
    elseif task == 2
        roadBoundaries = [-p.laneWidth, 0, p.laneWidth];
    else
        error('cameraSensor:InvalidTask', 'task must be 1 or 2.');
    end

    for row = firstRow:lastRow
        fraction = (row-firstRow) / max(1, (lastRow-firstRow));
        forwardDistance = p.cameraFarDistance ... % perspective proxy
                          - (p.cameraFarDistance-p.cameraNearDistance)*fraction;
        for boundary = roadBoundaries
            lateralBody = (boundary-pose(2))*cos(pose(3)) ...
                          - (forwardDistance+p.cameraMountX)*sin(pose(3));
            u = cx - focal*lateralBody/forwardDistance;
            halfWidthPx = max(1, ceil(focal*(p.tapeWidth/2)/forwardDistance));
            col1 = max(1, round(u)-halfWidthPx);
            col2 = min(W, round(u)+halfWidthPx);
            if col1 <= col2
                imageGray(row, col1:col2) = 0;
            end
        end
    end
end
