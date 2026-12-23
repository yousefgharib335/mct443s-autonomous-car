function clusters = lidarObstacleClusters(scan, p)
%LIDAROBSTACLECLUSTERS Cluster adjacent LiDAR returns like obstacle_detector.py.
% Each output row is [x y] in the LiDAR frame.

    valid = isfinite(scan.ranges) & scan.ranges >= scan.rangeMin & scan.ranges < scan.rangeMax;
    clusters = zeros(0,2);
    current = [];
    previousRange = NaN;
    for i = 1:numel(scan.ranges)
        r = scan.ranges(i);
        if valid(i) && (isempty(current) || abs(r-previousRange) <= p.lidarClusterJump)
            a = scan.angles(i);
            current(end+1,:) = [r*cos(a), r*sin(a)]; %#ok<AGROW>
            previousRange = r;
        else
            if size(current,1) >= p.lidarMinClusterPoints
                clusters(end+1,:) = median(current,1); %#ok<AGROW>
            end
            current = [];
            previousRange = NaN;
            if valid(i)
                a = scan.angles(i);
                current = [r*cos(a), r*sin(a)];
                previousRange = r;
            end
        end
    end
    if size(current,1) >= p.lidarMinClusterPoints
        clusters(end+1,:) = median(current,1);
    end
end
