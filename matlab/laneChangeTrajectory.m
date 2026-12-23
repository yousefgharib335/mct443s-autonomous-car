function yRef = laneChangeTrajectory(x, xStart, yStart, yTarget, p)
%LANECHANGETRAJECTORY Quintic lane-change reference with smooth endpoints.
    s = (x-xStart)/p.switchLength;
    s = max(0,min(1,s));
    q = 10*s^3-15*s^4+6*s^5;
    yRef = yStart+(yTarget-yStart)*q;
end
