function [xVertices, yVertices] = vehicleFootprintVertices(pose, lengthM, widthM)
%VEHICLEFOOTPRINTVERTICES Return world-frame corners of the oriented vehicle.
    local = [ lengthM/2,  widthM/2; ...
              lengthM/2, -widthM/2; ...
             -lengthM/2, -widthM/2; ...
             -lengthM/2,  widthM/2 ]';
    c = cos(pose(3));
    s = sin(pose(3));
    rotation = [c -s; s c];
    world = rotation*local + pose(1:2);
    world = [world, world(:,1)];
    xVertices = world(1,:);
    yVertices = world(2,:);
end
