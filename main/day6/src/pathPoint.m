function [px, py, heading] = pathPoint(path, s)
% PATHPOINT  Position and direction of the reference path at arc length s.
%   s is clamped to [0, path.total]. Heading is the direction of the segment s lies on.

    s = min(max(s, 0), path.total);
    i = find(path.cumLength(1:end-1) <= s, 1, 'last');
    along = s - path.cumLength(i);
    px = path.points(i,1) + along * path.unit(i,1);
    py = path.points(i,2) + along * path.unit(i,2);
    heading = path.heading(i);
end
