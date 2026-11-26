function path = makePath(waypoints, startXY)
% MAKEPATH  Builds the reference path (a polyline) from the start point through the waypoints.
%   Inputs:  waypoints (n x 2, m), start position [x y] (m).
%   Output:  struct with corner points, segment lengths, cumulative arc length,
%            segment headings and total length. Used by the MPC and the metrics.

    path.points = [startXY(:)'; waypoints];
    d = diff(path.points, 1, 1);
    path.segLength = sqrt(sum(d.^2, 2));
    path.unit = d ./ path.segLength;
    path.heading = atan2(d(:,2), d(:,1));
    path.cumLength = [0; cumsum(path.segLength)];   % arc length at the start of each segment
    path.total = path.cumLength(end);
    path.nSeg = size(d, 1);
end
