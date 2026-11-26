function [s, crossTrack, segIndex] = pathProgress(path, x, y, sMin, sMax)
% PATHPROGRESS  Projects a position onto the reference path.
%   Returns the arc length s of the closest point, the signed cross-track error
%   (positive = left of the direction of travel, m) and the segment index.
%   sMin and sMax limit the search window. The MPC uses a narrow window so that
%   progress cannot jump between the start and end of a closed course. Pass
%   0 and path.total for a global search (used for the tracking metrics).

    if nargin < 4
        sMin = 0;
        sMax = path.total;
    end

    best = inf;
    s = sMin;
    crossTrack = 0;
    segIndex = 1;

    for i = 1:path.nSeg
        segStart = path.cumLength(i);
        segEnd = path.cumLength(i+1);
        if segEnd < sMin || segStart > sMax
            continue;
        end

        % projection onto this segment, limited to the search window
        rx = x - path.points(i,1);
        ry = y - path.points(i,2);
        along = rx * path.unit(i,1) + ry * path.unit(i,2);
        along = min(max(along, max(0, sMin - segStart)), min(path.segLength(i), sMax - segStart));

        px = path.points(i,1) + along * path.unit(i,1);
        py = path.points(i,2) + along * path.unit(i,2);
        dist = sqrt((x - px)^2 + (y - py)^2);

        if dist < best
            best = dist;
            s = segStart + along;
            sideSign = sign(path.unit(i,1) * ry - path.unit(i,2) * rx);   % 2D cross product
            if sideSign == 0
                sideSign = 1;
            end
            crossTrack = sideSign * dist;
            segIndex = i;
        end
    end
end
