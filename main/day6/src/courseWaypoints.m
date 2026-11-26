function waypoints = courseWaypoints(name)
% COURSEWAYPOINTS  Preset courses. Every course starts from (0,0) facing +x.
%   'square'    the 2 m square used since Day 4
%   'slalom'    weaving between gates
%   'warehouse' long aisles with tight turns
%   'figure8'   two loops crossing in the middle

    switch lower(name)
        case 'square'
            waypoints = [2 0; 2 2; 0 2; 0 0];
        case 'slalom'
            waypoints = [0.6 0.5; 1.2 -0.5; 1.8 0.5; 2.4 -0.5; 3.0 0.5; 3.6 0];
        case 'warehouse'
            waypoints = [2.5 0; 2.5 0.6; 0.3 0.6; 0.3 1.2; 2.5 1.2; 2.5 1.8; 0 1.8];
        case 'figure8'
            a = linspace(0, 2*pi, 17)';
            a = a(2:end);
            waypoints = [0.9*sin(a), 0.6*sin(2*a)];
        otherwise
            error('courseWaypoints:unknown', 'Unknown course "%s".', name);
    end
end
