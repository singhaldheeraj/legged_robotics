function xy = leg_circle(phase, cfg, direction)
%LEG_CIRCLE Generate circle points clockwise or counterclockwise.
% PHASE runs from 0 to 1; each output row is one [x,y] point in millimeters.
% DIRECTION is 'counterclockwise' by default; 'clockwise' reverses the order.
    if nargin < 3
        direction = 'counterclockwise';
    end
    switch lower(char(direction))
        case 'counterclockwise'
            directionSign = 1;
        case 'clockwise'
            directionSign = -1;
        otherwise
            error('leg:Direction', ...
                'Direction must be clockwise or counterclockwise.');
    end
    phase = mod(phase(:), 1);
    angle = directionSign*2*pi*phase;
    xy = cfg.pathCenterMm + cfg.circleRadiusMm * [cos(angle), sin(angle)];
end
