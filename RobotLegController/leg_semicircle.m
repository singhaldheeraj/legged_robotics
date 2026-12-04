function xy = leg_semicircle(phase, cfg, direction)
%LEG_SEMICIRCLE Generate a half-circle and return along its diameter.
% DIRECTION is 'counterclockwise' by default; 'clockwise' reverses the path.
    if nargin < 3
        direction = 'counterclockwise';
    end
    direction = lower(char(direction));
    phase = mod(phase(:), 1);
    % Split the cycle by path length so the arc and diameter have similar speed.
    arcFraction = pi/(pi + 2);
    xy = zeros(numel(phase), 2);
    switch direction
        case 'counterclockwise'
            onArc = phase <= arcFraction;
            angle = pi*phase(onArc)/arcFraction;
            xy(onArc,:) = cfg.circleRadiusMm * [cos(angle), sin(angle)];
            position = (phase(~onArc) - arcFraction)/(1 - arcFraction);
            xy(~onArc,1) = cfg.circleRadiusMm * (-1 + 2*position);
        case 'clockwise'
            lineFraction = 1 - arcFraction;
            onLine = phase <= lineFraction;
            position = 1 - 2*phase(onLine)/lineFraction;
            xy(onLine,1) = cfg.circleRadiusMm * position;
            arcPhase = (phase(~onLine) - lineFraction)/arcFraction;
            angle = pi*(1 - arcPhase);
            xy(~onLine,:) = cfg.circleRadiusMm * [cos(angle), sin(angle)];
        otherwise
            error('leg:Direction', ...
                'Direction must be clockwise or counterclockwise.');
    end
    xy = xy + cfg.pathCenterMm;
end
