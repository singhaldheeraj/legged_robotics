function xy = leg_straight_line_horizontal(phase, cfg)
%LEG_STRAIGHT_LINE_HORIZONTAL Generate a horizontal line and return path.
    phase = mod(phase(:), 1);
    % This triangular wave moves between both ends, then retraces the line.
    position = 1 - 4*abs(phase - 0.5);
    xy = cfg.pathCenterMm + [cfg.lineLengthMm/2*position, zeros(size(phase))];
end
