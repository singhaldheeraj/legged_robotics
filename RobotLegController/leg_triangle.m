function xy = leg_triangle(phase, cfg)
%LEG_TRIANGLE Generate an equilateral triangle centered on the path center.
    phase = mod(phase(:), 1);
    width = cfg.lineLengthMm;
    height = width*sqrt(3)/2;
    vertices = [-width/2 -height/3; ...
        width/2 -height/3; 0 2*height/3; -width/2 -height/3];
    sideLengths = sqrt(sum(diff(vertices).^2, 2));
    edgeEnds = [0; cumsum(sideLengths)];
    distance = phase*edgeEnds(end);
    xy = zeros(numel(phase), 2);
    for edge = 1:3
        onEdge = distance >= edgeEnds(edge) & distance < edgeEnds(edge+1);
        fraction = (distance(onEdge) - edgeEnds(edge))/sideLengths(edge);
        xy(onEdge,:) = vertices(edge,:) + ...
            fraction.*(vertices(edge+1,:) - vertices(edge,:));
    end
    xy = xy + cfg.pathCenterMm;
end
