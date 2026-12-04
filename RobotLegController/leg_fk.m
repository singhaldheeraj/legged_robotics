function [foot, knee, dh] = leg_fk(qDeg, cfg)
%LEG_FK Planar forward kinematics; +x right, +y up, angles CCW-positive.
% QDEG is [hip knee] in degrees. KNEE and FOOT are link endpoints in mm.
    validateattributes(qDeg, {'numeric'}, {'real','finite','size',[1 2]});
    theta = deg2rad(qDeg + cfg.dhOffsetDeg);
    % The first link points at theta(1); the shank adds theta(2).
    knee = cfg.thighMm * [cos(theta(1)) sin(theta(1))];
    foot = knee + cfg.shankMm * [cos(sum(theta)) sin(sum(theta))];
    % DH columns are [a, alpha, d, theta], with lengths in mm and angles in radians.
    dh = [cfg.thighMm 0 0 theta(1); cfg.shankMm 0 0 theta(2)];
end
