function plan = leg_plan(points, cfg, previousDeg)
%LEG_PLAN Find safe joint commands for a generated path.
% POINTS has one [x,y] row per target; PREVIOUSDEG keeps solutions continuous.
    if size(points,2) ~= 2 || isempty(points) || any(~isfinite(points(:)))
        error('leg:PathPoints', 'Path must contain finite x,y points.');
    end
    plan.xy = points;
    plan.qDeg = zeros(size(points,1), 2);
    q = previousDeg;
    % Check every target before the controller starts moving.
    for k = 1:size(points,1)
        q = leg_ik(plan.xy(k,:), q, cfg);
        leg_servo_command(q, cfg);
        plan.qDeg(k,:) = q;
    end
end
