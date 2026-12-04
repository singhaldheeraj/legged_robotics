function qDeg = leg_ik(foot, previousDeg, cfg)
%LEG_IK Choose the feasible analytic IK solution nearest the previous pose.
    validateattributes(foot, {'numeric'}, {'real','finite','size',[1 2]});
    validateattributes(previousDeg, {'numeric'}, {'real','finite','size',[1 2]});
    l1 = cfg.thighMm;
    l2 = cfg.shankMm;
    % The law of cosines gives the relative knee angle.
    c2 = (sum(foot.^2) - l1^2 - l2^2) / (2*l1*l2);
    if abs(c2) > 1 + 1e-10
        error('leg:Unreachable', 'Foot [%.3f, %.3f] mm is outside the workspace.', foot);
    end
    c2 = min(1, max(-1, c2)); % Roundoff at the workspace boundary only.
    candidates = zeros(0, 2);
    % Try both bent-leg configurations.
    for theta2 = [acos(c2), -acos(c2)]
        theta1 = atan2(foot(2), foot(1)) - ...
            atan2(l2*sin(theta2), l1 + l2*cos(theta2));
        % Convert standard CCW link directions to configured joint angles.
        base = rad2deg([theta1 theta2]) - cfg.dhOffsetDeg;
        % Add full turns where needed to fit the configured joint limits.
        firstTurn = ceil((cfg.jointLimitsDeg(:,1)' - base - 1e-8)/360);
        lastTurn = floor((cfg.jointLimitsDeg(:,2)' - base + 1e-8)/360);
        for hipTurn = firstTurn(1):lastTurn(1)
            for kneeTurn = firstTurn(2):lastTurn(2)
                q = base + 360*[hipTurn kneeTurn];
                q = min(cfg.jointLimitsDeg(:,2)', max(cfg.jointLimitsDeg(:,1)', q));
                candidates(end+1,:) = q; %#ok<AGROW>
            end
        end
    end
    if isempty(candidates)
        error('leg:JointLimits', ...
            'Foot [%.3f, %.3f] mm has no IK solution inside the joint limits.', foot);
    end
    % Prefer the solution nearest the last pose to avoid unnecessary joint flips.
    [~, best] = min(sum((candidates - previousDeg).^2, 2));
    qDeg = candidates(best,:);
end
