function srv = servo_move_smooth_ramp(srv, targetUs)
%SERVO_MOVE Safely move servos to targetUs with a limited speed (ramp).
%
%   srv = servo_move(srv, [1500 1600 1400 1500 1500 1500]);
%
%   targetUs: 1x6 vector in microseconds.
%       NaN = keep this servo where it is
%       0   = stop driving this servo (free)
%   Targets are limited to srv.minUs / srv.maxUs.
%   All servos move together and arrive at the same time.
%   Speed is limited by srv.maxStepUs and srv.stepDelay.

    if ~srv.active
        error("servo_move:notActive", ...
            "Servos are not active. Call servo_home first (after power up or STOP).");
    end

    targetUs = targetUs(:)';
    if numel(targetUs) ~= srv.numServos
        error("servo_move:size", "Need %d target values.", srv.numServos);
    end

    keep = isnan(targetUs);
    targetUs(keep) = srv.currentUs(keep);
    targetUs = servo_limit(srv, targetUs);

    startUs = srv.currentUs;
    % A servo that was not driven has unknown position -> start at target
    newOn = (startUs == 0) & (targetUs ~= 0);
    if any(newOn)
        warning("servo_move:unknownStart", ...
            "Servo(s) %s were not driven; they will jump to the target.", mat2str(find(newOn)));
        startUs(newOn) = targetUs(newOn);
    end

    % Servos being switched off are not ramped
    off = (targetUs == 0);
    rampTarget = targetUs;
    rampTarget(off) = startUs(off);

    distance = abs(rampTarget - startUs);
    nSteps = max(1, ceil(max(distance) / srv.maxStepUs));

    for k = 1:nSteps
        pulses = round(startUs + (rampTarget - startUs) * k / nSteps);
        servo_send_raw(srv, pulses);
        srv.currentUs = pulses;
        pause(srv.stepDelay);
    end

    if any(off)
        servo_send_raw(srv, targetUs);
        srv.currentUs = targetUs;
    end
end
