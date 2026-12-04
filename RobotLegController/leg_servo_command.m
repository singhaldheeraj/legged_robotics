function [pulses, estimatedDeg] = leg_servo_command(qDeg, cfg)
%LEG_SERVO_COMMAND Calibrate, round and validate; never silently clip a command.
% Return six channel pulses and the angles those integer pulses represent.
    validateattributes(qDeg, {'numeric'}, {'real','finite','size',[1 2]});
    if any(qDeg < cfg.jointLimitsDeg(:,1)' - 1e-8 | ...
            qDeg > cfg.jointLimitsDeg(:,2)' + 1e-8)
        error('leg:JointLimits', 'Requested joint angles exceed configured limits.');
    end
    angleSpan = diff(cfg.servoAngleDeg, 1, 2)';
    pulseSpan = diff(cfg.servoPulseUs, 1, 2)';
    if any(angleSpan <= 0) || any(pulseSpan == 0)
        error('leg:Calibration', 'Calibration angles must increase and pulses must differ.');
    end
    % Linearly map each requested joint angle to its calibrated pulse width.
    rawPulses = cfg.servoPulseUs(:,1)' + ...
        (qDeg - cfg.servoAngleDeg(:,1)').*pulseSpan./angleSpan;
    if any(rawPulses < cfg.safePulseUs(:,1)' - 1e-8 | ...
            rawPulses > cfg.safePulseUs(:,2)' + 1e-8 | ...
            rawPulses < 500 | rawPulses > 2500)
        error('leg:PulseLimits', 'Calibrated command exceeds safe or firmware pulse limits.');
    end
    limitPulses = cfg.servoPulseUs(:,1) + ...
        (cfg.jointLimitsDeg - cfg.servoAngleDeg(:,1)).*pulseSpan'./angleSpan';
    % Find integer pulse bounds that still correspond to allowed joint angles.
    lowest = max(cfg.safePulseUs(:,1)', ceil(min(limitPulses,[],2)' - 1e-8));
    highest = min(cfg.safePulseUs(:,2)', floor(max(limitPulses,[],2)' + 1e-8));
    if any(lowest > highest)
        error('leg:QuantizedLimits', 'No integer pulse exists inside the configured joint limits.');
    end
    % Round inward at a mechanical endpoint, never past the permitted angle.
    jointPulses = min(highest, max(lowest, round(rawPulses)));
    estimatedDeg = cfg.servoAngleDeg(:,1)' + ...
        (jointPulses - cfg.servoPulseUs(:,1)').*angleSpan./pulseSpan;
    if any(estimatedDeg < cfg.jointLimitsDeg(:,1)' - 1e-8 | ...
            estimatedDeg > cfg.jointLimitsDeg(:,2)' + 1e-8)
        error('leg:QuantizedLimits', 'Pulse rounding would exceed a joint limit.');
    end
    % Zero releases unused channels; the two joint pulses go to their configured channels.
    pulses = zeros(1, 6);
    pulses(cfg.channels) = jointPulses;
end
