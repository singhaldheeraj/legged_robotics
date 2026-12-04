function leg_validate_config(cfg)
%LEG_VALIDATE_CONFIG Check link, motion and servo settings.
    % Check link dimensions and allowed joint angles.
    validateattributes(cfg.thighMm, {'numeric'}, {'scalar','real','finite','positive'});
    validateattributes(cfg.shankMm, {'numeric'}, {'scalar','real','finite','positive'});
    validateattributes(cfg.jointLimitsDeg, {'numeric'}, {'real','finite','size',[2 2]});
    if any(diff(cfg.jointLimitsDeg, 1, 2) <= 0)
        error('leg:JointLimits', 'Joint limits must increase.');
    end
    validateattributes(cfg.initialDeg, {'numeric'}, {'real','finite','size',[1 2]});
    validateattributes(cfg.dhOffsetDeg, {'numeric'}, {'real','finite','size',[1 2]});
    validateattributes(cfg.hardwareEnabled, {'logical'}, {'scalar'});
    validateattributes(cfg.calibrationConfirmed, {'logical'}, {'scalar'});
    validateattributes(cfg.channels, {'numeric'}, ...
        {'integer','size',[1 2],'>=',1,'<=',6});
    if cfg.channels(1) == cfg.channels(2)
        error('leg:Channels', 'Hip and knee must use different servo channels.');
    end
    validateattributes(cfg.servoAngleDeg, {'numeric'}, {'real','finite','size',[2 2]});
    validateattributes(cfg.servoPulseUs, {'numeric'}, {'real','finite','size',[2 2]});
    validateattributes(cfg.safePulseUs, {'numeric'}, {'real','finite','size',[2 2]});
    % Firmware accepts pulses from 500 to 2500 microseconds.
    if any(diff(cfg.safePulseUs, 1, 2) <= 0) || ...
            any(cfg.safePulseUs(:,1) < 500 | cfg.safePulseUs(:,2) > 2500)
        error('leg:PulseLimits', 'Safe pulse limits must increase within 500..2500 us.');
    end
    validateattributes(cfg.intervalSec, {'numeric'}, ...
        {'scalar','real','finite','>=',0.001,'<=',1});
    validateattributes(cfg.cycleSec, {'numeric'}, {'scalar','real','finite','positive'});
    if cfg.cycleSec < 3*cfg.intervalSec
        error('leg:Cycle', 'Cycle duration is too short for the selected interval.');
    end
    validateattributes(cfg.maxJointSpeedDegSec, {'numeric'}, ...
        {'real','finite','positive','size',[1 2]});
    validateattributes(cfg.pathCenterMm, {'numeric'}, {'real','finite','size',[1 2]});
    validateattributes([cfg.circleRadiusMm cfg.lineLengthMm], ...
        {'numeric'}, {'real','finite','positive','size',[1 2]});
    if ~any(strcmpi(cfg.arcDirection, {'clockwise','counterclockwise'}))
        error('leg:Direction', 'Arc direction must be clockwise or counterclockwise.');
    end
    validateattributes(cfg.hardwareMinIntervalSec, {'numeric'}, ...
        {'scalar','real','finite','>=',0.020});
    validateattributes(cfg.serialTimeoutSec, {'numeric'}, ...
        {'scalar','real','finite','positive'});
    validateattributes(cfg.baud, {'numeric'}, {'scalar','integer','positive'});
    % Confirm the starting pose and both ends of each joint's range are commandable.
    leg_servo_command(cfg.initialDeg, cfg);
    leg_servo_command(cfg.jointLimitsDeg(:,1)', cfg);
    leg_servo_command(cfg.jointLimitsDeg(:,2)', cfg);
    if cfg.hardwareEnabled
        % Do not send hardware commands until calibration and serial timing are safe.
        if ~cfg.calibrationConfirmed
            error('leg:Uncalibrated', ...
                'Confirm servo calibration before enabling hardware.');
        end
        serialFloor = max(cfg.hardwareMinIntervalSec, 100*10/cfg.baud);
        if cfg.intervalSec < serialFloor
            error('leg:HardwareTiming', ...
                'Hardware needs an interval of at least %.1f ms at %d baud.', ...
                1000*serialFloor, cfg.baud);
        end
    end
end
