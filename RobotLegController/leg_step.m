function [stateDeg, pulses, commandDeg] = leg_step(stateDeg, targetDeg, dt, cfg)
%LEG_STEP Rate-limit before pulse rounding, preserving sub-pulse increments.
% DT is seconds. Keep fractional progress in STATEDEG until a pulse changes.
    validateattributes(dt, {'numeric'}, {'scalar','real','finite','nonnegative'});
    step = cfg.maxJointSpeedDegSec * min(dt, cfg.intervalSec);
    stateDeg = stateDeg + min(step, max(-step, targetDeg - stateDeg));
    [pulses, commandDeg] = leg_servo_command(stateDeg, cfg);
end
