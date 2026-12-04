function cfg = leg_config()
%LEG_CONFIG Robot dimensions and optional servo settings.
    % Link lengths are in millimeters; joint angle rows are hip, then knee.
    cfg.thighMm = 118;
    cfg.shankMm = 151;
    cfg.jointLimitsDeg = [-180 -30; -30 120];
    cfg.initialDeg = [-90 0];
    cfg.dhOffsetDeg = [0 0]; % DH and joint angles use the CCW-positive convention.

    % Serial settings; verify the port and calibration before hardware movement.
    cfg.port = 'COM38';
    cfg.baud = 115200;
    cfg.channels = [2 3];
    cfg.hardwareEnabled = true;
    cfg.calibrationConfirmed = true;
    cfg.serialTimeoutSec = 1;
    cfg.hardwareMinIntervalSec = 0.020;
    % Each row maps angle endpoints to pulse endpoints, all pulse values in microseconds.
    cfg.servoAngleDeg = [-180 -30; -30 120];
    cfg.servoPulseUs = [2145 750; 750 2085];
    cfg.safePulseUs = [750 2250; 750 2250]; % Allowed pulse range for each joint.

    % Motion timing is in seconds; joint speed is in degrees per second.
    cfg.intervalSec = 0.020;
    cfg.cycleSec = 4;
    cfg.maxJointSpeedDegSec = [60 60];

    % Path position and size are in millimeters.
    cfg.pathCenterMm = [40 -180];
    cfg.circleRadiusMm = 45;
    cfg.lineLengthMm = 80;
    cfg.arcDirection = 'clockwise'; % Circle and semicircle direction.
end
