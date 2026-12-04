function tests = test_robot_leg
    tests = functiontests(localfunctions);
end

function testDhAndInverseKinematics(testCase)
    cfg = leg_config();
    verifyEqual(testCase, leg_fk([0 0],cfg), ...
        [cfg.thighMm + cfg.shankMm 0], 'AbsTol',1e-10);
    verifyEqual(testCase, leg_fk([0 90],cfg), ...
        [cfg.thighMm cfg.shankMm], 'AbsTol',1e-10);
    verifyEqual(testCase, leg_fk([-90 0],cfg), ...
        [0 -(cfg.thighMm + cfg.shankMm)], 'AbsTol',1e-10);
    for q = [-20 50; -70 100; -130 140; 0 0; -90 180]'
        q = q';
        [foot, knee, dh] = leg_fk(q, cfg);
        verifyEqual(testCase, norm(knee), cfg.thighMm, 'AbsTol',1e-10);
        verifyEqual(testCase, norm(foot-knee), cfg.shankMm, 'AbsTol',1e-10);

        transform = eye(4);
        for row = 1:2
            a = dh(row,1);
            theta = dh(row,4);
            transform = transform * [cos(theta) -sin(theta) 0 a*cos(theta); ...
                sin(theta) cos(theta) 0 a*sin(theta); 0 0 1 0; 0 0 0 1];
        end
        verifyEqual(testCase, transform(1:2,4)', foot, 'AbsTol',1e-10);
        solved = leg_ik(foot, q, cfg);
        verifyEqual(testCase, leg_fk(solved,cfg), foot, 'AbsTol',1e-6);
    end
end

function testThreePathShapes(testCase)
    cfg = leg_config();
    phase = [0; 0.25; 0.5; 0.75; 1];
    center = cfg.pathCenterMm;

    circle = leg_circle(phase,cfg);
    verifyEqual(testCase, circle(1,:), circle(end,:), 'AbsTol',1e-10);
    verifyEqual(testCase, sqrt(sum((circle-center).^2,2)), ...
        cfg.circleRadiusMm*ones(size(phase)), 'AbsTol',1e-10);
    clockwiseCircle = leg_circle(phase,cfg,'clockwise');
    verifyEqual(testCase, clockwiseCircle-center, ...
        [circle(:,1)-center(1), -(circle(:,2)-center(2))], 'AbsTol',1e-10);

    position = cfg.lineLengthMm/2*[-1; 0; 1; 0; -1];
    expectedHorizontal = center + [position zeros(size(position))];
    expectedVertical = center + [zeros(size(position)) position];
    verifyEqual(testCase, ...
        leg_straight_line_horizontal(phase,cfg), expectedHorizontal, 'AbsTol',1e-10);
    verifyEqual(testCase, ...
        leg_straight_line_vertical(phase,cfg), expectedVertical, 'AbsTol',1e-10);

    width = cfg.lineLengthMm;
    height = width*sqrt(3)/2;
    trianglePhase = [0; 1/3; 2/3; 1];
    expectedTriangle = center + ...
        [-width/2 -height/3; width/2 -height/3; ...
        0 2*height/3; -width/2 -height/3];
    verifyEqual(testCase, leg_triangle(trianglePhase,cfg), ...
        expectedTriangle, 'AbsTol',1e-10);

    arc = pi/(pi + 2);
    phase = [0; arc/2; arc; (1+arc)/2; 1];
    expectedArc = center + cfg.circleRadiusMm * ...
        [1 0; 0 1; -1 0; 0 0; 1 0];
    verifyEqual(testCase, leg_semicircle(phase,cfg), expectedArc, 'AbsTol',1e-10);

    lineFraction = 1 - arc;
    clockwisePhase = [0; lineFraction/2; lineFraction; ...
        lineFraction + arc/2; 1];
    expectedClockwise = center + cfg.circleRadiusMm * ...
        [1 0; 0 0; -1 0; 0 1; 1 0];
    verifyEqual(testCase, ...
        leg_semicircle(clockwisePhase,cfg,'clockwise'), ...
        expectedClockwise, 'AbsTol',1e-10);
    verifyError(testCase,@() leg_circle(phase,cfg,'sideways'),'leg:Direction');
    verifyError(testCase,@() leg_semicircle(phase,cfg,'sideways'),'leg:Direction');
end

function testGeneratedPointsHaveIkSolutions(testCase)
    cfg = leg_config();
    phase = linspace(0,1,101)';
    generators = {@leg_circle, @leg_straight_line_horizontal, ...
        @leg_straight_line_vertical, @leg_semicircle, @leg_triangle};
    for k = 1:numel(generators)
        points = generators{k}(phase,cfg);
        plan = leg_plan(points,cfg,cfg.initialDeg);
        actual = zeros(size(points));
        for sample = 1:size(points,1)
            actual(sample,:) = leg_fk(plan.qDeg(sample,:),cfg);
        end
        verifyEqual(testCase, actual, points, 'AbsTol',1e-7);
    end
end

function testServoMappingAndStepLimit(testCase)
    cfg = leg_config();
    [pulses, q] = leg_servo_command([0 0],cfg);
    verifyEqual(testCase,pulses,[0 1000 1000 0 0 0]);
    verifyEqual(testCase,q,[0 0]);

    cfg.servoPulseUs(2,:) = [2000 1000];
    [pulses, q] = leg_servo_command([-90 90],cfg);
    verifyEqual(testCase,pulses,[0 1500 1500 0 0 0]);
    verifyEqual(testCase,q,[-90 90],'AbsTol',1e-10);

    cfg = leg_config();
    [state, ~, command] = leg_step([-90 90],[-100 100],0.020,cfg);
    verifyEqual(testCase,state,[-91.2 91.2],'AbsTol',1e-10);
    verifyLessThan(testCase,command(1),-90);
    verifyGreaterThan(testCase,command(2),90);
    verifyError(testCase,@() leg_servo_command([1 90],cfg),'leg:JointLimits');
end

function testHardwareSafetySettings(testCase)
    cfg = leg_config();
    cfg.intervalSec = 0.001;
    leg_validate_config(cfg);
    cfg.hardwareEnabled = true;
    verifyError(testCase,@() leg_validate_config(cfg),'leg:Uncalibrated');
    cfg.calibrationConfirmed = true;
    verifyError(testCase,@() leg_validate_config(cfg),'leg:HardwareTiming');

    cfg.intervalSec = 0.020;
    leg_validate_config(cfg);
    cfg.channels = [2 2];
    verifyError(testCase,@() leg_validate_config(cfg),'leg:Channels');
end

function testUnreachablePathIsRejected(testCase)
    cfg = leg_config();
    cfg.pathCenterMm = [300 0];
    points = leg_circle(0,cfg);
    verifyError(testCase,@() leg_plan(points,cfg,cfg.initialDeg),'leg:Unreachable');
end
