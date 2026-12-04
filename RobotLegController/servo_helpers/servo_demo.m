%SERVO_DEMO Example of safe servo control from MATLAB (R2026b).
%   Edit the settings below and run this script.
%   Press Ctrl+C at any time to abort; then run:  srv = servo_stop(srv);

clear; clc;

% ---------------- Settings ----------------
PORT = "COM8";        % serial port of the Arduino (see serialportlist)
BAUD = 115200;        % must match BAUD_RATE in the Arduino sketch
% ------------------------------------------

disp("Available ports:"); disp(serialportlist("available"));

srv = servo_connect(PORT, BAUD);
try
    srv = servo_home(srv);
    if srv.active
        sweepTargets = {srv.minUs, srv.homeUs, srv.maxUs, srv.homeUs};

        nCycles = 2;
        nSteps = 200;
        stepPause = 0.05;

        for cycle = 1:nCycles
            for t = 1:numel(sweepTargets)
                startUs = srv.currentUs;
                targetUs = sweepTargets{t};

                for k = 1:nSteps
                    pulsesUs = round(startUs + (targetUs - startUs) * k / nSteps);
                    servo_send_raw(srv, pulsesUs);
                    srv.currentUs = pulsesUs;
                    pause(stepPause);
                end
            end
        end
    end
catch erry
    fprintf(2, "Error: %s\n", err.message);
    srv = servo_stop(srv);
end

% srv = servo_stop(srv);   % uncomment to release servos at the end
servo_disconnect(srv);
