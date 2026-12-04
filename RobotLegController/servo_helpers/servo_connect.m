function srv = servo_connect(portName, baudRate, timeoutSec)
%SERVO_CONNECT Open the serial port to the Arduino ServoController.
%
%   srv = servo_connect("COM3")            % uses 115200 baud
%   srv = servo_connect("COM3", 57600)
%   srv = servo_connect("COM3", 115200, 2) % uses a 2 second timeout
%
%   srv is a struct holding the serial port and the safety settings.
%   Edit the safety settings below (or change them in srv after connecting).

    if nargin < 1 || strlength(string(portName)) == 0
        ports = serialportlist("available");
        if isempty(ports)
            error("servo_connect:noPort", "No serial port found.");
        end
        portName = ports(1);
        fprintf("No port given, using %s\n", portName);
    end
    if nargin < 2
        baudRate = 115200;
    end
    if nargin < 3
        timeoutSec = 1;
    end

    srv.port = serialport(portName, baudRate, "Timeout", timeoutSec);
    try
        configureTerminator(srv.port, "CR/LF");

        % ---------------- Safety settings (per servo, 1..6) ----------------
        % it seems 9.3 us/degree is required
        srv.numServos  = 6;
        srv.minUs      = [750 750 750 750 750 750]; % lowest allowed pulse
        srv.maxUs      = [2250 2250 2250 2250 2250 2250]; % highest allowed pulse
        srv.homeUs     = [1500 1500 1500 1500 1500 1500]; % safe start position
        srv.maxStepUs  = 10;      % max change per update (microseconds)
        srv.stepDelay  = 0.02;    % time between updates (seconds)
        %   => max speed = maxStepUs / stepDelay = 500 us per second
        % -------------------------------------------------------------------

        srv.currentUs = zeros(1, srv.numServos);  % 0 = not driven
        srv.active    = false;                    % true after servo_home

        % Arduino resets when the port opens -> wait and read the READY message
        pause(2);
        while srv.port.NumBytesAvailable > 0
            fprintf("RX: %s\n", strtrim(readline(srv.port)));
        end
        fprintf("Connected to %s at %d baud\n", portName, baudRate);
    catch exception
        if isvalid(srv.port)
            delete(srv.port);
        end
        rethrow(exception);
    end
end
