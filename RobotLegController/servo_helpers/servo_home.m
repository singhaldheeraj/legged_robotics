function srv = servo_home(srv, askConfirm)
%SERVO_HOME First command after power up / STOP: drive servos to srv.homeUs.
%
%   srv = servo_home(srv)          % asks for confirmation
%   srv = servo_home(srv, false)   % no confirmation
%
%   The real servo position is unknown before this command, so the servos
%   may move quickly to the home position. Make sure the mechanism is near
%   the home position and the area is clear before confirming.

    if nargin < 2
        askConfirm = true;
    end

    home = servo_limit(srv, srv.homeUs);
    fprintf("Home position: %s us\n", mat2str(home));

    if askConfirm
        answer = input("Servos may jump to home position. Continue? (y/n): ", "s");
        if ~strcmpi(strtrim(answer), "y")
            fprintf("Homing cancelled.\n");
            return;
        end
    end

    servo_send_raw(srv, home);
    srv.currentUs = home;
    srv.active = true;
    fprintf("Servos at home position.\n");
end
