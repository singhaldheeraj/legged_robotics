function servo_send_raw(srv, pulsesUs)
%SERVO_SEND_RAW Send one $SERVO command and check the Arduino reply.
%   No ramping is done here. Normally use servo_home / servo_move instead.
%   pulsesUs: 1x6 vector, 0 = servo not driven.

    pulsesUs = round(pulsesUs(:)');
    if numel(pulsesUs) ~= srv.numServos
        error("servo_send_raw:size", "Need %d pulse values.", srv.numServos);
    end

    cmd = sprintf("$SERVO,%04d,%04d,%04d,%04d,%04d,%04d,END#", pulsesUs);
    flush(srv.port, "input");
    write(srv.port, char(cmd), "char");

    reply = strtrim(string(readline(srv.port)));
    expected = sprintf("OK,SERVO,%d,%d,%d,%d,%d,%d", pulsesUs);
    if ~strcmp(reply, expected)
        error("servo_send_raw:reply", ...
            "Command %s expected %s, received %s.", cmd, expected, reply);
    end
end
