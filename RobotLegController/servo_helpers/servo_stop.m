function srv = servo_stop(srv)
%SERVO_STOP Send $STOP#. Arduino stops driving all servos (servos go free).
%   After a stop, call servo_home again before servo_move.

    write(srv.port, '$STOP#', "char");
    reply = strtrim(string(readline(srv.port)));
    fprintf("RX: %s\n", reply);
    if ~strcmp(reply, "OK,STOP")
        error("servo_stop:reply", ...
            "STOP expected OK,STOP, received %s.", reply);
    end
    srv.currentUs = zeros(1, srv.numServos);
    srv.active = false;
end
