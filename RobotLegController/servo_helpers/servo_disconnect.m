function servo_disconnect(srv)
%SERVO_DISCONNECT Close the serial port.
%   The Arduino keeps holding the last position. Call servo_stop first
%   if the servos should be released.

    if isfield(srv, "port") && isvalid(srv.port)
        delete(srv.port);
    end
    fprintf("Serial port closed.\n");
end
