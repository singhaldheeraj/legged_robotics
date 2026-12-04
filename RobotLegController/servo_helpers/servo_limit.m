function pulsesUs = servo_limit(srv, pulsesUs)
%SERVO_LIMIT Clamp each pulse to the per-servo min/max limits.
%   Values of 0 are kept (0 = servo not driven).

    pulsesUs = round(pulsesUs(:)');
    for i = 1:srv.numServos
        if pulsesUs(i) == 0
            continue;
        end
        if pulsesUs(i) < srv.minUs(i)
            limited = srv.minUs(i);
            warning("servo_limit:clamped", ...
                "Servo %d: %d us is below [%d %d], limited to %d us", ...
                i, pulsesUs(i), srv.minUs(i), srv.maxUs(i), limited);
            pulsesUs(i) = limited;
        elseif pulsesUs(i) > srv.maxUs(i)
            limited = srv.maxUs(i);
            warning("servo_limit:clamped", ...
                "Servo %d: %d us is above [%d %d], limited to %d us", ...
                i, pulsesUs(i), srv.minUs(i), srv.maxUs(i), limited);
            pulsesUs(i) = limited;
        end

    end
end
