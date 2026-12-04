function srv = servo_move(srv, targetUs)
%SERVO_MOVE Send servos directly to targetUs without ramping.
%
%   srv = servo_move(srv, [1500 1600 1400 1500 1500 1500]);
%
%   targetUs: 1x6 vector in microseconds.
%       NaN = keep this servo where it is
%       0   = stop driving this servo (free)
%   Targets are limited to srv.minUs / srv.maxUs.

if ~srv.active
    error("servo_move:notActive", ...
        "Servos are not active. Call servo_home first (after power up or STOP).");
end

targetUs = targetUs(:)';
if numel(targetUs) ~= srv.numServos
    error("servo_move:size", "Need %d target values.", srv.numServos);
end

keep = isnan(targetUs);
targetUs(keep) = srv.currentUs(keep);
targetUs = servo_limit(srv, targetUs);

servo_send_raw(srv, targetUs);
srv.currentUs = targetUs;
end
