function [actuator,limited,cap] = carltronCommitmentCap(frame,guard)
% Limit an authorized forward request while a sighted sign has no colour.
% guard = [enable, front body, sign radius, reserve, delay, decel].
%#codegen
actuator = frame(1:8);
limited = 0.;
cap = -1.;
if guard(1)==0 || frame(6)<=0 || frame(13)==0 || frame(14)>0 || ...
        frame(18)>0 || frame(21)<0
    return
end
distance = max(0.,frame(21)-sum(guard(2:4)));
q = guard(6)*guard(5);
cap = sqrt(q*q+2*guard(6)*distance)-q;
actuator(6) = min(actuator(6),cap);
limited = double(actuator(6)<frame(6)-1e-9);
end
