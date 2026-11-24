function out = propagateRecordedAnchor(row)
% Project a map pose to the same odometry time under three clock assumptions.
% Input uses radians/metres. Output is [held, late epoch, beam midpoint].
%#codegen
out=zeros(9,1);
map=row(1:3);
odomNow=row(4:6);
out(1:3)=map;
for i=1:2
    anchor=row(7+3*(i-1):9+3*(i-1));
    offset=map(3)-anchor(3);
    diff=odomNow(1:2)-anchor(1:2);
    out(3*i+1:3*i+2)=map(1:2)+[cos(offset) -sin(offset);sin(offset) cos(offset)]*diff;
    out(3*i+3)=map(3)+odomNow(3)-anchor(3);
end
end
