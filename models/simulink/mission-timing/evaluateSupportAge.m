function result = evaluateSupportAge(input)
% Compare one recorded steering tick under three age assumptions.
% Outputs are -1 unavailable, 0 below coast, 1 coast, 2 brake.
% The final flag is the independent safety-snapshot threshold crossing.
%#codegen
age = input(1);
recorded = classifyAge(age);
lateStamp = classifyAge(age-34);
if age >= 0
    lateStamp = classifyAge(max(0,age-34));
end
aged = -1;
if age >= 0
    aged = classifyAge(age+100);
end
result = [recorded; lateStamp; aged; double(input(2)>=60)];
end

function mode = classifyAge(ageMs)
if ageMs < 0
    mode = -1;
elseif ageMs >= 300
    mode = 2;
elseif ageMs >= 200
    mode = 1;
else
    mode = 0;
end
end
