function out = signWindowMonitor(event)
% A read-only first-window monitor. Inputs: reset, measurement ID, label.
% Outputs: verdict (0 open, 1 red, 2 green, 3 no majority), n, red, green.
% Reset at each hold or exposure attempt. Label 3 is a genuine OTHER vote.
% Blank ticks and previously counted IDs leave the window intact.
%#codegen
persistent ids count red green
if isempty(count)
    ids=zeros(10,1); count=0; red=0; green=0;
end
if event(1)~=0
    ids(:)=0; count=0; red=0; green=0;
end
id=event(2); label=event(3);
if count<10 && isfinite(id) && id>0 && id==floor(id) && ...
        any(label==[1 2 3]) && ~any(ids==id)
    count=count+1; ids(count)=id;
    red=red+double(label==1); green=green+double(label==2);
end
verdict=0;
if red>=6
    verdict=1;
elseif green>=6
    verdict=2;
elseif max(red,green)+10-count<6
    verdict=3;
end
out=[verdict;count;red;green];
end
