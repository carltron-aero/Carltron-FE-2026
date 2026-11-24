function forecasts = forecastSignHolds(input)
% Replay the first ten camera results after a sign hold, using inputs only.
% Times in the portable fixture are milliseconds from observed hold entry.
rows = cell(0,12);
for e = reshape(input,1,[])
    for shift = [-40 0 40]
        cameras = e.camera;
        if ~isempty(cameras)
            cameras = cameras([cameras.req] >= shift & [cameras.req] <= shift+4000 & abs([cameras.age])<=150);
            [~,order] = sortrows([[cameras.ready]' [cameras.req]'],[1 2]);
            cameras = cameras(order);
        end
        for model = ["Camera completion","Next worker update","One extra update"]
            colour = ""; lastId = ""; time = NaN; n = 0; red = 0; green = 0;
            prefix=""; prefixTime=NaN; prefixCount=NaN;
            for c = reshape(cameras,1,[])
                if model == "Camera completion"
                    timeAvailable = c.ready;
                else
                    k = find(e.workers(:,1) >= c.logged,1) + double(model=="One extra update");
                    if isempty(k) || k>size(e.workers,1)
                        continue
                    end
                    timeAvailable = e.workers(k,2);
                end
                if timeAvailable>shift+4000
                    continue
                end
                n=n+1; red=red+strcmp(c.label,'RED'); green=green+strcmp(c.label,'GREEN');
                if prefix==""
                    if red>=6
                        prefix="RED";
                    elseif green>=6
                        prefix="GREEN";
                    elseif max(red,green)+(10-n)<6
                        prefix="NO_MAJORITY";
                    end
                    if prefix~=""
                        prefixTime=timeAvailable; prefixCount=n;
                    end
                end
                if n==10
                    if red>=6
                        colour="RED";
                    elseif green>=6
                        colour="GREEN";
                    end
                    time=timeAvailable; lastId=string(c.id);
                    break
                end
            end
            rows(end+1,:)={string(e.episode),shift,model,n,red,green,colour,time,lastId, ...
                prefix,prefixTime,prefixCount}; %#ok<AGROW>
        end
    end
end
forecasts=cell2table(rows,VariableNames=["Episode","OnsetShiftMs","Model","Votes","Red","Green", ...
    "ForecastColour","WindowReadyMs","LastCameraId","Prefix","PrefixReadyMs","PrefixCount"]);
end
