function predictions=forecastExposureChecks(inputs)
% Apply the preserved exposure evidence rule once, after six or ten results.
% An advisory requires a mathematically inconclusive first window. Nothing
% changes camera gain here. Columns in quality are V, Y, bright and dark ratios.
rows=cell(0,10);
for e=reshape(inputs,1,[])
    for shift=[-40 0 40]
        c=e.camera;
        if ~isempty(c)
            c=c([c.req]>=shift & [c.ready]<=shift+4000 & abs([c.age])<=150);
            [~,order]=sortrows([[c.ready]' [c.req]'],[1 2]); c=c(order);
        end
        for n=[6 10]
            action="none"; at=NaN; bright=0; dark=0; red=0; green=0;
            if numel(c)>=n
                first=c(1:n); at=first(end).ready;
                for r=reshape(first,1,[])
                    red=red+strcmp(r.label,"RED"); green=green+strcmp(r.label,"GREEN");
                    q=r.quality(:);
                    bright=bright+double(any(q(1:2)>=245) || q(3)>=.45);
                    dark=dark+double(any(q(1:2)<=45) || q(4)>=.45);
                end
                % At these two fixed sample counts four colour votes already
                % meet the production minimum vote count and minimum ratio.
                if max(red,green)+10-n<6 && red+green<4
                    if bright>n/2 && bright>dark
                        action="overexposed";
                    elseif dark>n/2 && dark>bright
                        action="underexposed";
                    end
                end
            end
            rows(end+1,:)={string(e.episode),shift,n,action,at,bright,dark,red,green,numel(c)>=n}; %#ok<AGROW>
        end
    end
end
predictions=cell2table(rows,VariableNames=["Episode","OnsetShiftMs","Window","Advisory","ReadyMs", ...
    "Bright","Dark","Red","Green","ReachedWindow"]);
end
