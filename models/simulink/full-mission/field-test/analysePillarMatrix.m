function cases = analysePillarMatrix(report,destination,standard)
% Score whether the normal controller reached the correct side decision.
arguments
    report (1,1) string
    destination (1,1) string
    standard (1,1) logical = true
end
r = jsondecode(fileread(report));
ids = string(fieldnames(r.results));
cases = table(ids,strings(size(ids)),zeros(size(ids)),zeros(size(ids)), ...
    zeros(size(ids)),strings(size(ids)),nan(size(ids)), ...
    VariableNames=["Case","Target","DetectedSweeps","MaxInjectedBeams","AcceptedVotes","PassSide","DecisionS"]);
for k = 1:numel(ids)
    v = r.results.(ids(k));
    recipe = r.variants.(ids(k));
    if isfield(recipe,"colour"), cases.Target(k) = string(recipe.colour); end
    cases.DetectedSweeps(k) = nnz(cellfun(@(x) x.detected,asCells(v.events)));
    cases.MaxInjectedBeams(k) = max(cellfun(@(x) x.changed_beams,asCells(v.events)));
    cases.AcceptedVotes(k) = v.accepted_votes;
    if ~isempty(v.route_decision)
        cases.PassSide(k) = string(v.route_decision.passing_side);
        cases.DecisionS(k) = v.route_decision.time_s;
    end
end
cases.Outcome = repmat("undecided",height(cases),1);
cases.Outcome(cases.DetectedSweeps==0) = "no lidar detection";
voted = cases.PassSide~="";
correct = (cases.Target=="RED" & cases.PassSide=="right_outer") ...
    | (cases.Target=="GREEN" & cases.PassSide=="left_inner");
cases.Outcome(voted & ~correct) = "wrong side";
cases.Outcome(voted & correct) = "correct side";
if standard
    assert(cases.DetectedSweeps(cases.Case=="recorded")==0);
    assert(cases.AcceptedVotes(cases.Case=="stale_green")==0);
    assert(all(cases.Outcome(endsWith(cases.Case,"reference_full_normal"))=="correct side"));
else
    assert(cases.Outcome(cases.Case=="scene_reference")=="correct side");
end
writetable(cases,fullfile(destination,'recorded-scores.csv'));
disp(groupsummary(cases,"Outcome"));
if standard, plotMatrix(cases,fullfile(destination,'recorded-matrix.svg')); end
end

function cells = asCells(events)
if iscell(events), cells = events; else, cells = num2cell(events); end
end

function plotMatrix(cases,destination)
% A vector output avoids needing a desktop or graphics device in batch mode.
svg = '<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 1040 460" width="1040" height="460" role="img" aria-label="Recorded pillar decision matrix">';
svg = [string(svg); '<rect width="1040" height="460" fill="white"/>'; ...
       '<g font-family="Arial, sans-serif" fill="#192d3a">'];
colors = ["red","green"];
timing = ["normal","late_camera","late_both"];
headers = ["Normal visibility","Late camera only","Late camera and LiDAR"];
materials = ["reference","dark_matte","glare","off_colour"];
materialsLabel = ["Reference","Dark matte","Glare","Off-colour"];
lidar = ["full","limited","few"];
lidarLabel = ["Full","Max 8","Max 3"];
palette = ["#e5edf2","#f9e4b9","#cdeadc","#eebab7"];
outcomes = ["no lidar detection","undecided","correct side","wrong side"];
labels = ["No hit","Undecided","Correct","Wrong side"];
svg(end+1) = svgText(22,30,"Pillar decisions on the same recorded approach",23);
for color = 1:2
    baselineY = 100+(color-1)*169;
    svg(end+1) = svgText(22,baselineY-13,upper(colors(color))+" pillar",17);
    for y = 1:4
        svg(end+1) = svgText(22,baselineY+32*(y-1)+21,materialsLabel(y),15);
    end
    for schedule = 1:3
        startX = 146+(schedule-1)*292;
        if color==1, svg(end+1) = svgText(startX,54,headers(schedule),17); end
        ids = colors(color)+"_"+materials'+"_"+lidar+"_"+timing(schedule);
        [included,row] = ismember(ids,cases.Case);
        assert(all(included,"all"),"Plot is missing a scenario.");
        [known,state] = ismember(cases.Outcome(row),outcomes);
        assert(all(known,"all"),"Plot has an unknown outcome.");
        for x=1:3, svg(end+1)=svgText(startX+94*(x-1)+12,baselineY-9,lidarLabel(x),13); end
        for y=1:4
            for x=1:3
                left = startX+94*(x-1);
                top = baselineY+32*(y-1);
                cellState = state(y,x);
                svg(end+1) = sprintf('<rect x="%d" y="%d" width="89" height="28" fill="%s" rx="3"/>', ...
                    left,top,palette(cellState));
                svg(end+1) = svgText(left+10,top+19,labels(cellState),13);
            end
        end
    end
end
svg(end+1) = svgText(22,439,"72 combinations on one recorded approach. Each case uses the same 12 sweeps.",15);
svg(end+1) = "</g></svg>";
writelines(svg,destination);
end

function line = svgText(x,y,caption,size)
line = sprintf('<text x="%d" y="%d" font-size="%d">%s</text>',x,y,size,caption);
end
