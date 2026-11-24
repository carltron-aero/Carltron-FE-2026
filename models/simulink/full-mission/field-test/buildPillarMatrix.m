function files = buildPillarMatrix(destination)
% Freeze matched camera, LiDAR and visibility recipes for all three benches.
arguments
    destination (1,1) string
end
folder = string(fileparts(mfilename('fullpath')));
if ~isfolder(destination), mkdir(destination); end
comparisons = jsondecode(fileread(fullfile(folder,'sensor-comparison.json')));
if iscell(comparisons), nominal = comparisons{1}; else, nominal = comparisons(1); end
nominal.requireColourEvidence = true;
nominal.stopAtContact = true;
colors = ["red","green"];
appearance = ["reference","dark_matte","glare","off_colour"];
rangeCase = ["full","limited","few"];
timing = ["normal","late_camera","late_both"];
matrix = struct('recorded',struct(),'stale_green',struct('colour','GREEN','age_offset_s',.250));
missions = {};
piProfiles = struct;
missionIDs = ["red_reference_full_normal","red_glare_full_normal", ...
    "red_reference_limited_normal","red_reference_full_late_camera", ...
    "red_reference_full_late_both","red_dark_matte_limited_late_camera", ...
    "green_off_colour_full_normal"];
for color = colors
    for material = appearance
        for lidar = rangeCase
            profile = responseProfile(color,material,lidar);
            for schedule = timing
                id = color+"_"+material+"_"+lidar+"_"+schedule;
                lateCamera = schedule~="normal";
                lateLidar = schedule=="late_both";
                matrix.(id) = struct('colour',upper(color),'profile',profile, ...
                    'lidar_onset_s',7.220*lateLidar,'camera_onset_s',7.220*lateCamera);
                piProfiles.(id) = struct('colour',upper(color),'profile',profile, ...
                    'lidar_onset_m',.95-.33*lateLidar,'camera_onset_m',.95-.33*lateCamera);
                if any(missionIDs==id)
                    course = nominal;
                    course.id = id;
                    course.color = upper(color);
                    target = strcmp({course.pillars.id},course.slot);
                    course.pillars(target).color = upper(color);
                    course.pillarMatrix = struct('profile',profile, ...
                        'lidarOnsetS',7.90*lateLidar,'cameraOnsetS',7.90*lateCamera);
                    missions{end+1} = course; %#ok<AGROW>
                end
            end
        end
    end
end
[extraReplay,extraMissions,extraField] = disturbanceCases(nominal);
names = fieldnames(extraField);
for n = 1:numel(names), piProfiles.(names{n}) = extraField.(names{n}); end
[existingMissions,existingField] = existingCases(nominal);
names = fieldnames(existingField);
for n = 1:numel(names), piProfiles.(names{n}) = existingField.(names{n}); end
files = struct('replay',fullfile(destination,'replay-cases.json'), ...
    'mission',fullfile(destination,'mission-cases.json'), ...
    'field',fullfile(destination,'field-profiles.json'), ...
    'disturbanceReplay',fullfile(destination,'disturbance-replay-cases.json'), ...
    'disturbanceMission',fullfile(destination,'disturbance-mission-cases.json'), ...
    'existingMission',fullfile(destination,'existing-pillar-cases.json'), ...
    'approachMission',fullfile(destination,'approach-reveal-cases.json'));
writeJSON(files.replay,matrix);
writeJSON(files.mission,missions);
writeJSON(files.field,piProfiles);
writeJSON(files.disturbanceReplay,extraReplay);
writeJSON(files.disturbanceMission,extraMissions);
writeJSON(files.existingMission,existingMissions);
writeJSON(files.approachMission,approachCases(nominal));
end

function cases = approachCases(nominal)
ids = ["both_540","both_420","both_300","both_220","camera_300","camera_220"];
camera = [.54 .42 .30 .22 .30 .22];
lidar = [.54 .42 .30 .22 .54 .54];
cases = cell(1,numel(ids));
for k=1:numel(ids)
    course = nominal;
    course.id = ids(k);
    course.pillarMatrix = struct('profile',struct('seed',261123), ...
        'lidarOnsetS',0.,'cameraOnsetS',0.,'lidarRevealLeadM',lidar(k),'cameraRevealLeadM',camera(k));
    cases{k} = course;
end
end

function [missions,field] = existingCases(nominal)
ids = ["existing_red","existing_green_view","existing_red_late_colour"];
observed = ["RED","GREEN","RED"];
missions = cell(1,numel(ids));
field = struct;
for k = 1:numel(ids)
    course = nominal;
    course.id = ids(k);
    late = k==3;
    course.pillarMatrix = struct('profile',struct('seed',261123), ...
        'lidarOnsetS',0.,'cameraOnsetS',7.9*late,'cameraColour',observed(k), ...
        'targetKind',"existing");
    missions{k} = course;
    field.(ids(k)) = struct('colour',observed(k),'profile',struct('seed',261123), ...
        'lidar_onset_m',.95,'camera_onset_m',.95-.33*late,'target_kind',"existing");
end
end

function [replays,missions,field] = disturbanceCases(nominal)
profiles = struct;
profiles.scene_reference = struct();
profiles.ambient_shadow = struct('ambient_gain',.43);
profiles.moved_pillar = struct('offset_x_m',-.035,'offset_y_m',.045);
profiles.small_pillar = struct('width_m',.028,'depth_m',.034,'height_m',.055);
profiles.intermittent = struct('return_period_scans',6,'active_scans',2,'range_noise_m',.004);
profiles.wall_inward = struct();
profiles.range_ripple = struct();
profiles.combined = struct('ambient_gain',.50,'width_m',.031,'depth_m',.035,'height_m',.065, ...
    'offset_x_m',-.025,'offset_y_m',.025,'return_period_scans',5,'active_scans',3);
ids = fieldnames(profiles);
replays = struct;
field = struct;
missions = cell(1,numel(ids));
for k = 1:numel(ids)
    id = ids{k};
    profile = profiles.(id);
    profile.seed = 261123;
    replay = struct('colour',"RED",'profile',profile);
    course = nominal;
    course.id = id;
    course.pillarMatrix = struct('profile',profile,'lidarOnsetS',0.,'cameraOnsetS',0.);
    fieldCase = struct('colour',"GREEN",'profile',profile,'lidar_onset_m',.95,'camera_onset_m',.95);
    switch id
        case 'wall_inward'
            fault = struct('right_wall_delta_m',-.035);
        case 'range_ripple'
            fault = struct('range_ripple_m',.022);
        case 'combined'
            fault = struct('right_wall_delta_m',-.035,'range_ripple_m',.018);
        otherwise
            fault = [];
    end
    if ~isempty(fault)
        replay.lidar_fault = fault;
        course.pillarMatrix.lidarFault = fault;
        fieldCase.lidar_shadow = fault;
    end
    replays.(id) = replay;
    missions{k} = course;
    field.(id) = fieldCase;
end
end

function p = responseProfile(color,material,lidar)
p = struct('brightness',1,'chroma',1,'glare',0,'seed',261123);
switch material
    case "dark_matte"
        p.brightness = .46;
        p.chroma = .82;
    case "glare"
        p.brightness = .90;
        p.chroma = .88;
        p.glare = .85;
    case "off_colour"
        if color=="red", p.rgb = [154 82 70]; else, p.rgb = [86 118 70]; end
end
switch lidar
    case "limited"
        p.max_returns = 8;
        p.range_noise_m = .006;
    case "few"
        p.max_returns = 3;
        p.range_noise_m = .006;
        p.range_bias_m = .008;
end
end

function writeJSON(file,value)
fid = fopen(file,'w');
assert(fid>=0,'Could not open %s.',file);
cleanup = onCleanup(@()fclose(fid));
fprintf(fid,'%s\n',jsonencode(value,PrettyPrint=true));
end
