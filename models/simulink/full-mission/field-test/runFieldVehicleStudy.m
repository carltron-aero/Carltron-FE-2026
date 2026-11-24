function summary = runFieldVehicleStudy(destination)
% Identify command response on the first two missions. Open evaluation files
% only after freezing the parameters. Run both vehicles natively in Simulink.
arguments
    destination (1,1) string = string(tempname)
end
folder=string(fileparts(mfilename('fullpath')));
lab=fileparts(folder);
originalPath=path; paths=onCleanup(@()path(originalPath));
addpath(folder,lab);
if ~isfolder(destination), mkdir(destination); end
metadata=jsondecode(fileread(fullfile(folder,'recordings.json')));
assert(isequal(string({metadata(1:2).role}),["fit","fit"]) && all(string({metadata(3:end).role})=="evaluation"));
outline=jsondecode(fileread(fullfile(lab,'runtime','src','prod','robot_core','parking_body.json')));
d=cell(numel(metadata),1);
for k=1:2
    d{k}=readRun(folder,metadata(k).id);
end
% Equal run weight, robust loss on the rear axle and the foremost body point.
% Coarse bounds keep command gains and response times physical.
lo=[.5 .01 .4 .01]; hi=[1.5 .5 2.5 .5];
initial=[1 .12 1 .12];
opts=optimoptions('fmincon','Display','off','Algorithm','sqp','OptimalityTolerance',1e-6);
[p,loss,flag]=fmincon(@(z)fitLoss(z,d(1:2)),initial,[],[],[],[],lo,hi,[],opts);
assert(flag>0 && isfinite(loss),'Identification did not converge.');
writetable(array2table(p,'VariableNames',{'speedGain','speedTauS','curvatureGain','yawTauS'}), ...
    fullfile(destination,'parameters.csv'));
for k=3:numel(metadata)
    d{k}=readRun(folder,metadata(k).id);
end
config=Simulink.fileGenControl('getConfig');
restore=onCleanup(@()Simulink.fileGenControl('setConfig','config',config,'keepPreviousPath',true));
Simulink.fileGenControl('set','CacheFolder',tempname,'CodeGenFolder',tempname,'createDir',true);
tapes=cell(size(d));
for k=1:numel(d)
    u=d{k}.u;
    tapes{k}=[u(:,2:4) (1:size(u,1))'==1];
end
tape=vertcat(tapes{:}); tape=[(0:size(tape,1)-1)'*.01 tape];
model=buildFieldModel(destination,p,tape);
load_system(fullfile(destination,model+".slx"));
closeModel=onCleanup(@()close_system(model,0));
result=sim(model);
nom=squeeze(result.nominal.Data); res=squeeze(result.response.Data);
if size(nom,1)==5,nom=nom';res=res';end
assert(size(nom,1)==size(tape,1) && isequal(size(res),size(nom)));
comparisons={}; pathsOut={}; first=1; fitDelta=0;
for k=1:numel(metadata)
    r=d{k}; n=size(r.u,1);
    baseline=[zeros(1,3);nom(first:first+n-1,1:3)];
    candidate=[zeros(1,3);res(first:first+n-1,1:3)];
    baseline(:,3)=unwrap(baseline(:,3)); candidate(:,3)=unwrap(candidate(:,3));
    parity=abs(candidate-fastVehicle(r,p)); fitDelta=max(fitDelta,max(parity,[],'all'));
    first=first+n;
    for horizon=[.25 .5 1]
        pairs=windows(r,horizon);
        for shift=[-.01 0 .01]
            a=pairs.startTime+shift; b=pairs.endTime+shift;
            estB=forecast(baseline,a,b,r.cam(pairs.startIndex,2:4));
            estC=forecast(candidate,a,b,r.cam(pairs.startIndex,2:4));
            real=r.cam(pairs.endIndex,2:4);
            out=pairs(:,{'phase','startTime','endTime','startIndex','endIndex'});
            out.startFrame=r.cam(pairs.startIndex,5); out.endFrame=r.cam(pairs.endIndex,5);
            out.horizonS=repmat(horizon,height(out),1); out.shiftMs=repmat(round(1000*shift),height(out),1);
            out.run=repmat(string(metadata(k).id),height(out),1); out.role=repmat(string(metadata(k).role),height(out),1);
            out.startX=r.cam(pairs.startIndex,2); out.startY=r.cam(pairs.startIndex,3);
            out.startYaw=r.cam(pairs.startIndex,4);
            out.realX=real(:,1); out.realY=real(:,2); out.realYaw=real(:,3);
            out.nomX=estB(:,1); out.nomY=estB(:,2); out.nomYaw=estB(:,3);
            out.fitX=estC(:,1); out.fitY=estC(:,2); out.fitYaw=estC(:,3);
            out.nomAxleMm=1e3*vecnorm(estB(:,1:2)-real(:,1:2),2,2);
            out.fitAxleMm=1e3*vecnorm(estC(:,1:2)-real(:,1:2),2,2);
            out.nomBodyMm=bodyError(estB,real,outline); out.fitBodyMm=bodyError(estC,real,outline);
            comparisons{end+1}=out; %#ok<AGROW>
        end
    end
    track=table(r.u(:,1),baseline(1:end-1,1),baseline(1:end-1,2),baseline(1:end-1,3), ...
        candidate(1:end-1,1),candidate(1:end-1,2),candidate(1:end-1,3), ...
        'VariableNames',{'timeS','nomX','nomY','nomYaw','fitX','fitY','fitYaw'});
    track.run=repmat(string(metadata(k).id),height(track),1); pathsOut{end+1}=track; %#ok<AGROW>
end
assert(fitDelta<1e-7,'The fitting implementation disagrees with Simulink.');
points=vertcat(comparisons{:}); writetable(points,fullfile(destination,'forecasts.csv'));
writetable(vertcat(pathsOut{:}),fullfile(destination,'model-tracks.csv'));
[g,summary]=findgroups(points(:,{'run','role','phase','horizonS','shiftMs'}));
summary.windows=splitapply(@numel,points.nomBodyMm,g);
summary.baselineBodyMedianMm=splitapply(@median,points.nomBodyMm,g);
summary.responseBodyMedianMm=splitapply(@median,points.fitBodyMm,g);
summary.baselineBodyP90Mm=splitapply(@(v)prctile(v,90),points.nomBodyMm,g);
summary.responseBodyP90Mm=splitapply(@(v)prctile(v,90),points.fitBodyMm,g);
writetable(summary,fullfile(destination,'by-run.csv'));
disp(p); fprintf('Largest difference between fitted equations and native simulation: %.3g\n',fitDelta);
disp(summary(summary.phase==2 & summary.horizonS==.5 & summary.shiftMs==0,:));
end

function r=readRun(folder,id)
r.u=readmatrix(fullfile(folder,string(id)+"-commands.csv"));
r.cam=readmatrix(fullfile(folder,string(id)+"-camera.csv"));
assert(all(diff(r.cam(:,1))>0) && max(abs(diff(r.u(:,1))-.01))<1e-6);
% Reuse the archived steering map at unit speed. Static geometry is identical.
steer=r.u(:,3); rolling=r.u(:,4)>0; radii=.107861+(.109576-.107861)*(steer>0);
r.curvature=-tan(deg2rad(40)*steer)/.104;
locked=~rolling & abs(steer)==.8; r.curvature(locked)=-sign(steer(locked))./radii(locked);
r.curvature(rolling)=-tan(steer(rolling)/.8.*atan(.104./radii(rolling)))/.104;
r.training=windows(r,.5);
r.training=[r.training; windows(r,1)];
r.training=r.training(r.training.phase==2,:);
end

function pairs=windows(r,h)
% Each horizon uses nonoverlapping actual frame pairs. Endpoints can be
% visible on opposite sides of a camera gap. No optical interpolation.
t=r.cam(:,1); next=-inf; selected=zeros(numel(t),5); n=0;
for i=1:numel(t)
    if t(i)<next || t(i)<.03 || t(i)+h+.06>r.u(end,1), continue; end
    [err,j]=min(abs(t-t(i)-h));
    if err>.036 || r.cam(i,6)~=r.cam(j,6), continue; end
    u=r.u(floor((t(i)-.01)*100)+1:ceil((t(j)+.01)*100)+1,:);
    if u(1,5)~=u(end,5) || any(u(:,6)>.06) || mean(abs(u(:,2)))<.10, continue; end
    n=n+1; selected(n,:)=[i,j,t(i),t(j),u(1,5)]; next=t(j);
end
pairs=array2table(selected(1:n,:),'VariableNames',{'startIndex','endIndex','startTime','endTime','phase'});
end

function loss=fitLoss(p,d)
loss=0;
for k=1:numel(d)
    r=d{k}; w=r.training;
    pred=forecast(fastVehicle(r,p),w.startTime,w.endTime,r.cam(w.startIndex,2:4));
    truth=r.cam(w.endIndex,2:4); translation=pred(:,1:2)-truth(:,1:2);
    nose=translation+.1968*([cos(pred(:,3)) sin(pred(:,3))]-[cos(truth(:,3)) sin(truth(:,3))]);
    loss=loss+mean(sqrt(.015^2+sum(translation.^2,2))+sqrt(.015^2+sum(nose.^2,2)))/numel(d);
end
end

function pose=fastVehicle(r,p)
% Vectorized identification form, cross-checked against the Simulink steps.
av=exp(-.01/p(2)); aw=exp(-.01/p(4));
v=filter(1-av,[1 -av],p(1)*r.u(:,2));
dy=.01*filter(1-aw,[1 -aw],v.*r.curvature*p(3));
yaw=cumsum(dy); mid=yaw-dy/2;
pose=[zeros(1,3); cumsum(.01*v.*cos(mid)) cumsum(.01*v.*sin(mid)) yaw];
end

function ret=forecast(trace,a,b,origin)
% Re-anchor the rigid displacement to a single observed starting pose.
% The actual ending pose is available only to the scorer.
lookup=@(t)trace(1+floor(100*t),:)+(100*t-floor(100*t)).* ...
    (trace(2+floor(100*t),:)-trace(1+floor(100*t),:));
s=lookup(a); e=lookup(b); delta=e(:,1:2)-s(:,1:2); yaw=origin(:,3)-s(:,3);
ret=[origin(:,1)+cos(yaw).*delta(:,1)-sin(yaw).*delta(:,2), ...
     origin(:,2)+sin(yaw).*delta(:,1)+cos(yaw).*delta(:,2),origin(:,3)+e(:,3)-s(:,3)];
end

function mm=bodyError(estimate,truth,outline)
dc=cos(estimate(:,3))-cos(truth(:,3)); ds=sin(estimate(:,3))-sin(truth(:,3));
x=estimate(:,1)-truth(:,1)+dc*outline(:,1)'-ds*outline(:,2)';
y=estimate(:,2)-truth(:,2)+ds*outline(:,1)'+dc*outline(:,2)';
mm=1000*max(hypot(x,y),[],2);
end
