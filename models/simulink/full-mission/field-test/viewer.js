"use strict";
const el = id => document.getElementById(id);
const field = FIELD_CLIPS, injection = RECORDED_INJECTION, missions = PIXEL_MISSIONS;
const courses = window.COURSE_RUNS || [];
const views = [
  ["Virtual pillars", "One drive, two virtual pillars", "Watch the recorded car approach the gold cross. On the right, the same onboard exposure enters the colour observer three times."],
  ["Vehicle forecast", "Where will the body be in one second?", "Both models start at the observed rear axle. Each receives the same recorded steering and speed requests while the real car continues through the bend."],
  ["Camera in the loop", "Which way does the car actually pass?", "Simulink moves the vehicle. Its new pose changes the next camera image, and the archived planner has to choose a side and finish the mission."],
  ["Course campaign", "Can the controller finish a new field?", "Each seed sets the pillar positions, colours, direction and camera conditions. The scorer checks the crossings and the vehicle outline throughout the drive."]
];
const caseNames={"green-pixels":"Green · visible","red-pixels":"Red · mirrored field","green-covered":"Green · covered","green-reopened":"Green · revealed at 10 s","red-same-position":"Red · same field as green","red-same-covered":"Red · same field, covered","ring-green":"Onboard classifier · green","ring-red":"Onboard classifier · red","ring-red-covered":"Onboard classifier · red covered","red-evidence-reopened":"Evidence required · red revealed at 14 s","red-evidence-covered":"Evidence required · red covered"};
let mode=0, selected=0, playing=false, last=0, elapsed=0;
caseNames["red-fallback-reopened"]="Original policy · red revealed at 14 s";
caseNames["red-evidence-visible"]="Evidence required · red always visible";
const pics=new Map();
function tile(id,asset,index,w,h){
  const canvas=el(id), ctx=canvas.getContext("2d"); canvas.width=w;canvas.height=h;
  if(index<0){ctx.fillStyle="#0e1517";ctx.fillRect(0,0,w,h);return;}
  if(!pics.has(asset)){const im=new Image();pics.set(asset,im);im.onload=draw;im.src="replay-media/"+asset+".webp";}
  const im=pics.get(asset);
  if(im.naturalWidth)ctx.drawImage(im,(index%4)*w,Math.floor(index/4)*h,w,h,0,0,w,h);
}
function line(ctx,x,y,color,width=2){
  ctx.strokeStyle=color;ctx.lineWidth=width;ctx.beginPath();x.forEach((v,j)=>j?ctx.lineTo(v,y[j]):ctx.moveTo(v,y[j]));ctx.stroke();
}
function map(run, i, multi){
  const canvas=el("mainCanvas");canvas.width=660;canvas.height=414;const ctx=canvas.getContext("2d");
  ctx.fillStyle="#111e20";ctx.fillRect(0,0,660,414);
  const scale=123,X=x=>330+x*scale,Y=y=>207-y*scale;
  ctx.fillStyle="#344544";ctx.fillRect(X(-1.5),Y(1.5),3*scale,3*scale);
  ctx.strokeStyle="#b5c3b6";ctx.lineWidth=2;ctx.strokeRect(X(-1.5),Y(1.5),3*scale,3*scale);
  ctx.fillStyle="#101b1c";ctx.fillRect(X(-.5),Y(.5),scale,scale);ctx.strokeRect(X(-.5),Y(.5),scale,scale);
  const route=run.route, segment=route.slice(0,i+1);line(ctx,segment.map(q=>X(q[1])),segment.map(q=>Y(q[2])),"#70e9cb",2.6);
  const pillars=multi?run.pillars:[{x:run.sign[0],y:run.sign[1],color:run.colour}];
  pillars.forEach(p=>{const x=X(p.x),y=Y(p.y);ctx.fillStyle=p.color==="GREEN"?"#77d650":"#fe725e";ctx.fillRect(x-4,y-4,8,8);ctx.strokeStyle="#12201a";ctx.lineWidth=1;ctx.strokeRect(x-4,y-4,8,8);});
  const q=route[i];ctx.save();ctx.translate(X(q[1]),Y(q[2]));ctx.rotate(-q[3]);ctx.fillStyle="#f5f1dd";ctx.strokeStyle="#111";ctx.lineWidth=1.7;ctx.beginPath();ctx.moveTo(25,0);ctx.lineTo(18,-7);ctx.lineTo(-4,-7);ctx.lineTo(-4,7);ctx.lineTo(18,7);ctx.closePath();ctx.fill();ctx.stroke();ctx.restore();
  ctx.fillStyle="#c8d1c7";ctx.font="13px Segoe UI, sans-serif";ctx.fillText("3 m",X(-1.5),Y(-1.5)+17);
}
function laser(q){
  const ctx=el("scan").getContext("2d");ctx.fillStyle="#101c1e";ctx.fillRect(0,0,380,128);
  ctx.strokeStyle="#415451";ctx.beginPath();ctx.moveTo(0,63);ctx.lineTo(380,63);ctx.moveTo(155,0);ctx.lineTo(155,128);ctx.stroke();
  ctx.fillStyle="#98d3c8";q.scan.forEach(([x,y])=>ctx.fillRect(155+x*.045,63-y*.045,2,2));
  ctx.fillStyle="#fff";ctx.fillRect(153,61,5,5);
}
function words(id,value){el(id).textContent=value;}
function maximum(){return mode===0?injection.frames.length-1:mode===1?field[selected].frames.length-1:(mode===2?missions:courses)[selected].route.length-1;}
function draw(){
  let i=Number(el("seek").value);
  el("scan").hidden=mode!==1;el("cue").hidden=mode<2;el("legend").innerHTML="";
  if(mode===0){
    const r=injection.frames[i];tile("mainCanvas","injection-field",i,600,360);tile("auxCanvas","recorded-injection",i,450,150);
    words("leftTitle","Overhead camera · physical run 30061");words("leftCap","Gold cross · virtual pillar location on the empty lane");
    words("rightTitle","Onboard camera · same crop, same exposure");
    const controls=["Original","Red insert","Green insert"];
    r.labels.forEach((v,j)=>{const b=document.createElement("div");b.append(controls[j],document.createElement("br"));const tag=document.createElement("b");tag.textContent=v==="OTHER"?"No colour":v.toLowerCase();b.append(tag);el("legend").append(b);});
    words("auxTitle","What changed in the image?");words("auxNote","Only the projected pillar. Optical Motion Tracking supplies its image location. The archived onboard colour classifier and the nine-column observer agreed on all three versions.");
    words("rightCap","Onboard frame "+r.seq+" · pillar range "+r.rangeM.toFixed(2)+" m");words("clock",(r.t-injection.frames[0].t).toFixed(2)+" s");
    words("reading","25 matched frames, three readings per frame");words("method","The original crop gave no colour on every frame. The observer read all 25 red inserts and all 25 green inserts correctly. These consecutive frames show that the injection reaches the observer. A physical pillar recorded at the same coordinates would test how closely the projection matches the real image.");
  }else if(mode===1){
    const r=field[selected],q=r.frames[i];tile("mainCanvas",r.id+"-field",i,660,400);tile("auxCanvas",r.id+"-floor",i,200,108);laser(q);
    words("leftTitle",r.title+" · physical drive");el("leftCap").innerHTML='<span class="amber">Amber · original model</span><span class="teal">Turquoise · fitted model</span><span>White · observed axle</span>';
    words("rightTitle","Onboard view · projected floor patch");words("auxTitle","Recorded LiDAR returns");words("auxNote","Origin at the scanner. One point in five is drawn.");
    words("rightCap","Onboard frame "+q.onboard+" · scan age "+q.scanAgeMs+" ms");words("clock",q.t.toFixed(2)+" s");
    words("reading","End of this forecast: "+r.nomMm+" mm → "+r.fitMm+" mm");words("method","Largest discrepancy between corresponding points on the vehicle outline at the end of this interval. The last selectable clip shows a case where the fitted model did worse.");
  }else{
    const multi=mode===3,run=(multi?courses:missions)[selected],q=run.route[i],t=q[0];map(run,i,multi);
    const imgs=multi?run.samples:run.picks.map(k=>run.events[k]);let j=imgs.findLastIndex(v=>v[0]<=t+.00001);
    tile("auxCanvas",run.name,j,360,180);words("rightTitle","Simulated fisheye · full image and search patch");
    const e=imgs[j];words("rightCap",e?"Last displayed image at "+e[0].toFixed(2)+" s · "+(multi?e[2]:e[1]):"Waiting for the first image query");
    words("leftTitle","Full-field Simulink drive");words("leftCap","Actual simulated path to "+t.toFixed(1)+" s · speed "+q[4].toFixed(2)+" m/s");words("clock",t.toFixed(1)+" s");
    if(multi){const s=run.score;words("auxTitle","Layout "+run.name.slice(-2)+" · "+run.pillars.length+" pillars");words("auxNote","Direction "+run.direction.toLowerCase()+" · first-sight range "+run.range.toFixed(2)+" m · camera delay "+Math.round(run.delay*1000)+" ms");
      words("reading",s.correct+" correct-side crossings of "+s.expected+" expected · "+(s.park?"park confirmed":"park unconfirmed"));words("method","Minimum simulated body clearance across all pillars "+s.gap.toFixed(1)+" mm; wall clearance "+s.wall.toFixed(1)+" mm. Every seed is shown, including incomplete missions and contacts. Camera images are sampled at actual query times.");}
    else{const s=run.score;words("auxTitle",q[5]?"Planner has committed a colour":"Planner has no committed colour");words("auxNote",(s.observer==="competition-ring"?"Archived onboard colour classifier. ":"Experimental nine-column colour observer. ")+(s.firstCommitS!=null?"First commitment at "+s.firstCommitS.toFixed(2)+" s.":"No commitment during the mission."));
      words("reading",s.correctPasses+" correct-side passes of 3 · "+s.matchedPixelQueries+" camera queries");words("method",s.requiresEvidence?"The candidate suppresses a default green decision when neither colour has a vote. Compare the temporarily covered and permanently covered cases.":"The archived controller can fall back to green after a colour timeout. Compare visible and covered red at the same position to see why a finish or a committed colour alone can hide a wrong-side pass.");}
  }
}
function position(i){el("seek").value=i;draw();}
function stop(){playing=false;words("play","Play");}
function cue(){const multi=mode===3,r=(multi?courses:missions)[selected],t=multi?r.samples[0]?.[0]:r.events[0]?.[0];const i=r.route.findIndex(q=>q[0]>=(t||0));position(Math.max(0,i));}
function setup(m){
  stop();mode=m;selected=0;words("title",views[m][1]);words("intro",views[m][2]);el("selWrap").hidden=m===0;
  [...el("nav").children].forEach((b,j)=>b.setAttribute("aria-pressed",String(j===m)));
  const choices=m===1?field.map(q=>q.title):m===2?missions.map(q=>caseNames[q.name]):m===3?courses.map(q=>q.name):[];
  el("choice").replaceChildren(...choices.map((s,j)=>new Option(s,j)));words("origin",["Recorded motion · synthetic pillars","Recorded motion · simulated outlines","Simulated motion · image-based colour","Seeded full-field simulations"][m]);
  el("courseTable").replaceChildren();if(m===3)courses.forEach((r,j)=>{let b=document.createElement("button");b.textContent=r.name.slice(-2)+" · "+r.score.correct+"/"+r.score.expected;b.onclick=()=>choose(j);el("courseTable").append(b);});choose(0);
}
function choose(j){stop();selected=j;el("choice").value=j;el("seek").max=maximum();if(mode>=2)cue();else position(mode===1?maximum():Math.floor(maximum()/2));if(mode===3)[...el("courseTable").children].forEach((b,k)=>b.setAttribute("aria-pressed",String(j===k)));}
views.forEach((v,i)=>{const b=document.createElement("button");b.textContent=v[0];b.onclick=()=>setup(i);el("nav").append(b);});
el("choice").onchange=()=>choose(+el("choice").value);el("seek").oninput=()=>{stop();draw();};el("cue").onclick=()=>{stop();cue();};
function tick(now){if(!playing)return;elapsed+=(now-last)/1000;last=now;const interval=mode===0?.105:mode===1?.13:.045;
  if(elapsed>=interval){const n=Math.floor(elapsed/interval);elapsed-=n*interval;const next=Math.min(maximum(),+el("seek").value+n);position(next);if(next===maximum()){stop();return;}}requestAnimationFrame(tick);}
el("play").onclick=()=>{if(playing){stop();return;}if(+el("seek").value===maximum())position(0);playing=true;words("play","Pause");last=performance.now();elapsed=0;requestAnimationFrame(tick);};
setup(0);
