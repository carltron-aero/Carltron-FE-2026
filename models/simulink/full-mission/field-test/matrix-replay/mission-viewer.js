"use strict";
const el=id=>document.getElementById(id);
const runs=window.MISSION_RUNS;
const byId=id=>runs.find(r=>r.config.id===id);
const matrixPair=!byId("mission-outage-original") && Boolean(byId("existing_red") && byId("existing_green_view"));
const original=byId(matrixPair?"existing_red":"mission-outage-original");
const candidate=byId(matrixPair?"existing_green_view":"mission-outage-evidence");
const preferred=byId("mission-visible") || (matrixPair?original:runs[0]);
const campaign=runs.filter(r=>r.config.id.startsWith("sensor-")||r.config.id.startsWith("holdout-")||r.config.layoutDraw);
const cache=new Map();
let run=matrixPair?candidate:preferred, compare=matrixPair, playing=false, time=0, updated=0;

function latest(rows,t,clock=(r)=>r[0]){
  let lo=0,hi=rows.length;
  while(lo<hi){const i=(lo+hi)>>1;if(clock(rows[i])<=t+1e-7)lo=i+1;else hi=i;}
  return lo-1;
}
function pose(rows,t){
  const i=Math.max(0,latest(rows,t));
  const p=rows[i], q=rows[Math.min(i+1,rows.length-1)];
  const f=q[0]>p[0]?Math.min(1,(t-p[0])/(q[0]-p[0])):0;
  const a=q[3]-p[3];
  return [p[1]+f*(q[1]-p[1]),p[2]+f*(q[2]-p[2]),p[3]+f*Math.atan2(Math.sin(a),Math.cos(a))];
}
const colour=(c)=>c==="GREEN"?"#8ce167":"#f37965";
const title=id=>({"existing_red":"Red pillar · red camera view","existing_green_view":"Red pillar · green camera view",
  "existing_red_late_colour":"Red pillar · delayed colour","mission-visible":"Complete mission · clear camera",
  "mission-outage-original":"Camera outage · original policy","mission-outage-evidence":"Camera outage · evidence required","mission-odometry-only":"Same course · odometry only","alignment-small":"LiDAR offset · small","alignment-medium":"LiDAR offset · medium","alignment-large":"LiDAR offset · large","depth-disabled":"Delayed LiDAR · reserve from LiDAR","depth-reserve":"Delayed LiDAR · reserve with depth","depth-obscured":"Delayed LiDAR · reserve with depth obscured","custom-layout":"Newly simulated layout","steady-step":"LiDAR · fixed timing","encoder-on":"LiDAR · recorded timing, encoder on","encoder-off":"LiDAR · recorded timing, encoder off"}[id] || ((id.startsWith("holdout-")?"Holdout ":id.startsWith("rules-")?"WRO card draw ":"Seed ") + id.split("-").at(-1)));
const stateNames=["Leaving starting bay","Navigating","Entering parking sequence","Parking entry","Reverse staging","Final parking approach","Parked"];
function contactObject(r){
  const object=r.score.contact.object;
  const pillar=r.layout.find(s=>s.id===object);
  return pillar?pillar.color.toLowerCase()+" pillar":object;
}

function scene(id,r,t,primary){
  const canvas=el(id), g=canvas.getContext("2d"), {width:w,height:h}=canvas;
  const scale=Math.min((w-90)/4.55,(h-48)/2.66);
  const P=(x,y,z=0)=>[w/2+scale*(.94*x-.39*y),h/2-scale*(.15*x+.56*y+1.12*z)+7];
  function shape(points,fill,stroke,weight=1){
    if(!points.length)return;
    g.beginPath();g.moveTo(...points[0]);for(const p of points.slice(1))g.lineTo(...p);
    if(fill){g.closePath();g.fillStyle=fill;g.fill();}
    if(stroke){g.strokeStyle=stroke;g.lineWidth=weight;g.stroke();}
  }
  function rectangle(x0,y0,x1,y1,z=0){return [P(x0,y0,z),P(x1,y0,z),P(x1,y1,z),P(x0,y1,z)];}
  function prism(x0,y0,x1,y1,z,wall,top){
    shape([P(x0,y0),P(x1,y0),P(x1,y0,z),P(x0,y0,z)],wall,"#101b1e");
    shape([P(x1,y0),P(x1,y1),P(x1,y1,z),P(x1,y0,z)],wall,"#101b1e");
    shape(rectangle(x0,y0,x1,y1,z),top,"#152428",1.15);
  }
  const bg=g.createLinearGradient(0,0,0,h);bg.addColorStop(0,"#1e3237");bg.addColorStop(1,"#101a1f");
  g.fillStyle=bg;g.fillRect(0,0,w,h);g.lineJoin="round";g.lineCap="round";
  shape(rectangle(-1.57,-1.56,1.57,1.55,-.10),"#10171a");
  shape(rectangle(-1.5,-1.5,1.5,1.5),"#afb8a8","#434e47");
  for(let line=-1.25;line<1.5;line+=.25){
    shape([P(line,-1.5),P(line,1.5)],null,"#9aa798");
    shape([P(-1.5,line),P(1.5,line)],null,"#9aa798");
  }
  shape(rectangle(.155,-1.5,.50,-1.30),"#a1a8ac","#546b70",1.4);
  prism(-1.53,1.50,1.53,1.53,.10,"#334943","#56746b");
  prism(-1.53,-1.5,-1.5,1.5,.10,"#334943","#56746b");
  prism(-.5,-.5,.5,.5,.10,"#4b6260","#667e77");
  for(const [x0,x1] of [[.135,.155],[.50,.52]])prism(x0,-1.50,x1,-1.30,.10,"#76556e","#9c7698");
  r.layout.slice().sort((a,b)=>P(a.x,a.y)[1]-P(b.x,b.y)[1]).forEach(s=>{
    prism(s.x-.025,s.y-.025,s.x+.025,s.y+.025,.10,s.color==="RED"?"#a33539":"#498d3a",colour(s.color));
  });
  const cap=Math.max(0,latest(r.route,t));
  const old=primary?"#2b6f66":"#8e5b4a", live=primary?"#13726a":"#a24531";
  const path=r.route.slice(0,cap+1), recent=Math.max(0,path.length-54);
  shape(path.map(q=>P(q[1],q[2],.006)),null,old,1.3);
  shape(path.slice(recent).map(q=>P(q[1],q[2],.01)),null,live,3);
  function vehicle(state,estimated){
    const [x,y,a]=state,c=Math.cos(a),s=Math.sin(a);
    const point=(f,l,z)=>P(x+c*f-s*l,y+s*f+c*l,z);
    const ground=[[-.04,-.057],[.19,-.057],[.19,.057],[-.04,.057]];
    if(estimated){
      g.setLineDash([3,4]);const outline=ground.concat([ground[0]]);
      shape(outline.map(q=>point(...q,.018)),null,"#fbdda2",1.9);g.setLineDash([]);return;
    }
    const [first,second,third,fourth]=ground;
    shape([point(...first,.018),point(...second,.018),point(...second,.055),point(...first,.055)],"#172025","#0e1619");
    shape([point(...second,.018),point(...third,.018),point(...third,.055),point(...second,.055)],"#354449","#0e1619");
    shape(ground.map(q=>point(...q,.055)),"#253136","#09181c",1.7);
    shape([[.12,-.043],[.164,-.043],[.164,.043],[.12,.043]].map(q=>point(...q,.056)),primary?"#76eed0":"#ffd19c");
    const [ox,oy]=point(.085,0,.086);g.beginPath();g.arc(ox,oy,Math.max(2,scale*.025),0,2*Math.PI);
    g.fillStyle="#c3c9be";g.fill();g.strokeStyle="#111c20";g.stroke();
  }
  vehicle(pose(r.localisation,t),true);vehicle(pose(r.route,t),false);
  prism(-1.53,-1.53,1.53,-1.50,.065,"#455954","#668278");
  prism(1.50,-1.5,1.53,1.5,.075,"#455954","#668278");
  const label=matrixPair?(primary?"CAMERA VIEW · GREEN":"CAMERA VIEW · RED"):
    (primary?"EVIDENCE REQUIRED":"ORIGINAL TIMEOUT");
  g.font="600 15px Segoe UI";g.fillStyle=primary?"#a7f2de":"#ffc5a2";g.fillText(compare?label:"3 m × 3 m",20,29);
  const passed=r.crossings.filter(p=>p[0]<=t);
  const current=passed.at(-1);
  if(current){
    const affected=r.layout.find(p=>p.id===current[1]);const [x,y]=P(affected.x,affected.y,.156);
    g.strokeStyle=current[2]?"#dcfff0":"#e65c53";g.lineWidth=2;
    g.beginPath();g.arc(x,y,12,0,2*Math.PI);g.stroke();
  }
}

function fisheye(r,t){
  const i=Math.max(0,latest(r.cameraTimes,t,x=>x)), group=Math.floor(i/64), k=i%64, key=r.config.id+"-"+group;
  const g=el("camera").getContext("2d");g.fillStyle="#0c1519";g.fillRect(0,0,220,220);
  if(!cache.has(key)){
    const im=new Image();cache.set(key,im);im.onload=()=>{if(!playing)draw();};
    im.src=typeof EMBEDDED_FRAMES==="undefined"?"media/"+key+".webp":EMBEDDED_FRAMES[key];
  }
  const source=cache.get(key);
  if(source.naturalWidth){
    const left=(k%8)*220,top=Math.floor(k/8)*220;
    g.drawImage(source,left,top,220,220,0,0,220,220);
    const target=r.cameraTargets?.[i];
    if(target){
      const [x,y]=target;g.strokeStyle="#ffdfac";g.lineWidth=1.2;
      g.strokeRect(x-8,y-8,16,16);
      const sx=Math.max(0,Math.min(x-12,196)),sy=Math.max(0,Math.min(y-12,196));
      g.imageSmoothingEnabled=false;g.drawImage(source,left+sx,top+sy,24,24,76,76,68,68);
      g.imageSmoothingEnabled=true;g.strokeRect(76,76,68,68);
    }
  }
  const blind=r.config.blindWindow || [0,0];
  el("cameraNote").textContent=(t>=blind[0]&&t<blind[1]?"Pillars obscured":"Rendered from vehicle pose")+" · "+r.cameraTimes[i].toFixed(2)+" s";
}

function lidar(r,t){
  const g=el("lidar").getContext("2d");g.fillStyle="#101a1f";g.fillRect(0,0,220,220);
  const scan=r.scans[latest(r.scans,t)]; const x=110,y=110,sc=44;
  g.strokeStyle="#355358";
  for(let i=.5;i<=2;i+=.5){g.beginPath();g.arc(x,y,i*sc,0,2*Math.PI);g.stroke();}
  g.strokeStyle="#55736e";g.beginPath();g.moveTo(110,110);g.lineTo(110,19);g.stroke();
  g.fillStyle="#91e7d2";
  if(scan)scan[1].forEach((d,i)=>{
    if(d==null||d>2470)return;
    const a=-Math.PI+2*Math.PI*i/scan[1].length;
    g.fillRect(x-d*.001*sc*Math.sin(a)-.5,y-d*.001*sc*Math.cos(a)-.5,1.7,1.7);
  });
  g.fillStyle="#eef3de";g.fillRect(108,108,4,4);
  const sample=r.localisation[Math.max(0,latest(r.localisation,t))];
  el("scanNote").textContent=scan?"Latest sweep · "+Math.max(0,sample[7]).toFixed(0)+" ms at steering":"Waiting for first sweep";
}

function drawDepth(r,t){
  const images=r.depthImages||[];
  el("depthPanel").hidden=!images.length;
  if(!images.length)return;
  const g=el("depthMap").getContext("2d");
  const image=images[latest(images,t)];
  const rgb=g.createImageData(25,25);
  (image?.[1]||Array(625).fill(255)).forEach((code,index)=>{
    const f=Math.min(1,(code/5.1)**2/1500);
    const colour=code===255||code===0?[12,24,30]:[Math.round(241-210*f),Math.round(214-119*f),Math.round(76+127*f)];
    rgb.data.set([...colour,255],index*4);
  });
  g.putImageData(rgb,0,0);
  const packets=r.depthObservations||[];
  const j=latest(packets,t,p=>p[1]), packet=packets[j];
  const note=packet&&packet[3]&&t-packet[0]<=.13
    ? "Confirmed forward range "+packet[2].toFixed(2)+" m" : "No fresh confirmed range";
  el("depthNote").textContent=note;
}

function decisions(r,t,main){
  const q=r.route[Math.max(0,latest(r.route,t))];
  const relevant=items=>compare?items.filter(event=>event[1]===r.config.slot):items;
  const queries=relevant(r.queries), commits=relevant(r.commits);
  const vote=queries[latest(queries,t)], commit=commits[latest(commits,t)];
  const blind=r.config.blindWindow || [0,0];
  const outage=t>=blind[0]&&t<blind[1];
  let phase=stateNames[q[11]] || stateNames[0];
  if(r.score.contact&&t>=r.score.contact.timeS-.02)phase="Contact · "+contactObject(r);
  else if(q[9])phase="Reversing to make room";
  else if(q[8]&&outage&&vote)phase="Waiting for colour";
  else if(q[10])phase="Slowing for unclassified obstacle";
  const label=commit?(compare?"First pillar · ":"")+"committed "+commit[2].toLowerCase():"No colour committed";
  const query=vote?"Last query "+vote[2].toLowerCase()+" at "+vote[0].toFixed(2)+" s":"Awaiting colour query";
  el(main?"decision":"decisionTitleB").textContent=phase+" · "+label;
  el(main?"vote":"voteB").textContent=query;
  return q;
}

function telemetry(r,now){
  const canvas=el("telemetry"), g=canvas.getContext("2d"), {width:w,height:h}=canvas;
  const mode=el("telemetryMode").value, motion=mode==="speed", scanAge=mode==="scanAge", duration=maxTime();
  const rows=motion?r.route:scanAge?r.localisation.filter(q=>q[7]>=0):r.localisation;
  function signals(q){
    if(motion)return [q[4],q[5]];
    if(scanAge)return [q[7]];
    const truth=pose(r.route,q[0]);
    return [Math.hypot(truth[0]-q[1],truth[1]-q[2])*1000,Math.hypot(truth[0]-q[4],truth[1]-q[5])*1000];
  }
  const samples=rows.map(signals);
  const values=samples.flat();
  const high=Math.max(scanAge?300:motion?.2:10,...values)*1.10;
  const low=motion?Math.min(0,...values)*1.1:0;
  const X=t=>58+t/duration*(w-76), Y=v=>h-23-(v-low)/(high-low)*(h-38);
  g.clearRect(0,0,w,h);
  g.font="12px Segoe UI";
  for(let j=0;j<=3;j++){
    const v=low+(high-low)*j/3, y=Y(v);
    g.strokeStyle="#34484b";g.beginPath();g.moveTo(58,y);g.lineTo(w-17,y);g.stroke();
    g.fillStyle="#b9cbc4";g.fillText(v.toFixed(motion?2:0),14,y+3);
  }
  const blind=r.config.blindWindow;
  if(blind){g.fillStyle="#b2714d30";g.fillRect(X(blind[0]),15,X(blind[1])-X(blind[0]),h-38);}
  const colors=scanAge?["#87e7cd"]:["#87e7cd","#e8b388"];
  colors.forEach((color,i)=>{
    g.strokeStyle=color;g.lineWidth=i===0?2.2:1.4;g.setLineDash(i===0?[]:[4,4]);
    g.beginPath();rows.forEach((q,index)=>{const x=X(q[0]),y=Y(samples[index][i]);if(index)g.lineTo(x,y);else g.moveTo(x,y);});g.stroke();
  });
  g.setLineDash([]);g.strokeStyle="#eeeccf";g.lineWidth=1.2;
  g.beginPath();g.moveTo(X(now),13);g.lineTo(X(now),h-18);g.stroke();
  g.fillStyle="#b9cbc4";g.fillText("0 s",58,h-5);g.fillText(duration.toFixed(1)+" s",w-65,h-5);
  el("telemetryLegend").textContent=scanAge?"ms since the midpoint of the most recently delivered simulated sweep":
    motion?"m/s · turquoise vehicle speed · amber requested speed":"mm · turquoise corrected estimate · amber odometry alone · sampled against the displayed trajectory";
}

function draw(){
  const lastTime=run.score.elapsedS;
  const t=Math.min(time,lastTime);
  scene("scene",run,t,true);
  if(compare)scene("sceneB",original,Math.min(time,original.score.elapsedS),false);
  fisheye(run,t);lidar(run,t);drawDepth(run,t);
  telemetry(run,time);
  const q=decisions(run,t,true);
  if(compare){
    decisions(original,Math.min(time,original.score.elapsedS),false);
    [[run,"pairA"],[original,"pairB"]].forEach(([scenario,id])=>{
      const seen=scenario.crossings.filter(x=>x[0]<=time);
      const count=seen.filter(x=>x[2]).length;
      el(id).textContent=count+" / "+scenario.score.expected+" correct passes";
      const wrong=seen.length-count;
      el(id+"Detail").textContent=(wrong?wrong+" wrong-side "+(wrong===1?"pass":"passes"):"All crossings so far correct")+
        (time>=scenario.score.elapsedS&&scenario.score.park?" · Parked":"");
    });
  }
  const passes=run.crossings.filter(x=>x[0]<=t&&x[2]).length;
  el("speed").textContent=q[4].toFixed(2)+" m/s";el("laps").textContent=q[7]+" / 3";
  el("passes").textContent=passes+" / "+run.score.expected;
  el("clock").textContent=time.toFixed(1)+" s";el("seek").value=time;
  el("progress").textContent=(compare?(matrixPair?"Matched recolouring":"Matched camera outage"):"Scenario · "+title(run.config.id))+" · "+(run.config.direction==="CLOCK"?"clockwise":"counterclockwise");
  const decisionEvents=run.commits.filter(a=>a[0]<=t).map(([s,slot,c])=>[s,"Colour committed "+c.toLowerCase()+" · "+slot]);
  const passEvents=run.crossings.filter(a=>a[0]<=t).map(([s,slot,good])=>[s,(good?"Correct pass · ":"Wrong side · ")+slot,good?"good":"bad"]);
  const list=decisionEvents.concat(passEvents).sort((a,b)=>b[0]-a[0]).slice(0,5);
  if(!list.length)list.push([0,"Mission initialized"]);
  el("history").replaceChildren(...list.map(([s,description,tone])=>{
    const row=document.createElement("div"),when=document.createElement("time"),label=document.createElement("span");
    when.textContent=s.toFixed(2)+" s";label.textContent=description;label.className=tone||"";row.append(when,label);return row;
  }));
}

function seek(t){time=Math.max(0,Math.min(t,maxTime()));draw();}
function maxTime(){return compare?Math.max(run.score.elapsedS,original.score.elapsedS):run.score.elapsedS;}
function stop(){playing=false;el("play").textContent="Play";}
function setup(){
  stop();el("seek").max=maxTime();
  el("sceneB").hidden=!compare;el("decisionB").hidden=!compare;
  el("pairResults").hidden=!compare;
  el("worldViews").classList.toggle("paired",compare);
  el("sceneLabel").textContent=compare?(matrixPair?"Same red pillar, different camera reports":"Same layout and outage, two controller policies"):"Full field";
  const score=run.score, baseline=compare?original.score:null;
  el("checks").textContent=compare?baseline.correct+"/"+baseline.expected+(matrixPair?" red view vs ":" original vs ")+score.correct+"/"+score.expected+(matrixPair?" green view correct-side crossings. ":" candidate correct-side crossings. ")+(score.park?"The compared car parked in the bay.":"Parking incomplete."):
    score.correct+"/"+score.expected+" correct-side crossings. "+(score.park?"Parked at rest.":"Parking incomplete.");
  el("position").textContent="95th-percentile position error in this simulation · "+score.odometryP95mm+" mm with odometry alone, "+score.correctedP95mm+" mm with wall updates.";
  el("bounds").textContent=score.contact?"Test stopped at first modeled "+contactObject(run)+" contact at "+score.contact.timeS.toFixed(2)+" s.":
    "Minimum body-to-pillar gap "+score.gap.toFixed(1)+" mm · results checked against simulated position and chassis outline.";
  const timing=score.scanTiming;
  if(timing?.p95AgeMs != null){
    el("bounds").textContent += " Accepted wall-fit age P95 "+timing.p95AgeMs.toFixed(0)+" ms. "+
      timing.atLeast200Ms+" ticks at or above 200 ms.";
  }
  const markers=[[0,"Start"]];
  const gate=run.config.blindWindow;
  if(gate){markers.push([gate[0],"Camera outage"],[gate[1],"Visibility restored"]);}
  const cameraOnset=run.config.pillarMatrix?.cameraOnsetS;
  if(cameraOnset>0)markers.push([cameraOnset,"Colour becomes visible"]);
  if(run.commits.length)markers.push([run.commits[0][0],"First colour commitment"]);
  if(run.score.contact)markers.push([run.score.contact.timeS,"First contact"]);
  const depth=run.depthObservations?.find(packet=>packet[3]);
  if(depth)markers.push([depth[1],"First confirmed depth range"]);
  if(run.crossings.length)markers.push([run.crossings[0][0],"First crossing"]);
  const park=run.route.find(x=>x[11]>=2);
  if(park)markers.push([park[0],"Parking"]);
  markers.sort((a,b)=>a[0]-b[0]);
  el("markers").replaceChildren(...markers.map(([t,label])=>{
    const button=document.createElement("button");button.textContent=label;button.onclick=()=>{stop();seek(t);};return button;
  }));
  seek(compare ? Math.max(0,(original.commits[0]?.[0] || 0)-.25) : 0);
}
function step(now){
  if(!playing)return;
  const delta=Math.min(.12,(now-updated)/1000)*Number(el("rate").value);
  updated=now;
  seek(time+delta);
  if(time>=maxTime())stop();else requestAnimationFrame(step);
}
el("run").replaceChildren(...runs.map(r=>new Option(title(r.config.id),r.config.id)));
el("run").value=run.config.id;
el("run").onchange=()=>{compare=false;el("compare").setAttribute("aria-pressed","false");run=runs.find(r=>r.config.id===el("run").value);setup();};
el("campaignTitle").textContent="Seeded courses · "+campaign.filter(r=>r.score.success).length+"/"+campaign.length+" completed all checks";
el("layouts").replaceChildren(...campaign.map(r=>{
  const b=document.createElement("button"), label=document.createElement("span"), detail=document.createElement("small");
  label.textContent=title(r.config.id);detail.textContent=r.score.correct+"/"+r.score.expected+" correct · "+(r.score.park?"parked":"incomplete");
  detail.className=r.score.success?"good":"bad";
  b.append(label,detail);
  b.onclick=()=>{el("run").value=r.config.id;el("run").onchange();el("run").focus();};
  return b;
}));
el("compare").disabled=!(original&&candidate);
if(matrixPair){
  document.title="The Matrix · Carltron Mission Lab";
  document.querySelector("h1").textContent="The Matrix";
  document.querySelector(".intro").textContent="Follow two native Simulink runs with the same red pillar. The camera reports green on the left and red on the right. The course and controller start from the same configuration.";
  el("compare").textContent="Compare camera colours";
  el("compare").setAttribute("aria-pressed","true");
  el("campaignTitle").parentElement.hidden=true;
}
el("compare").onclick=()=>{
  compare=!compare;el("compare").setAttribute("aria-pressed",String(compare));
  run=compare?candidate:preferred;el("run").value=run.config.id;setup();
};
el("seek").oninput=()=>{stop();seek(+el("seek").value);};
el("telemetryMode").onchange=()=>telemetry(run,time);
el("telemetry").onclick=event=>{
  const rect=event.currentTarget.getBoundingClientRect();
  const x=(event.clientX-rect.left)/rect.width*1100;
  stop();seek((x-58)/(1100-76)*maxTime());
};
el("play").onclick=()=>{if(playing)return stop();if(time>=maxTime())seek(0);playing=true;el("play").textContent="Pause";updated=performance.now();requestAnimationFrame(step);};
setup();
