"use strict";

const $ = id => document.getElementById(id);
const $$ = sel => [...document.querySelectorAll(sel)];
const palette = ["#78dfca","#f2a665","#b4baf2","#b1cbd2","#ebd496"];
const number=(x,d=1)=>Number.isFinite(x)?Number(x).toFixed(d):"—";
const statusText=(element,text)=>{if(element.textContent!==text) element.textContent=text;};

async function inflate(encoded) {
  const bytes=Uint8Array.from(atob(encoded),x=>x.charCodeAt(0));
  const stream=new Blob([bytes]).stream().pipeThrough(new DecompressionStream("gzip"));
  return new Response(stream).json();
}

function lowerBound(values,x,accessor=x=>x) {
  let l=0,r=values.length;
  while(l<r){const m=(l+r)>>>1;if(accessor(values[m])<x)l=m+1;else r=m;}
  return l;
}

function decodeGeometry(records, size, origin) {
  const buffer=new Int16Array(size);
  return records.map(([f,base64],i)=>{
    const raw=Uint8Array.from(atob(base64),x=>x.charCodeAt(0));
    const view=new DataView(raw.buffer);
    if(i===0) for(let j=0;j<size;j++) buffer[j]=view.getInt16(j*2,true);
    else for(let j=0;j<raw.length;j+=4) buffer[view.getUint16(j,true)]=view.getInt16(j+2,true);
    return [f,Float32Array.from(buffer,r=>(r+origin)/1e6)];
  });
}

function decodeFrames(track,layout,count){
  if(Array.isArray(track))return track;
  const raw=Uint8Array.from(atob(track),x=>x.charCodeAt(0)),view=new DataView(raw.buffer);
  const frames=Array.from({length:count},()=>[]);
  let offset=0;
  for(const [length,scale] of layout){
    const group=Array.from({length:count},()=>Array(length).fill(0));
    for(let channel=0;channel<length;channel++){
      let last=0;
      for(let i=0;i<count;i++){
        last+=view.getInt32(offset,true);offset+=4;
        group[i][channel]=last/scale;
      }
    }
    group.forEach((g,i)=>frames[i].push(g));
  }
  for(const f of frames){
    f[4]=Array.from({length:7},(_,i)=>f[4].slice(3*i,3*i+3));
    f[7]=Array.from({length:7},(_,i)=>f[7].slice(6*i,6*i+6));
  }
  return frames;
}

function plot(canvas,curves,options={}) {
  const rect=canvas.getBoundingClientRect();
  if(rect.width<10||rect.height<8) return;
  const dpr=Math.min(2,devicePixelRatio||1);
  const W=Math.round(rect.width),H=Math.round(rect.height);
  if(canvas.width!==Math.round(W*dpr)||canvas.height!==Math.round(H*dpr)){
    canvas.width=Math.round(W*dpr);canvas.height=Math.round(H*dpr);
  }
  const ctx=canvas.getContext("2d");ctx.setTransform(dpr,0,0,dpr,0,0);ctx.clearRect(0,0,W,H);
  const all=curves.flatMap(c=>c.points).filter(([x,y])=>Number.isFinite(x)&&Number.isFinite(y));
  if(all.length<2) return;
  const xs=all.map(p=>p[0]),ys=all.map(p=>p[1]);
  let l=options.xMin??Math.min(...xs),r=options.xMax??Math.max(...xs);
  let b=options.yMin??Math.min(...ys),t=options.yMax??Math.max(...ys);
  if(Math.abs(t-b)<1e-9){t+=.5;b-=.5;}
  if(r<=l) r=l+1.;
  if(!options.spark){const pad=(t-b)*.08;t+=pad;if(options.yMin===undefined)b-=pad;}
  const gx=options.spark?0:33, gy=options.spark?0:13, xmax=W-3,ymax=H-(options.spark?1:19);
  const X=x=>gx+(x-l)/(r-l)*(xmax-gx);
  const Y=y=>ymax-(y-b)/(t-b)*(ymax-gy);
  if(!options.spark){
    ctx.font="9px Consolas,monospace";ctx.textAlign="right";ctx.textBaseline="middle";
    for(let k=0;k<4;k++){
      const y=gy+(ymax-gy)*k/3;
      ctx.strokeStyle="#23373b";ctx.beginPath();ctx.moveTo(gx,y);ctx.lineTo(xmax,y);ctx.stroke();
      ctx.fillStyle="#8ba0a1";ctx.fillText(number(t-(t-b)*k/3,t-b<6?1:0),gx-5,y);
    }
    ctx.textAlign="center";
    for(let k=0;k<4;k++){
      const xx=gx+(xmax-gx)*k/3;
      ctx.strokeStyle="#1c2d31";ctx.beginPath();ctx.moveTo(xx,gy);ctx.lineTo(xx,ymax);ctx.stroke();
      const label=l+(r-l)*k/3;
      ctx.fillStyle="#8ba0a1";ctx.fillText(options.xFormat?options.xFormat(label):number(label,r-l<10?1:0),Math.min(W-9,xx),ymax+11);
    }
  }
  ctx.save();ctx.beginPath();ctx.rect(gx,gy,xmax-gx,Math.max(1,ymax-gy));ctx.clip();
  curves.forEach((c,i)=>{
    ctx.beginPath();ctx.lineWidth=options.spark?1.4:1.55;ctx.strokeStyle=c.color??palette[i%palette.length];
    ctx.setLineDash(c.dash??[]);let started=false;
    for(const [x,y] of c.points){
      if(!Number.isFinite(y)){started=false;continue;}
      if(started)ctx.lineTo(X(x),Y(y));else{ctx.moveTo(X(x),Y(y));started=true;}
    }
    ctx.stroke();
  });
  ctx.setLineDash([]);
  if(Number.isFinite(options.cursor)){
    const c=X(options.cursor);
    ctx.strokeStyle="#a7ccca82";ctx.lineWidth=1;
    ctx.beginPath();ctx.moveTo(c,gy);ctx.lineTo(c,ymax);ctx.stroke();
  }
  ctx.restore();
}

const graphNames=[
  ["Cutting and axis error","mm",["axis_offset_mm","relative_mm"]],
  ["Cutting force","N",["front_n","rear_n"]],
  ["Work speed","RPM",["rpm","goal_rpm"]],
  ["Total mechanical power","W",["power_w"]],
  ["Modal displacement","mm",["bend_mm"]],
  ["Mechanical work","J",["energy_j","cut_work_j"]],
  ["Clamp and brace loads","N",["bearing_n","brace_n"]],
  ["Energy balance residual","J",["balance_j"]],
];

async function start(){
  const bundle=await inflate(window.LATHE_BUNDLE),meta=bundle.schema;
  const field=Object.fromEntries(meta.fields.map((s,i)=>[s,i]));
  const all=bundle.replays;
  const catalog=bundle.tracks??{};
  window.LATHE_TRACKS={};
  const selects=$("runSelect");
  let scene=null,mini=null;
  try {scene=new LatheScene($("scene"),meta);}
  catch(error){$("sceneError").hidden=false;statusText($("sceneError"),error.message);}
  const timeState={value:0,pause:true,last:0,modified:true,ui:-1};
  const options={camera:"system",section:false,flex:false,forces:false,paths:false,split:false};
  const viewLabels={system:"Machine overview",cut:"Tool–workpiece interface",axis:"Axial profile",film:"Director camera"};
  let series,latest,radii=[],tab="signals",newIndex=0;
  function addCase(key,item){const o=new Option(item.label,key);selects.add(o);}
  Object.entries(all).forEach(([key,item])=>addCase(key,item));
  Object.entries(catalog).forEach(([key,label])=>addCase(key,{label}));
  async function loadTrack(key){
    if(all[key])return;
    if(!Object.hasOwn(catalog,key))throw new Error("Unknown replay");
    await new Promise((resolve,reject)=>{
      const script=document.createElement("script");
      script.src=`replays/${key}.js`;script.onload=resolve;script.onerror=()=>reject(new Error("Replay unavailable"));
      document.head.append(script);
    });
    all[key]=await inflate(window.LATHE_TRACKS[key]);
  }
  const charts=graphNames.map(([title,unit,fields])=>{
    const card=document.createElement("article");card.className="chart-card";
    const heading=document.createElement("h3");heading.textContent=title;
    const label=document.createElement("span");label.textContent=unit;heading.append(label);
    const canvas=document.createElement("canvas");canvas.setAttribute("aria-label",title);
    card.append(heading,canvas);$("signals").append(card);return {canvas,fields};
  });
  const loads=meta.stations.map((name,i)=>{
    const row=document.createElement("div");row.className="loadline";
    const label=document.createElement("span");label.textContent=name;
    const track=document.createElement("div");track.className="track";
    const bar=document.createElement("i");track.append(bar);
    const text=document.createElement("small");row.append(label,track,text);$("loads").append(row);
    return {row,label,bar,text};
  });

  function select(key,seekCut){
    series=all[key];selects.value=key;
    const stock=series.stock;
    series.end=series.telemetry.at(-1)[0];
    series.snapshots??=decodeGeometry(stock.geometry,stock.x.length*stock.angle.length,meta.radius_origin_um);
    series.decoded??=decodeFrames(series.frames,meta.layout,series.telemetry.length);
    series.positions??=series.decoded.map(f=>geometry(meta,f[0],series.anchors).map(o=>o.tip));
    // Visualization decimates the axial mesh for mobile while charts/export retain every sector.
    series.indexX=stock.x.map((_,i)=>i).filter((i)=>i% (stock.x.length>93?2:1)===0||i===stock.x.length-1);
    series.visual_x=series.indexX.map(i=>stock.x[i]);
    series.visual_angles=stock.angle;
    $("sectionIndex").max=stock.x.length-1;$("sectionIndex").value=Math.floor((stock.x.length-1)/2);
    statusText($("caseInfo"),series.summary.status==="complete"?
      `${number(series.summary.duration_s,2)} s cycle • ${series.settings.rpm} RPM program`:series.summary.status);
    timeState.value=seekCut?(series.events.find(e=>e.stage==="Twin roughing")?.time??0)+1.32:0;
    timeState.value=Math.min(series.end,timeState.value);
    timeState.ui=-1;timeState.modified=true;
    const steps=$("process");steps.replaceChildren();$("ticks").replaceChildren();
    const ports=series.events.filter(e=>meta.stages.includes(e.stage));
    for(const e of ports){
      const li=document.createElement("li"),button=document.createElement("button");
      button.dataset.stage=e.stage;button.dataset.time=e.time;
      const icon=document.createElement("i"),text=document.createElement("span"),clock=document.createElement("time");
      text.textContent=e.stage;clock.textContent=number(e.time,0)+"s";
      button.append(icon,text,clock);button.addEventListener("click",()=>seek(e.time));li.append(button);steps.append(li);
      const tick=document.createElement("i");tick.style.left=`${Math.min(100,100*e.time/Math.max(.01,series.end))}%`;tick.title=e.stage;$("ticks").append(tick);
    }
    for(const e of series.events.filter(e=>!meta.stages.includes(e.stage))){
      const tick=document.createElement("i");
      tick.style.background="#f2a665";tick.style.left=`${100*e.time/Math.max(.01,series.end)}%`;tick.title=e.stage;$("ticks").append(tick);
    }
    rebuildCompare();render();
  }

  function seek(value){
    timeState.value=Math.min(series.end,Math.max(0,value));timeState.modified=true;
    if(timeState.pause) render();
  }
  function togglePlay(){
    if(timeState.value>=series.end-.001)timeState.value=0;
    timeState.pause=!timeState.pause;
    statusText($("play"),timeState.pause?"▶︎":"❚❚");
    $("play").setAttribute("aria-label",timeState.pause?"Play":"Pause");
    timeState.modified=true;
  }
  function interpolatedFrame(value){
    const t=series.telemetry, j=Math.min(t.length-1,lowerBound(t,value,t=>t[0])),i=Math.max(0,j-1);
    const k=i===j?0:Math.min(1,Math.max(0,(value-t[i][0])/(t[j][0]-t[i][0])));
    const fa=series.decoded[i],fb=series.decoded[j],q=fa[0].map((x,n)=>x+k*(fb[0][n]-x));
    const base=6*meta.stations.length;
    const frame={time:value,index:i,stage:t[i][field.stage],q,
      v:fa[1],effort:fa[2],latch:fa[3],forces:fa[4],reference:fa[5],braces:fa[6],active:fa[7],
      insert:fa[8],com:q.slice(base,base+3),paths:[],chips:[]};
    if(options.paths){
      for(let s=0;s<meta.stations.length;s++)frame.paths.push(series.positions.filter((_,p)=>p<=i&&p>=i-65&&p%4===0).map(p=>p[s]));
    }
    for(let a=Math.max(1,i-9);a<=i;a++){
      const d=t[a][field.removed_cm3]-t[a-1][field.removed_cm3];
      if(d<=.007)continue;
      const seed=1.13*a+2.4;
      const force0=t[a][field.front_n],force1=t[a][field.rear_n];
      const age=Math.max(0,value-t[a][0]);
      for(let k=0;k<Math.min(5,1+Math.ceil(d/9));k++){
        const station=force0+force1<=.1||Math.abs(Math.sin(seed+k*.9))>force0/(force0+force1)?3:2;
        const p=series.positions[a][station],sign=station===2?-1:1,turb=seed+k*2.16;
        const displacement=[.23*Math.cos(turb)*age,sign*(.18+.07*Math.sin(turb))*age,
          (sign*.41+.12*Math.cos(turb))*age-2.9*age*age];
        frame.chips.push({center:V.add(p,displacement),size:Math.max(.002,.006-.008*age)*(k%2?.76:1)});
      }
    }
    return frame;
  }
  function shapeAt(i){
    const records=series.snapshots,j=Math.min(records.length-1,lowerBound(records,i,row=>row[0]));
    const a=records[Math.max(0,j-1)],b=records[j],k=(b[0]>a[0])?Math.min(1,Math.max(0,(i-a[0])/(b[0]-a[0]))):0;
    return Float32Array.from(a[1],(x,l)=>x+k*(b[1][l]-x));
  }
  function paintProfile(){
    const stock=series.stock,na=stock.angle.length;
    const mean=stock.x.map((_,i)=>radii.subarray(i*na,(i+1)*na).reduce((a,b)=>a+b,0)/na);
    const target=stock.x.map((x,i)=>[x*1e3,stock.target[i]*1e3]);
    plot($("profileChart"),[{points:stock.x.map((x,i)=>[x*1e3,mean[i]*1e3])},{points:target,dash:[4,4]}],{yMin:35,yMax:76});
    const i=Number($("sectionIndex").value);
    statusText($("sectionLabel"),`${number(stock.x[i]*1e3,0)} mm`);
    plot($("roundChart"),[{points:stock.angle.map((x,j)=>[x*180/Math.PI,1e3*(radii[i*na+j]-mean[i])])}],{xMin:0,xMax:360});
  }
  function paintStability(){
    const f=bundle.frequency;if(!f?.hz?.length)return;
    const hz=f.hz.map(Math.log10), list=Object.values(f.curves);
    plot($("responseChart"),list.map(a=>({points:hz.map((h,i)=>[h,a.compliance_um_per_n[i]])})),
      {xFormat:x=>number(10**x,x<0?1:0)});
    plot($("lobeChart"),list.map(a=>({points:f.rpm.map((rpm,i)=>[rpm,a.crossing_n_m[i]===null?NaN:a.crossing_n_m[i]/1000])})),{yMin:0});
    $("responseChart").title=Object.keys(f.curves).join(" · ");
    const modes=bundle.results.modes?.module_disabled_max_real_per_s??{};
    if(!$("modes").childElementCount)for(const [k,v] of Object.entries(modes)){
      const item=document.createElement("span"),val=document.createElement("b");
      item.textContent=k;val.textContent=`${v>=0?"+":""}${number(v,2)}`;item.append(val);$("modes").append(item);
    }
  }
  function rebuildCompare(){
    $("compareBody").replaceChildren();
    const metrics=Object.entries(bundle.results.cycles??{}).map(([key,s])=>[all[key]?.label??catalog[key]??key,s]);
    for(const [key,s] of Object.entries(all))if(key.startsWith("new"))metrics.push([s.label,s.summary]);
    for(const [label,s] of metrics){
      const row=document.createElement("tr");
      for(const value of [label,s.status,number(s.duration_s,2),number(s.contour_rms_mm,3),
        number(s.roundness_rms_pv_mm,3),number(s.work_j_cm3,3),number(s.rpm_error_rms,2)]){
        const cell=document.createElement("td");cell.textContent=value;row.append(cell);
      }
      $("compareBody").append(row);
    }
  }
  function paintTopology(frame,row){
    const svg=$("topologyGraph");
    const px=[[76,102],[417,102],[174,50],[335,155],[72,28],[435,185],[250,102]];
    const esc=value=>String(value).replace(/[&<>"']/g,c=>({"&":"&amp;","<":"&lt;",">":"&gt;",'"':"&quot;","'":"&apos;"})[c]);
    const edges=meta.pairs.map(([a,b],k)=>{
      const [x,y]=px[a],[u,v]=px[b],load=frame.braces[k];
      const weight=Math.min(5,1.05+Math.abs(load)/26);
      return `<line x1="${x}" y1="${y}" x2="${u}" y2="${v}" stroke="${load<0?"#e9a167":"#74d8c4"}" stroke-width="${weight}" stroke-opacity=".62"><title>${esc(meta.stations[a])} ↔ ${esc(meta.stations[b])} · ${number(load,2)} N</title></line>`;
    });
    const nodes=meta.stations.map((name,k)=>{
      const [x,y]=px[k],active=frame.latch[k]>.5;
      return `<circle cx="${x}" cy="${y}" r="8" fill="${active?"#76dec8":"#25373c"}" stroke="#7da3a0"/><text x="${x}" y="${y-13}" fill="#aabfbe" text-anchor="middle" font-size="11" font-family="system-ui">${esc(name)}</text>`;
    });
    svg.innerHTML=edges.join("")+nodes.join("");
    const channels=[["Absolute motor work","energy_j"],["Work at cutting interface","cut_work_j"],["Passive dissipation","dissipation_j"],["Outgoing chip energy","chip_energy_j"],["Fixture ramp work","latch_work_j"]];
    const max=Math.max(1,...channels.map(([,key])=>Math.abs(row[field[key]])));
    const panel=$("energyFlows");
    panel.innerHTML=channels.map(([label,key],i)=>{
      const val=row[field[key]],color=i===0?palette[0]:palette[i%palette.length];
      return `<div class="loadline"><span>${label}</span><div class="track"><i style="width:${100*Math.abs(val)/max}%;background:${color}"></i></div><small>${number(val,1)}</small></div>`;
    }).join("");
  }
  function massCenter(q,raw,stock){
    const m=6*meta.stations.length,da=tau/stock.angle.length;
    const rock=mm(rotateAxis(q[m+3],2),rotateAxis(q[m+4],1)),spin=mm(rock,rotateAxis(q[m+5],0));
    let mass=0,axial=0,flex1=0,flex2=0,yp=0,zp=0;
    for(let i=0;i<stock.x.length;i++){
      let area=0;
      const phi=Math.PI*(stock.x[i]/meta.length+.5);
      for(let j=0;j<stock.angle.length;j++){
        const radius=raw[i*stock.angle.length+j],a=stock.angle[j];
        area+=radius*radius*da/2;
        const sector=2*Math.sin(da/2)*radius**3/3;
        yp+=sector*Math.cos(a);zp+=sector*Math.sin(a);
      }
      mass+=area;axial+=area*stock.x[i];flex1+=area*Math.sin(phi);flex2+=area*Math.sin(2*phi);
    }
    const shift=mv(rock,[axial,q[m+6]*flex1+q[m+8]*flex2,q[m+7]*flex1+q[m+9]*flex2]);
    return V.add(q.slice(m,m+3),V.scale(V.add(shift,mv(spin,[0,yp,zp])),1/mass));
  }
  function displayData(frame){
    const row=series.telemetry[frame.index],t=frame.time,idx=frame.index,get=k=>row[field[k]];
    const phase=meta.stages[frame.stage];
    const held=get("pause")>.02;
    statusText($("phaseMode"),held?"Recovering":phase);
    statusText($("rpm"),number(get("rpm"),0));
    const diff=get("rpm")-get("goal_rpm");
    statusText($("deltaRPM"),`${diff>=0?"+":""}${number(diff,1)} RPM`);
    statusText($("relative"),`${number(get("relative_mm"),2)} mm`);
    statusText($("removed"),`${number(get("removed_cm3"),0)} cm³`);
    statusText($("cutLoad"),`${number(get("front_n")+get("rear_n"),0)} N`);
    statusText($("power"),`${number(get("power_w"),0)} W`);
    statusText($("margin"),`${number(100*get("load_margin"),0)}% margin`);
    statusText($("scenePhase"),held?"Recovery hold":phase);
    statusText($("sceneStock"),`Stock · ${number(meta.length*1000,0)} mm · ${series.settings.architecture}`);
    statusText($("clock"),`${number(t,2)} / ${number(series.end,2)} s`);
    $("seek").value=String(Math.round(1000*t/Math.max(.01,series.end)));
    $$("#process button").forEach(button=>{
      const selected=button.dataset.stage===phase&&Number(button.dataset.time)<=t+.02;
      button.classList.toggle("active",selected);button.classList.toggle("done",Number(button.dataset.time)<t&&!selected);
      button.setAttribute("aria-current",selected?"step":"false");
    });
    for(let i=0;i<loads.length;i++){
      const {row,label,bar,text}=loads[i], effort=frame.effort.slice(i*6,(i+1)*6);
      const use=Math.max(...effort.map((force,k)=>Math.abs(force)/Math.max(1e-10,meta.torque[i*6+k])));
      const failed=frame.active[i].some((a,k)=>!a&&meta.torque[i*6+k]>0&&(series.settings.architecture!=="rigid"||k>1));
      row.classList.toggle("fault",failed);bar.style.width=`${Math.min(100,100*use)}%`;
      statusText(text,failed?"TRIP":`${number(100*use,0)}%`);
      label.title=effort.map((value,k)=>`${number(value,2)} ${k===4?"N":"N·m"}`).join(" · ");
      row.title=`${meta.stations[i]} · ${frame.latch[i]>.5?"latched":"free"}`;
    }
    const sparkRows=series.telemetry.slice(Math.max(0,idx-80),idx+1).map(a=>[a[0],a[field.rpm]]);
    plot($("spark"),[{points:sparkRows}],{spark:true});
    if(tab==="signals") for(const c of charts){
      const curve=c.fields.map((name,i)=>({points:series.telemetry.map(row=>{
        const off=name==="axis_offset_mm"&&(row[field.stage]<3||row[field.stage]>12);
        return [row[0],off?NaN:row[field[name]]];
      }),
        dash:name==="goal_rpm"?[5,4]:[],color:palette[i]}));
      plot(c.canvas,curve,{cursor:frame.time,xMin:0,xMax:series.end,xFormat:v=>number(v,0)+"s"});
    } else if(tab==="profile") paintProfile();
    else if(tab==="stability")paintStability();
    else if(tab==="topology")paintTopology(frame,row);
    timeState.ui=idx;
  }
  function render(){
    if(!series||!timeState.modified)return;
    latest=interpolatedFrame(timeState.value);
    const grid=series.stock,na=grid.angle.length;
    radii=shapeAt(latest.index);
    if(options.forces)latest.com=massCenter(latest.q,radii,grid);
    const decimated=new Float32Array(series.indexX.length*na);
    series.indexX.forEach((i,j)=>decimated.set(radii.subarray(i*na,(i+1)*na),j*na));
    if(scene)scene.draw(latest,decimated,series,options);
    if(options.split&&mini)mini.draw(latest,decimated,series,{...options,camera:"axis",split:false,paths:false});
    if(latest.index!==timeState.ui||timeState.pause)displayData(latest);
    else statusText($("clock"),`${number(timeState.value,2)} / ${number(series.end,2)} s`);
    timeState.modified=false;
  }

  function animate(now){
    const elapsed=timeState.last?Math.min(.062,(now-timeState.last)/1000):0;timeState.last=now;
    if(!timeState.pause){
      timeState.value=Math.min(series.end,timeState.value+elapsed*Number($("speed").value));
      if(timeState.value>=series.end){timeState.pause=true;statusText($("play"),"▶︎");$("play").setAttribute("aria-label","Play");}
      timeState.modified=true;
    }
    render();requestAnimationFrame(animate);
  }

  selects.addEventListener("change",async()=>{
    const key=selects.value;
    try{
      await loadTrack(key);
      if(key===selects.value)select(key,true);
    }catch(error){statusText($("caseInfo"),error.message);}
  });
  $("play").addEventListener("click",togglePlay);
  $("restart").addEventListener("click",()=>seek(0));
  $("seek").addEventListener("input",()=>seek(series.end*Number($("seek").value)/1000));
  $("sectionIndex").addEventListener("input",paintProfile);
  for(const b of $$("[data-camera]"))b.addEventListener("click",()=>{
    options.camera=b.dataset.camera;statusText($("viewName"),viewLabels[options.camera]);
    $$("[data-camera]").forEach(el=>el.setAttribute("aria-pressed",String(el===b)));
    timeState.modified=true;render();
  });
  for(const b of $$("[data-layer]"))b.addEventListener("click",()=>{
    const layer=b.dataset.layer;options[layer]=!options[layer];
    if(layer==="split"){
      $("secondary").hidden=!options.split;
      if(options.split&&!mini){try{mini=new LatheScene($("secondary"),meta);}catch(error){$("secondary").hidden=true;options.split=false;}}
    }
    b.setAttribute("aria-pressed",String(options[layer]));timeState.modified=true;render();
  });
  for(const b of $$("[data-tab]"))b.addEventListener("click",()=>{
    tab=b.dataset.tab;$$("[data-tab]").forEach(el=>{el.setAttribute("aria-selected",String(el===b));$(el.dataset.tab).hidden=el!==b;});
    timeState.ui=-1;timeState.modified=true;render();
  });
  const canvas=$("scene");
  let pointer=null;
  canvas.addEventListener("pointerdown",e=>{if(scene){pointer=[e.clientX,e.clientY];canvas.setPointerCapture(e.pointerId);}});
  canvas.addEventListener("pointermove",e=>{
    if(!pointer)return;
    scene.yaw-=.009*(e.clientX-pointer[0]);scene.pitch=Math.max(-.04,Math.min(1.35,scene.pitch+.008*(e.clientY-pointer[1])));
    pointer=[e.clientX,e.clientY];
    if(options.camera!=="system") document.querySelector('[data-camera="system"]').click();
    timeState.modified=true;
  });
  canvas.addEventListener("lostpointercapture",()=>pointer=null);
  canvas.addEventListener("wheel",e=>{
    if(!scene)return;e.preventDefault();scene.radius=Math.min(5.3,Math.max(1.45,scene.radius*Math.exp(e.deltaY*.001)));
    timeState.modified=true;
  },{passive:false});
  canvas.addEventListener("keydown",e=>{
    if(!scene||!["ArrowUp","ArrowDown","ArrowLeft","ArrowRight"].includes(e.key))return;
    e.preventDefault();
    scene.yaw+=(e.key==="ArrowLeft"?.11:e.key==="ArrowRight"?-.11:0);
    scene.pitch=Math.max(-.04,Math.min(1.35,scene.pitch+(e.key==="ArrowUp"?.09:e.key==="ArrowDown"?-.09:0)));
    timeState.modified=true;
  });
  new ResizeObserver(()=>{timeState.modified=true;timeState.ui=-1;}).observe($("canvasWrap"));
  function download(name,type,data){
    const url=URL.createObjectURL(new Blob([data],{type})),a=document.createElement("a");
    a.href=url;a.download=name;a.click();setTimeout(()=>URL.revokeObjectURL(url),1000);
  }
  $("exportCsv").addEventListener("click",()=>download("pendulum-lathe-telemetry.csv","text/csv",
    [meta.fields.join(","),...series.telemetry.map(row=>row.join(","))].join("\n")));
  $("exportRun").addEventListener("click",()=>{
    const {snapshots,positions,indexX,visual_x,visual_angles,end,decoded,...raw}=series;
    download("pendulum-lathe-run.json","application/json",JSON.stringify({schema:meta,run:raw}));
  });
  const form=$("setupForm");
  let fitted={};
  async function request(action){
    const fields=Object.fromEntries(new FormData(form));
    fields.twin=form.elements.twin.checked;fields.steady=form.elements.steady.checked;
    Object.assign(fields,fitted);
    const controls=[...form.querySelectorAll("button")];controls.forEach(b=>b.disabled=true);
    statusText($("setupStatus"),action==="optimize"?"Evaluating sampled dynamics and searching structure parameters…":"Integrating the machining cycle…");
    try {
      const response=await fetch(`/api/${action}`,{method:"POST",headers:{"Content-Type":"application/json"},body:JSON.stringify(fields)});
      if(!response.ok) throw new Error("Start the local lab server with python server.py to run new computations. If it is already running, check its output.");
      const result=await response.json();
      if(action==="optimize"){
        fitted={split:result.split,impedance:result.impedance};form.elements.brace.value=number(result.brace,2);
        statusText($("setupStatus"),`Search objective ${number(result.baseline_score,2)} → ${number(result.score,2)}. Fitted settings loaded.`);
      } else {
        const key=`new${++newIndex}`;result.label=`Simulation ${newIndex} · ${result.settings.architecture}`;
        all[key]=result;addCase(key,result);select(key,true);
        statusText($("engineState"),"Local computation");
        statusText($("setupStatus"),result.summary.status);
      }
    } catch(error){statusText($("setupStatus"),error.message);}
    finally{controls.forEach(b=>b.disabled=false);}
  }
  form.addEventListener("submit",e=>{e.preventDefault();request("run");});
  $("optimize").addEventListener("click",()=>request("optimize"));
  select(Object.keys(all)[0],true);requestAnimationFrame(animate);
}

start().catch(error=>{
  $("sceneError").hidden=false;statusText($("sceneError"),`Replay could not be loaded. ${error.message}`);
});
