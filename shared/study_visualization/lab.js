/* Numerical trajectory viewer with an orbit camera and reproducible Python reruns. */
(async () => {
  "use strict";
  const $ = (id) => document.getElementById(id);
  const {meta, paths} = window.STUDY_INDEX;
  const cached = new Map();
  async function loadCase(name) {
    if (cached.has(name)) return cached.get(name);
    const path = paths[name];
    await new Promise((resolve, reject) => {
      const script = document.createElement("script");
      script.src = path;
      script.onload = () => { script.remove(); resolve(); };
      script.onerror = () => { script.remove(); reject(new Error("Replay file unavailable.")); };
      document.head.append(script);
    });
    const bytes = Uint8Array.from(atob(window.STUDY_PACKETS[path]), (byte) => byte.charCodeAt(0));
    delete window.STUDY_PACKETS[path];
    const stream = new Blob([bytes]).stream().pipeThrough(new DecompressionStream("gzip"));
    const output = await new Response(stream).json();
    cached.set(name, output);
    return output;
  }
  const scene = $("scene"), graph = $("plot");
  const palette = ["#44ddcd","#ffbd77","#9daaff","#e592bf","#7bcafa","#a7dc83"];
  const names = Object.keys(paths);
  let data, time = 0, speed = 1, last = 0;
  let paused = matchMedia("(prefers-reduced-motion: reduce)").matches;
  let [yaw, pitch] = meta.camera;
  let zoom = 1, bounds, dirty = true, moving = null;
  const form = $("scenario");
  const metric = $("metric");
  $("title").textContent = meta.title;
  document.title = meta.title;
  for (const name of names) form.add(new Option(name, name));
  for (const [i, label] of meta.metrics.entries()) metric.add(new Option(label, i));
  form.value = meta.preview || names[0];
  try { data = await loadCase(form.value); }
  catch (error) { $("status").textContent = error.message; return; }

  function setData(value) {
    data = value;
    time = data.frames[0][0];
    const low = [Infinity, Infinity, Infinity], high = [-Infinity, -Infinity, -Infinity];
    data.frames.forEach((f) => f[1].forEach((p) => p.forEach((v,i) => {
      low[i] = Math.min(low[i], v);
      high[i] = Math.max(high[i], v);
    })));
    bounds = {mid: low.map((x,i) => (x+high[i])/2),
      span: Math.max(.2, ...high.map((x,i) => x-low[i]))};
    const list = $("values");
    list.replaceChildren();
    for (const [key, value] of Object.entries(data.metrics)) {
      if (!["number", "boolean"].includes(typeof value)) continue;
      const line = document.createElement("div");
      line.className = "metric";
      const label = document.createElement("span"), out = document.createElement("output");
      label.textContent = key.replaceAll("_", " ");
      out.textContent = typeof value === "number" ? Number(value.toPrecision(4)) : (value ? "Yes" : "No");
      line.append(label, out);
      list.append(line);
    }
    dirty = true;
  }

  function canvas(element) {
    const width = element.clientWidth, height = element.clientHeight;
    const ratio = Math.min(devicePixelRatio || 1, 2);
    if (element.width !== Math.round(ratio*width) || element.height !== Math.round(ratio*height)) {
      element.width = Math.round(ratio*width);
      element.height = Math.round(ratio*height);
    }
    const ctx = element.getContext("2d");
    ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
    return [ctx, width, height];
  }

  function line(ctx, p, q, color, width=1) {
    ctx.beginPath(); ctx.moveTo(p[0],p[1]); ctx.lineTo(q[0],q[1]);
    ctx.strokeStyle=color; ctx.lineWidth=width; ctx.stroke();
  }

  function plot(frame) {
    const [ctx,w,h] = canvas(graph);
    ctx.clearRect(0,0,w,h);
    const left = 61, right = w-15, top = 15, bottom = h-27, index=Number(metric.value);
    const values = data.frames.map((r) => r[2][index]);
    let lo = Math.min(...values), hi = Math.max(...values);
    if (hi-lo < 1e-10) { lo -= .5; hi += .5; }
    const chartX = (t) => left + (right-left)*(t-data.frames[0][0])
                                          /(data.frames.at(-1)[0]-data.frames[0][0]);
    const chartY = (v) => bottom - (bottom-top)*(v-lo)/(hi-lo);
    ctx.font="11px system-ui";
    ctx.fillStyle="#acc0d1";
    ctx.textAlign="right";
    for (let i=0;i<=4;i++) {
      const y=top+(bottom-top)*i/4;
      line(ctx,[left,y],[right,y],"#294052");
      ctx.fillText((hi-(hi-lo)*i/4).toPrecision(3),left-7,y+4);
    }
    ctx.strokeStyle=palette[index]; ctx.lineWidth=2; ctx.beginPath();
    data.frames.forEach((f,i) => {
      const p=[chartX(f[0]),chartY(values[i])];
      if (i===0) ctx.moveTo(...p); else ctx.lineTo(...p);
    });
    ctx.stroke();
    line(ctx,[chartX(frame[0]),top],[chartX(frame[0]),bottom],"#e8f4ff");
    ctx.fillText("Time (s)",right,bottom+19);
  }

  function pick(t) {
    const frames = data.frames;
    let lo = 0, hi = frames.length-1;
    while (lo+1<hi) {
      const mid=(lo+hi)>>1;
      if (frames[mid][0]<=t) lo=mid; else hi=mid;
    }
    const a=frames[lo], b=frames[hi];
    const mix=Math.max(0,Math.min(1,(t-a[0])/(b[0]-a[0])));
    const lerp=(u,v)=>u+mix*(v-u);
    const coordinates=a[1].map((p,i)=>p.map((x,j)=>lerp(x,b[1][i][j])));
    return [t,coordinates,a[2].map((x,i)=>lerp(x,b[2][i])),a[3]];
  }

  function draw() {
    const [ctx,w,h] = canvas(scene);
    const f = pick(time);
    const [t,points,stats,extras] = f;
    const ca = Math.cos(yaw), sa = Math.sin(yaw), ce = Math.cos(pitch), se = Math.sin(pitch);
    const scale = Math.min(w*.83,h*.80)*zoom/bounds.span;
    const project = (p) => {
      const [x,y,z] = p.map((v,i) => v-bounds.mid[i]);
      const a = sa*x+ca*y;
      return [w/2+scale*(ca*x-sa*y),h/2+scale*(se*a-ce*z),ce*a+se*z];
    };
    const background = ctx.createLinearGradient(0,0,0,h);
    background.addColorStop(0,"#172c3e");background.addColorStop(1,"#0b1723");
    ctx.fillStyle=background;ctx.fillRect(0,0,w,h);
    ctx.lineCap="round";
    const p = points.map(project);
    const rods = data.rod_count ?? meta.pairs ?? 0, particles = data.particle_count || 0;
    const cable = data.cable_segments || 0;
    const hasSurface = data.water_segments || data.surface_segments;
    if (!hasSurface) {
      const n=8, step=bounds.span/n;
      const x=bounds.mid[0], y=bounds.mid[1], extent=bounds.span*.67;
      for (let i=-n;i<=n;i++) {
        line(ctx,project([x+i*step,y-extent,0]),project([x+i*step,y+extent,0]),"#213a4e",.75);
        line(ctx,project([x-extent,y+i*step,0]),project([x+extent,y+i*step,0]),"#213a4e",.75);
      }
    }
    if ($("trace").checked) {
      ctx.globalAlpha=.44;
      const index = data.sphere ? 2 : Math.min(1,p.length-1);
      const full = data.frames.filter((r)=>r[0]<=t);
      for (let i=1;i<full.length;i++)
        line(ctx,project(full[i-1][1][index]),project(full[i][1][index]),"#89d7ec",1.5);
      ctx.globalAlpha=1;
    }
    const underlay=data.sphere ? 7 : 2*rods+particles;
    if (particles && extras) {
      const pExtra=extras.map(project);
      for (let i=0;i+1<pExtra.length;i+=2) line(ctx,pExtra[i],pExtra[i+1],"#667d8e",.9);
    } else {
      for (let i=underlay;i+1<p.length;i+=2) line(ctx,p[i],p[i+1],data.water_segments?"#39788e":"#365b72",1);
    }
    if (data.sphere) {
      const center=p[0], radius=.235*scale;
      const gradient=ctx.createRadialGradient(center[0]-radius*.32,center[1]-radius*.4,1,
                                              center[0],center[1],radius);
      gradient.addColorStop(0,"#9bbdcc");gradient.addColorStop(.48,"#507689");gradient.addColorStop(1,"#24384f");
      ctx.fillStyle=gradient;ctx.beginPath();ctx.arc(center[0],center[1],radius,0,2*Math.PI);ctx.fill();
      for (let k=0;k<3;k++) {
        const color=palette[k], a=points[4+k].map((v,i)=>(v-points[0][i])/.235);
        const b=points[4+(k+1)%3].map((v,i)=>(v-points[0][i])/.235);
        let last=null;
        for (let i=0;i<=54;i++){
          const angle=i*2*Math.PI/54;
          const q=project(points[0].map((v,j)=>v+.236*(a[j]*Math.cos(angle)+b[j]*Math.sin(angle))));
          if(last&&q[2]>=center[2]&&last[2]>=center[2]) line(ctx,last,q,color,1.15);
          last=q;
        }
      }
    }
    const parts = Array.from({length:rods},(_,i)=>({i,depth:(p[2*i][2]+p[2*i+1][2])/2}));
    parts.sort((a,b)=>a.depth-b.depth);
    for (const {i} of parts) {
      const a=p[2*i], b=p[2*i+1];
      const primary = data.motor_indices ? data.motor_indices.includes(i) : true;
      const ratio = cable && i<cable && extras ? Math.max(0, Math.min(1,(extras[i]-25)/110)) : 0;
      const color = cable && i<cable ? "hsl("+(180-145*ratio)+" 70% 64%)"
                                    : (primary ? palette[i%palette.length] : "#6d93aa");
      const width=cable&&i<cable?2.6:((rods>25)?2.7:5);
      line(ctx,a,b,"#0c1721",width+2);
      line(ctx,a,b,color,width);
      if(!cable || i>=cable) {
        ctx.fillStyle=color;ctx.beginPath();ctx.arc(b[0],b[1],Math.max(2.3,width*.62),0,2*Math.PI);ctx.fill();
      }
    }
    for (let i=0;i<particles;i++) {
      const point=p[2*rods+i];
      ctx.fillStyle=palette[i%palette.length];ctx.beginPath();
      ctx.arc(point[0],point[1],Math.max(2,scale*.022),0,2*Math.PI);ctx.fill();
    }
    if(particles) {
      const point=p[2*rods+particles];
      line(ctx,[point[0]-5,point[1]],[point[0]+5,point[1]],"#fff",1.8);
      line(ctx,[point[0],point[1]-5],[point[0],point[1]+5],"#fff",1.8);
    }
    ctx.fillStyle="#b8cdda";ctx.font="13px system-ui";ctx.textAlign="left";
    ctx.fillText(meta.metrics[1]+"  "+Number(stats[1].toPrecision(4)),16,24);
    $("current").textContent=t.toFixed(2)+" s";
    $("timeline").value=(t-data.frames[0][0])/(data.frames.at(-1)[0]-data.frames[0][0])*1000;
    plot(f);
  }

  function animate(now) {
    if (!paused && last) {
      const first=data.frames[0][0], span=data.frames.at(-1)[0]-first;
      time=first+(time-first+Math.min(.065,(now-last)/1000)*speed)%span;
      dirty=true;
    }
    if (dirty) { draw();dirty=false; }
    last=now;
    requestAnimationFrame(animate);
  }

  $("toggle").textContent=paused?"Play":"Pause";
  $("toggle").onclick=()=>{paused=!paused;$("toggle").textContent=paused?"Play":"Pause";};
  $("timeline").oninput=(e)=>{
    time=data.frames[0][0]+Number(e.target.value)/1000*(data.frames.at(-1)[0]-data.frames[0][0]);dirty=true;
  };
  form.onchange=async()=>{
    const selected = form.value;
    try {
      const value = await loadCase(selected);
      if (form.value === selected) {
        setData(value);
        $("status").textContent="Loaded computed replay.";
      }
    } catch (error) { $("status").textContent=error.message; }
  };
  metric.onchange=()=>{dirty=true;};
  $("speed").onchange=(e)=>{speed=Number(e.target.value);};
  $("trace").onchange=()=>{dirty=true;};
  $("disturbance").oninput=()=>{
    $("disturbance-value").textContent=Number($("disturbance").value).toFixed(2);
  };
  $("reset").onclick=()=>{[yaw,pitch]=meta.camera;zoom=1;dirty=true;};
  scene.addEventListener("pointerdown",(e)=>{
    moving=[e.clientX,e.clientY];scene.setPointerCapture(e.pointerId);
  });
  scene.addEventListener("pointermove",(e)=>{
    if (!moving) return;
    yaw+=(e.clientX-moving[0])*.009;
    pitch=Math.max(-1.45,Math.min(1.45,pitch+(e.clientY-moving[1])*.009));
    moving=[e.clientX,e.clientY];dirty=true;
  });
  for (const event of ["pointerup","pointercancel"]) scene.addEventListener(event,()=>{moving=null;});
  scene.addEventListener("wheel",(e)=>{e.preventDefault();
    zoom=Math.min(4,Math.max(.45,zoom*Math.exp(-.001*e.deltaY)));dirty=true;
  },{passive:false});
  scene.addEventListener("keydown",(e)=>{
    if (!["ArrowLeft","ArrowRight","ArrowUp","ArrowDown","+","-"].includes(e.key)) return;
    e.preventDefault();
    if(e.key==="ArrowLeft") yaw-=.12;
    if(e.key==="ArrowRight") yaw+=.12;
    if(e.key==="ArrowUp") pitch=Math.min(1.45,pitch+.1);
    if(e.key==="ArrowDown") pitch=Math.max(-1.45,pitch-.1);
    if(e.key==="+") zoom=Math.min(4,1.13*zoom);
    if(e.key==="-") zoom=Math.max(.45,zoom/1.13);
    dirty=true;
  });
  $("run").onclick=async()=>{
    const run=$("run"), status=$("status");
    const query=new URLSearchParams({scenario:form.value,disturbance:$("disturbance").value,
                                    resolution:$("resolution").value});
    run.disabled=true;form.disabled=true;
    status.textContent="Integrating the model on the local server…";
    try{
      const response=await fetch("/api/simulate?"+query);
      if (!response.headers.get("Content-Type")?.includes("application/json"))
        throw new Error("Start the local Python server to recompute trajectories.");
      const value=await response.json();
      if (!response.ok) throw new Error(value.error || "Integration failed.");
      setData(value);
      status.textContent="Integration complete.";
    }catch(error){status.textContent=error.message;}
    finally{run.disabled=false;form.disabled=false;}
  };
  new ResizeObserver(()=>{dirty=true;}).observe(scene);
  setData(data);
  requestAnimationFrame(animate);
})();
