"use strict";

const scale = (v, n) => v.map(x => x*n);
const add = (a, b) => a.map((x,i) => x+b[i]);
const sub = (a, b) => a.map((x,i) => x-b[i]);
const dot = (a, b) => a.reduce((sum,x,i) => sum+x*b[i], 0);
const cross = (a, b) => [a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0]];
const unit = a => scale(a, 1/Math.hypot(...a));

class Laboratory {
  constructor(config) {
    this.config = config;
    this.camera = {yaw:-1.20,pitch:.30,zoom:1,...config.camera};
    this.view = document.querySelector("#viewport");
    this.chart = document.querySelector("#plot");
    this.select = document.querySelector("#scenario");
    this.seek = document.querySelector("#seek");
    this.play = document.querySelector("#play");
    this.status = document.querySelector("#status");
    const form = document.querySelector("#settings");
    document.querySelector("h1").textContent = config.title;
    document.title = config.title;
    for (const scene of config.scenes) this.select.add(new Option(scene.label, scene.id));
    for (const field of config.fields) {
      const input = document.createElement("input");
      input.type = "number";
      input.name = field.id;
      for (const key of ["value","min","max","step"]) input[key] = field[key];
      const label = document.createElement("label");
      label.append(field.label, input);
      form.insertBefore(label, form.lastElementChild);
    }
    this.play.onclick = () => {
      this.playing = !this.playing;
      this.play.textContent = this.playing ? "Pause" : "Play";
    };
    this.seek.oninput = () => {
      this.time = this.data.t.at(-1)*(this.seek.value/1000);
      this.playing = false;
      this.play.textContent = "Play";
    };
    this.select.onchange = () => this.load(config.data[this.select.value]);
    form.onsubmit = async event => {
      event.preventDefault();
      const params = Object.fromEntries(new FormData(form));
      this.status.textContent = "Integrating dynamics…";
      try {
        const response = await fetch("/simulate?"+new URLSearchParams(params));
        if (!response.ok) throw new Error(await response.text());
        this.load(await response.json());
        this.status.textContent = "Simulation complete.";
      } catch (error) {
        this.status.textContent = location.protocol === "file:"
          ? "Start the local simulation server to integrate new parameters."
          : "Simulation unavailable. Use the local server URL.";
      }
    };
    let captured = false;
    this.view.onpointerdown = event => {
      captured = true;
      this.view.setPointerCapture(event.pointerId);
    };
    this.view.onlostpointercapture = () => { captured = false; };
    this.view.onpointermove = event => {
      if (!captured) return;
      this.camera.yaw -= event.movementX*.011;
      this.camera.pitch = Math.max(-1.48, Math.min(1.48, this.camera.pitch+event.movementY*.011));
    };
    this.view.addEventListener("wheel", event => {
      event.preventDefault();
      this.camera.zoom = Math.min(3., Math.max(.5, this.camera.zoom*Math.exp(-event.deltaY*.001)));
    }, {passive:false});
    this.load(config.data[this.select.value]);
    let previous = performance.now();
    const tick = now => {
      if (this.playing) this.time = (this.time+Math.min(.05,(now-previous)/1000)) % this.data.t.at(-1);
      previous = now;
      this.draw();
      requestAnimationFrame(tick);
    };
    requestAnimationFrame(tick);
  }

  load(data) {
    this.data = data;
    this.time = 0;
    this.playing = true;
    this.play.textContent = "Pause";
    const legend = document.querySelector("#legend");
    legend.replaceChildren();
    document.querySelector("#readings").replaceChildren();
    for (const trace of data.traces) {
      const swatch = document.createElement("span");
      swatch.className = "dot";
      swatch.style.background = trace.color;
      const entry = document.createElement("span");
      entry.append(swatch, trace.label);
      legend.append(entry);
    }
  }

  canvas(canvas) {
    const ratio = Math.min(2, devicePixelRatio);
    const {clientWidth:w,clientHeight:h} = canvas;
    if (canvas.width !== Math.round(w*ratio) || canvas.height !== Math.round(h*ratio)) {
      canvas.width = Math.round(w*ratio);
      canvas.height = Math.round(h*ratio);
    }
    const ctx = canvas.getContext("2d");
    ctx.setTransform(ratio,0,0,ratio,0,0);
    ctx.clearRect(0,0,w,h);
    return [ctx,w,h];
  }

  project(w, h) {
    const {yaw,pitch,zoom} = this.camera;
    const eye = [Math.cos(pitch)*Math.cos(yaw),Math.cos(pitch)*Math.sin(yaw),Math.sin(pitch)];
    const right = unit(cross([0,0,1],eye));
    const up = cross(eye,right);
    const origin = this.data.center;
    const radius = this.data.radius/zoom;
    const perspective = Math.min(w,h)*1.02;
    return p => {
      const d = sub(p,origin);
      const z = 2.5-dot(d,eye)/radius;
      return [w/2+perspective*dot(d,right)/radius/z,
              h/2-perspective*dot(d,up)/radius/z,z];
    };
  }

  draw() {
    const {t,frames,traces} = this.data;
    let lo = 0, hi = t.length-1;
    while (hi-lo>1) {
      const mid = (hi+lo)>>1;
      if (t[mid]<=this.time) lo=mid;
      else hi=mid;
    }
    const frac = (this.time-t[lo])/(t[hi]-t[lo]);
    const frame = frames[lo];
    const lerp = (a,b) => a+(b-a)*frac;
    const [ctx,w,h] = this.canvas(this.view);
    const project = this.project(w,h);
    const grid = this.data.radius*1.35;
    const z = this.data.floor;
    const center = this.data.center;
    const floorPoint = (x,y) => [x+center[0],y+center[1],z];
    const edge = (a,b,color,width) => {
      if (a[2] < .2 || b[2] < .2) return;
      ctx.beginPath();
      ctx.moveTo(...a.slice(0,2));
      ctx.lineTo(...b.slice(0,2));
      ctx.strokeStyle = color;
      ctx.lineWidth = width;
      ctx.lineCap = "round";
      ctx.stroke();
    };
    for (let j=-5;j<=5;j++) {
      const a = j*grid/5;
      edge(project(floorPoint(a,-grid)),project(floorPoint(a,grid)),"#234153",1);
      edge(project(floorPoint(-grid,a)),project(floorPoint(grid,a)),"#234153",1);
    }
    const points = frame.p.map((p,i) => project(p.map((v,j) => lerp(v,frames[hi].p[i][j]))));
    points.push(...(this.data.fixed ?? []).map(project));
    const lines = (frame.e ?? this.data.edges).map(([a,b,c,s,group]) => {
      const style = frame.style?.[group] ?? [c,s];
      return [points[a],points[b],...style,(points[a][2]+points[b][2])/2];
    });
    lines.sort((a,b) => b[4]-a[4]).forEach(([a,b,c,s]) => edge(a,b,c,s));
    for (const [i,color,r] of (frame.m ?? this.data.markers)) {
      const [x,y,d] = points[i];
      if (d < .2) continue;
      ctx.beginPath();
      ctx.arc(x,y,r,0,2*Math.PI);
      ctx.fillStyle = color;
      ctx.fill();
    }
    this.seek.value = Math.round(1000*this.time/t.at(-1));
    document.querySelector("output").value = this.time.toFixed(2)+" s";
    const readings = document.querySelector("#readings");
    if (!readings.children.length) {
      for (const {label} of traces) {
        const column = document.createElement("div");
        const key = document.createElement("span");
        key.textContent = label;
        column.append(key,document.createElement("strong"));
        readings.append(column);
      }
    }
    readings.querySelectorAll("strong").forEach((node,i) => {
      node.textContent = lerp(traces[i].values[lo],traces[i].values[hi]).toFixed(traces[i].digits??2);
    });
    const [chart,cw,ch] = this.canvas(this.chart);
    const bottom = ch-27, left = 22, right = cw-16, top = 10;
    chart.font = "11px system-ui";
    chart.fillStyle = "#aebdcb";
    for (let i=0;i<=4;i++) {
      const x=left+(right-left)*i/4;
      chart.fillText((t.at(-1)*i/4).toFixed(1)+" s",x-9,bottom+17);
      chart.beginPath();
      chart.moveTo(x,top);
      chart.lineTo(x,bottom);
      chart.strokeStyle="#2b4658";
      chart.stroke();
    }
    for (const trace of traces) {
      const max = Math.max(...trace.values), min = Math.min(...trace.values);
      chart.beginPath();
      trace.values.forEach((v,i) => {
        const x = left+(right-left)*t[i]/t.at(-1);
        const y = bottom-(bottom-top)*(.07+.86*(v-min)/Math.max(max-min,1e-9));
        if (i) chart.lineTo(x,y);
        else chart.moveTo(x,y);
      });
      chart.strokeStyle = trace.color;
      chart.lineWidth = 1.4;
      chart.stroke();
    }
    const cursor = left+(right-left)*this.time/t.at(-1);
    chart.beginPath();
    chart.moveTo(cursor,top);
    chart.lineTo(cursor,bottom);
    chart.strokeStyle = "#cbd9e5";
    chart.stroke();
  }
}
