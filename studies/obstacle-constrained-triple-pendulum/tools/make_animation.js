"use strict";
// Generate the showcase from the stored optimized position/velocity knots.
const fs = require("node:fs");
const path = require("node:path");
const { execFileSync } = require("node:child_process");
const root = path.resolve(__dirname, "..");
const metadata = execFileSync(process.env.PYTHON || "python3", ["-c", "import json; from dataclasses import asdict; from triple_pendulum.geometry import SCENES; print(json.dumps([dict(key=k, **asdict(SCENES[k])) for k in ('slalom','gates','keyhole')]))"], { cwd: root, encoding: "utf8" });
const data = JSON.parse(metadata).map(scene => ({...scene, seed: JSON.parse(fs.readFileSync(path.join(root, "seeds", scene.key + ".json"), "utf8"))}));
function render(data){
 const scale=136,cy=230,centers=[165,480,795],lengths=[.36,.30,.24],radius=.012,colors=["#7ee5c3","#afa6ff","#f9c782"],n=220,cycle=4.4,hold=.24;
 const fmt=x=>Number(x.toFixed(5)).toString();
 function sample(seed,t){
  const time=seed.time,z=seed.state;
  if(t<=time[0])return z[0].slice(0,3);
  if(t>=time.at(-1))return z.at(-1).slice(0,3);
  let i=0;while(time[i+1]<t)i++;
  const h=time[i+1]-time[i],s=(t-time[i])/h,a=z[i],b=z[i+1];
  return a.slice(0,3).map((v,j)=>(2*s**3-3*s*s+1)*v+(s**3-2*s*s+s)*h*a[j+3]+(-2*s**3+3*s*s)*b[j]+(s**3-s*s)*h*b[j+3]);
 }
 const keytimes=Array.from({length:n+1},(_,i)=>fmt(i/n)).join(";");
 const out=['<svg xmlns="http://www.w3.org/2000/svg" width="960" height="424" viewBox="0 0 960 424" role="img" aria-labelledby="title desc">','<title id="title">Obstacle-constrained triple pendulum</title>','<desc id="desc">Three synchronized animations of the optimized reference trajectories, interpolated from stored position and velocity knots. Only the base joint is actuated.</desc>','<rect width="960" height="424" rx="14" fill="#10191d"/>','<g font-family="system-ui, sans-serif">','<text x="24" y="32" fill="#e7f3ef" font-size="20" font-weight="650">Obstacle-constrained triple pendulum</text>','<text x="24" y="52" fill="#a7bdbe" font-size="12">Single base motor · three optimized swing-up references · synchronized real-time playback</text>'];
 for(let j=0;j<data.length;j++){
  const s=data[j],cx=centers[j],T=s.seed.time.at(-1),x=v=>fmt(cx+scale*v),y=v=>fmt(cy-scale*v);
  const [[left,right],[bottom,top]]=s.walls;
  const frames=Array.from({length:n+1},(_,i)=>sample(s.seed,Math.min(T,Math.max(0,cycle*i/n-hold))));
  out.push(`<rect x="${cx-149}" y="64" width="298" height="333" rx="9" fill="#162329" stroke="#2e4147"/>`,`<text x="${cx}" y="84" text-anchor="middle" fill="#e7f3ef" font-size="13" font-weight="600">${s.name}</text>`,`<rect x="${x(left)}" y="${y(top)}" width="${fmt(scale*(right-left))}" height="${fmt(scale*(top-bottom))}" fill="#1b2a30" stroke="#6a8187"/>`,`<path d="M${x(left)} ${cy}H${x(right)} M${cx} ${y(top)}V${y(bottom)}" stroke="#53666a" stroke-width=".8" stroke-dasharray="3 4" opacity=".7"/>`,`<path d="M${cx} ${cy}V${y(.9)}" stroke="#9daeb1" stroke-dasharray="3 4" opacity=".8"/>`);
  for(const [px,py,r] of s.disks)out.push(`<circle cx="${x(px)}" cy="${y(py)}" r="${fmt(scale*r)}" fill="#6a4437" stroke="#e6a478" stroke-width="1.4"/>`);
  out.push(`<g transform="translate(${cx} ${cy})">`);
  for(let k=0;k<3;k++){
   const len=fmt(lengths[k]*scale),values=frames.map(q=>fmt(-q[k]*180/Math.PI)).join(";");
   out.push(`<g transform="rotate(${fmt(-frames[0][k]*180/Math.PI)})">`,`<animateTransform attributeName="transform" type="rotate" values="${values}" keyTimes="${keytimes}" dur="${cycle}s" repeatCount="indefinite" calcMode="linear"/>`,`<line x1="0" y1="0" x2="0" y2="${len}" stroke="${colors[k]}" stroke-width="${fmt(2*radius*scale)}" stroke-linecap="round"/>`,`<circle cx="0" cy="${len}" r="3.5" fill="#142127" stroke="#e7f3ef" stroke-width="1.1"/>`);
   if(k<2)out.push(`<g transform="translate(0 ${len})">`);
  }
  out.push("</g></g></g></g></g>",'<circle r="6.2" fill="#142127" stroke="#7ee5c3" stroke-width="2"/>',"</g>");
  const barWidths=Array.from({length:n+1},(_,i)=>fmt(256*Math.min(1,Math.max(0,(cycle*i/n-hold)/T)))).join(";");
  out.push(`<text x="${cx}" y="381" text-anchor="middle" fill="#a7bdbe" font-size="12">${T.toFixed(1)} s swing-up · ${s.disks.length} obstacles</text>`);
  out.push(`<rect x="${cx-128}" y="390" width="256" height="2.5" rx="1.2" fill="#22363d"/>`);
  out.push(`<rect x="${cx-128}" y="390" width="0" height="2.5" rx="1.2" fill="#7ee5c3"><animate attributeName="width" values="${barWidths}" keyTimes="${keytimes}" dur="${cycle}s" repeatCount="indefinite"/></rect>`);
 }
 out.push('<text x="24" y="414" fill="#9ab0b4" font-size="11">Reference knots interpolated with cubic Hermite polynomials. Upright dwell, then reset.</text>','</g>','</svg>');
 return out.join("\n")+"\n";
}
fs.writeFileSync(path.join(root, "animation.svg"), render(data));
