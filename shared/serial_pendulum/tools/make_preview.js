"use strict";
const fs = require("node:fs");

function makePreview(cases) {
  const order=cases[0].length.length;
  if(cases.length!==2 || cases[0].base!=="fixed" || cases[1].base!=="cart" ||
     cases.some(c=>c.length.length!==order || c.duration!==4 || c.t.length!==c.z.length))
    throw new Error("Expected matched fixed/cart four-second experiments");
  const duration=5.2, scale=77, colors=["#60a5fa","#34d399","#fbbf24"];
  const fmt=(x,d=5)=>String(+x.toFixed(d));
  // Shape-preserving cubic Hermite interpolation, expressed as SMIL Bezier splines.
  function channel(t,v,type) {
    const h=t.slice(1).map((x,i)=>x-t[i]);
    if(h.some(x=>x<=0) || t[0]!==0 || t.at(-1)!==4) throw new Error("Invalid sample times");
    const s=h.map((x,i)=>(v[i+1]-v[i])/x), m=Array(v.length).fill(0);
    for(let i=1;i<v.length-1;i++){
      if(s[i-1]*s[i]>0){
        const w1=2*h[i]+h[i-1],w2=h[i]+2*h[i-1];
        m[i]=(w1+w2)/(w1/s[i-1]+w2/s[i]);
      }
    }
    const clamp=x=>Math.max(0,Math.min(1,x));
    const splines=s.map((x,i)=>x===0?"0.33333 0.33333 0.66667 0.66667":
      `0.33333 ${fmt(clamp(m[i]/(3*x)))} 0.66667 ${fmt(clamp(1-m[i+1]/(3*x)))}`);
    splines.push("0.33333 0.33333 0.66667 0.66667");
    const values=[...v,v.at(-1)].map(x=>type==="translate"?`${fmt(x,4)} 0`:fmt(x,4)).join(";");
    return `<animateTransform attributeName="transform" type="${type}" values="${values}" keyTimes="${[...t.map(x=>fmt(x/duration,8)),"1"].join(";")}" keySplines="${splines.join(";")}" calcMode="spline" dur="${duration}s" repeatCount="indefinite"/>`;
  }
  function takeSamples(c) {
    // Keep the original sparse samples. Dense solver exports are sampled at 60 Hz.
    if(c.t.length<=241 && c.t.at(-1)===4)return {t:c.t,z:c.z};
    if(c.t[0]!==0 || c.t.at(-1)<4)throw new Error("Missing swing trajectory");
    let i=0;
    const t=Array.from({length:241},(_,j)=>j/60);
    const z=t.map(x=>{
      while(i+1<c.t.length-1 && c.t[i+1]<x)i++;
      const a=(x-c.t[i])/(c.t[i+1]-c.t[i]);
      return c.z[i].map((v,j)=>v+a*(c.z[i+1][j]-v));
    });
    return {t,z};
  }
  function chain(c,center){
    const {t,z}=takeSamples(c),cart=c.base==="cart",off=+cart;
    let out=`<g transform="translate(${center} 169)"><g>`;
    if(cart)out+=channel(t,z.map(q=>q[0]*scale),"translate")+`<rect x="-14" y="-7" width="28" height="14" rx="3" fill="#94a3b8"/>`;
    for(let j=0;j<order;j++){
      const l=fmt(c.length[j]*scale,4);
      const angles=z.map(q=>-(q[off+j]-(j?q[off+j-1]:0))*180/Math.PI);
      out+=`<g>${channel(t,angles,"rotate")}<line x1="0" y1="0" x2="0" y2="${l}" stroke="${colors[j]}" stroke-width="6" stroke-linecap="round"/><circle r="4" fill="#e5e7eb"/><g transform="translate(0 ${l})">`;
    }
    return out+`<circle r="3.5" fill="#e5e7eb"/>`+"</g></g>".repeat(order)+"</g></g>";
  }
  return `<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 800 320" role="img" aria-label="Synchronized interpolated ${order}-link swing-up"><rect width="800" height="320" rx="12" fill="#0b1220"/><g fill="#e5e7eb" font-family="system-ui,sans-serif"><text x="180" y="24" text-anchor="middle" font-size="17">Fixed base</text><text x="520" y="24" text-anchor="middle" font-size="17">Cart base</text><text x="400" y="306" text-anchor="middle" font-size="12" fill="#94a3b8">Interpolated trajectory samples · 4 s swing-up · common scale</text></g><path d="M40 169H760" stroke="#475569" stroke-dasharray="4 6"/><g><animate attributeName="opacity" values="0;1;1;0" keyTimes="0;0.025;0.966;1" dur="${duration}s" repeatCount="indefinite"/>${chain(cases[0],180)}${chain(cases[1],520)}</g></svg>\n`;
}

module.exports = { makePreview };
if (require.main === module) {
  const [, , input, output] = process.argv;
  if (!input || !output) throw new Error("Usage: node make_preview.js INPUT.json OUTPUT.svg");
  fs.writeFileSync(output, makePreview(JSON.parse(fs.readFileSync(input, "utf8"))));
}
