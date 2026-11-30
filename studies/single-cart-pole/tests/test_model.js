"use strict";
const model = require("../model.js");
function verify(model){
 const checks=[];function check(name,ok){if(!ok)throw Error(name);checks.push(name);}
 const p=model.parameters({b:0,d:0});
 let z=[0,.2,.8,1.2],e=model.energy(z,p),max=0;
 for(let i=0;i<4000;i++){z=model.step(z,0,.0025,p);max=Math.max(max,Math.abs(model.energy(z,p)-e));}
 check("Conservative energy drift < 1e-7 J",max<1e-7);
 for(let i=0;i<=100;i++){let c=p.m*p.l*Math.cos(i*Math.PI/50);check("Positive mass determinant at angle sample "+i,(p.M+p.m)*p.J-c*c>0);}
 const equilibria=[0,Math.PI].map(t=>model.dynamics([0,0,t,0],0,p));
 check("Both equilibria",equilibria.every(z=>z.every(v=>Math.abs(v)<1e-12)));
 const scenarios=[
 ["Swing-up",{}],
 ["Balance",{initial:[0,0,.16,0]}],
 ["Impulse recovery",{disturbance:{time:6,impulse:.35}}],
 ["Reflected perturbation",{initial:[0,0,Math.PI+.05,0]}],
 ["Step refinement",{dt:.0025}]
 ];
 const results=[];
 for(const [name,opts] of scenarios){
   const r=model.simulate(opts);check(name+" settles",r.success);check(name+" force limit",r.peakForce<=r.p.forceLimit);check(name+" sampled rail limit",r.peakX<=r.p.rail);
   results.push({name,firstBalance:r.firstBalance,settledAt:r.settledAt,peakX:r.peakX,peakForce:r.peakForce});
 }
 check("Step refinement capture time",Math.abs(results[0].firstBalance-results[4].firstBalance)<.05);
 check("Step refinement peak travel",Math.abs(results[0].peakX-results[4].peakX)<.03);
 check("Rail violation is reported",model.simulate({initial:[2.5,0,0,0]}).failure==="Rail limit exceeded");
 check("Invalid physical parameters rejected",(()=>{try{model.parameters({M:0});return false;}catch{return true;}})());
 return {checks:checks.length,energyDrift:max,results};
}
console.log(JSON.stringify(verify(model), null, 2));
