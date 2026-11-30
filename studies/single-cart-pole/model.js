"use strict";
function createModel(){
  const defaults={M:1,m:0.2,L:0.7,g:9.81,b:0.04,d:0.001,forceLimit:20,rail:2.4};
  const clamp=(x,a)=>Math.max(-a,Math.min(a,x));
  const wrap=x=>Math.atan2(Math.sin(x),Math.cos(x));
  function parameters(overrides={}){
    const p={...defaults,...overrides};
    for(const k of ["M","m","L","g","forceLimit","rail"])if(!Number.isFinite(p[k])||p[k]<=0)throw Error("Invalid "+k);
    for(const k of ["b","d"])if(!Number.isFinite(p[k])||p[k]<0)throw Error("Invalid "+k);
    p.l=p.L/2;p.J=p.m*p.L*p.L/3;return p;
  }
  function dynamics(z,F,p){
    const [x,v,t,w]=z,C=p.m*p.l*Math.cos(t),A=p.M+p.m;
    const r=F-p.b*v+p.m*p.l*Math.sin(t)*w*w,s=p.m*p.g*p.l*Math.sin(t)-p.d*w,D=A*p.J-C*C;
    return [v,(p.J*r-C*s)/D,w,(A*s-C*r)/D];
  }
  function step(z,F,dt,p){
    const a=dynamics(z,F,p),b=dynamics(z.map((v,i)=>v+dt*a[i]/2),F,p),c=dynamics(z.map((v,i)=>v+dt*b[i]/2),F,p),d=dynamics(z.map((v,i)=>v+dt*c[i]),F,p);
    return z.map((v,i)=>v+dt*(a[i]+2*b[i]+2*c[i]+d[i])/6);
  }
  function energy(z,p){
    const [,v,t,w]=z;
    return .5*(p.M+p.m)*v*v+p.m*p.l*Math.cos(t)*v*w+.5*p.J*w*w+p.m*p.g*p.l*Math.cos(t);
  }
  function gains(p){
    const c=p.m*p.g*p.l/p.J,d=p.m*p.l/p.J,h=p.d/p.J;
    const poles=[2,2.5,3,3.5];let a=[1];
    for(const pole of poles){const t=Array(a.length+1).fill(0);a.forEach((v,i)=>{t[i]+=v*pole;t[i+1]+=v});a=t;}
    const kx=a[0]/c,kv=(a[1]+kx*h)/c,kt=(a[2]+c+kv*h+kx)/d,kw=(a[3]-h+kv)/d;
    return [kx,kv,kt,kw];
  }
  function controller(p){
    const K=gains(p);let balance=false;
    return (z,t)=>{
      const [x,v,theta,w]=z,ang=wrap(theta);
      if(balance&&(Math.abs(ang)>.45||Math.abs(w)>3.5))balance=false;
      if(!balance&&Math.abs(ang)<.22&&Math.abs(w)<1.6&&Math.abs(x)<Math.min(1.5,p.rail*.8))balance=true;
      const E=.5*p.J*w*w+p.m*p.g*p.l*Math.cos(theta);
      let a=balance?K[0]*x+K[1]*v+K[2]*ang+K[3]*w:5*(E-p.m*p.g*p.l)*w*Math.cos(theta)-4*x-3*v;
      if(!balance&&t<.1&&Math.abs(w)<.3)a+=3;
      a=clamp(a,12);
      const dd=(p.m*p.g*p.l*Math.sin(theta)-p.d*w-p.m*p.l*Math.cos(theta)*a)/p.J;
      const F=clamp((p.M+p.m)*a+p.m*p.l*Math.cos(theta)*dd-p.m*p.l*Math.sin(theta)*w*w+p.b*v,p.forceLimit);
      return {F,mode:balance?"Balance":"Swing-up"};
    };
  }
  function simulate({initial=[0,0,Math.PI,0],duration=12,dt=.005,overrides={},disturbance=null}={}){
    if(!Array.isArray(initial)||initial.length!==4||initial.some(x=>!Number.isFinite(x)))throw Error("Invalid initial state");
    if(!Number.isFinite(duration)||duration<=0||duration>120||!Number.isFinite(dt)||dt<.0005||dt>.02)throw Error("Invalid time range");
    if(disturbance&&(!Number.isFinite(disturbance.time)||disturbance.time<0||!Number.isFinite(disturbance.impulse)))throw Error("Invalid disturbance");
    const p=parameters(overrides),control=controller(p),trace=[];let z=initial.slice(),firstBalance=null,peakX=0,peakForce=0,failure=null,kicked=false,settledAt=null,goodSince=null;
    const n=Math.ceil(duration/dt);
    for(let i=0;i<=n;i++){
      const t=Math.min(i*dt,duration);
      if(disturbance&&!kicked&&t+1e-10>=disturbance.time){
        // A horizontal impulse at the cart: M(q) Delta qdot = [impulse, 0].
        const C=p.m*p.l*Math.cos(z[2]),D=(p.M+p.m)*p.J-C*C;
        z[1]+=p.J*disturbance.impulse/D;z[3]-=C*disturbance.impulse/D;kicked=true;
      }
      if(z.some(v=>!Number.isFinite(v))){failure="Non-finite state";break;}
      const {F,mode}=control(z,t);
      peakX=Math.max(peakX,Math.abs(z[0]));peakForce=Math.max(peakForce,Math.abs(F));
      if(mode==="Balance"&&firstBalance===null)firstBalance=t;
      const good=Math.abs(z[0])<.02&&Math.abs(z[1])<.05&&Math.abs(wrap(z[2]))<.02&&Math.abs(z[3])<.05;
      if(good){if(goodSince===null)goodSince=t;if(t-goodSince>=1)settledAt=goodSince;}else{goodSince=null;settledAt=null;}
      trace.push({t,z:z.slice(),F,mode,E:energy(z,p)});
      if(Math.abs(z[0])>p.rail){failure="Rail limit exceeded";break;}
      if(i===n)break;
      z=step(z,F,Math.min(dt,duration-t),p);
    }
    return {p,trace,firstBalance,peakX,peakForce,settledAt,failure,success:!failure&&settledAt!==null};
  }
  return {parameters,dynamics,step,energy,gains,controller,simulate,wrap};
}
const CartPole = createModel();
if (typeof module !== "undefined" && module.exports) module.exports = CartPole;
else globalThis.CartPole = CartPole;
