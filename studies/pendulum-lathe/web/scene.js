"use strict";

const V = {
  add:(a,b)=>[a[0]+b[0],a[1]+b[1],a[2]+b[2]],
  sub:(a,b)=>[a[0]-b[0],a[1]-b[1],a[2]-b[2]],
  scale:(a,k)=>[a[0]*k,a[1]*k,a[2]*k],
  dot:(a,b)=>a[0]*b[0]+a[1]*b[1]+a[2]*b[2],
  cross:(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]],
  lerp:(a,b,k)=>[a[0]+k*(b[0]-a[0]),a[1]+k*(b[1]-a[1]),a[2]+k*(b[2]-a[2])],
  len:a=>Math.hypot(a[0],a[1],a[2]),
};
V.unit = a => V.scale(a,1/Math.max(1e-12,V.len(a)));
const I3 = [[1,0,0],[0,1,0],[0,0,1]], tau = Math.PI*2;
function rotateAxis(angle,axis) {
  const c=Math.cos(angle),s=Math.sin(angle);
  if(axis===0) return [[1,0,0],[0,c,s],[0,-s,c]];
  if(axis===1) return [[c,0,-s],[0,1,0],[s,0,c]];
  return [[c,s,0],[-s,c,0],[0,0,1]];
}
function mv(m,v) { return V.add(V.add(V.scale(m[0],v[0]),V.scale(m[1],v[1])),V.scale(m[2],v[2])); }
function mm(a,b) { return [mv(a,b[0]),mv(a,b[1]),mv(a,b[2])]; }
function geometry(metadata,q,anchors) {
  return anchors.map((base,i)=>{
    const k=6*i;
    const lower=mm(rotateAxis(q[k+1],1),rotateAxis(q[k],0));
    const upper=mm(mm(lower,rotateAxis(q[k+3],1)),rotateAxis(q[k+2],0));
    const rotor=mm(upper,rotateAxis(q[k+5],0));
    const elbow=V.add(base,V.scale(lower[2],metadata.lower));
    const wrist=V.add(elbow,V.scale(upper[2],metadata.upper+q[k+4]));
    return {base,elbow,wrist,tip:V.add(wrist,mv(i===4?upper:rotor,metadata.offsets[i])),lower,upper,rotor};
  });
}
function rgb(hex) { return [0,2,4].map(i=>parseInt(hex.slice(i,i+2),16)/255); }
const metal = Object.fromEntries(Object.entries({
  teal:"56bfae",darkTeal:"2a675f",amber:"e89c59",light:"ced6c7",black:"223136",
  steel:"839b9c",nickel:"b8c9c5",bolt:"c2d5d1",dark:"35464b",violet:"a8b8ee",
  ground:"152427",lamp:"8bf0cd",cut:"ffd69b",white:"edf5e9",
}).map(([k,v])=>[k,rgb(v)]));

function orient(direction) {
  const z=V.unit(direction),x=V.unit(V.cross(Math.abs(z[2])>.96?[0,1,0]:[0,0,1],z));
  return [x,V.cross(z,x),z];
}
function packed(vertices) { return new Float32Array(vertices.flatMap(([p,n,h=0])=>[...p,...n,h])); }
function cylinder(sides, cone=false) {
  const out=[];
  const base=[0,0,-.5],top=[0,0,.5];
  for(let i=0;i<sides;i++){
    const a=tau*i/sides,b=tau*(i+1)/sides;
    const aa=[Math.cos(a),Math.sin(a),0],bb=[Math.cos(b),Math.sin(b),0];
    const p=V.add(base,aa),q=V.add(base,bb),r=cone?top:V.add(top,bb),s=cone?top:V.add(top,aa);
    const na=cone?V.unit([aa[0],aa[1],1]):aa,nb=cone?V.unit([bb[0],bb[1],1]):bb;
    out.push([p,na],[q,nb],[r,nb],[p,na],[r,nb],[s,na]);
    out.push([base,[0,0,-1]],[q,[0,0,-1]],[p,[0,0,-1]]);
    if(!cone) out.push([top,[0,0,1]],[s,[0,0,1]],[r,[0,0,1]]);
  }
  return packed(out);
}
function box() {
  const out=[];
  for(let axis=0;axis<3;axis++)for(const sign of [-1,1]){
    const n=[0,0,0];n[axis]=sign;
    const vertices=[[-1,-1],[1,-1],[1,1],[-1,1]].map(([y,z])=>{
      const p=[0,0,0];p[axis]=.5*sign;p[(axis+1)%3]=.5*y;p[(axis+2)%3]=.5*z;
      return [p,n];
    });
    for(const i of [0,1,2,0,2,3]) out.push(vertices[i]);
  }
  return packed(out);
}
function sphere(rings,sides) {
  const out=[];
  const p=(i,j)=>{
    const a=Math.PI*i/rings,t=tau*j/sides,n=[Math.sin(a)*Math.cos(t),Math.sin(a)*Math.sin(t),Math.cos(a)];
    return [n,n];
  };
  for(let i=0;i<rings;i++)for(let j=0;j<sides;j++){
    out.push(p(i,j),p(i+1,j),p(i+1,j+1),p(i,j),p(i+1,j+1),p(i,j+1));
  }
  return packed(out);
}
function torus(steps,sides) {
  const out=[];
  const p=(i,j)=>{
    const a=tau*i/steps,b=tau*j/sides,r=1+.10*Math.cos(b);
    return [[r*Math.cos(a),r*Math.sin(a),.10*Math.sin(b)],[Math.cos(a)*Math.cos(b),Math.sin(a)*Math.cos(b),Math.sin(b)]];
  };
  for(let i=0;i<steps;i++)for(let j=0;j<sides;j++) out.push(p(i,j),p(i+1,j),p(i+1,j+1),p(i,j),p(i+1,j+1),p(i,j+1));
  return packed(out);
}
function shader(gl,type,source) {
  const s=gl.createShader(type);gl.shaderSource(s,source);gl.compileShader(s);
  if(!gl.getShaderParameter(s,gl.COMPILE_STATUS)) throw new Error(gl.getShaderInfoLog(s));
  return s;
}
const vertex = `#version 300 es
layout(location=0) in vec3 position;
layout(location=1) in vec3 normal;
layout(location=2) in float heat;
uniform mat4 model;
uniform mat3 normals;
uniform vec3 eye, right, up, view;
uniform vec2 scale;
out vec3 world, n, local;
out float bending;
void main(){
  world=(model*vec4(position,1.0)).xyz;
  n=normals*normal;
  local=position;
  bending=heat;
  vec3 d=world-eye;
  float z=dot(d,view);
  gl_Position=vec4(dot(d,right)*scale.x,dot(d,up)*scale.y,1.003*z-.055,z);
}`;
const fragment = `#version 300 es
precision highp float;
in vec3 world,n,local;
in float bending;
uniform vec3 eye,tint;
uniform vec2 material;
uniform int style;
out vec4 outColor;
void main(){
  vec3 normal=normalize(n), v=normalize(eye-world);
  vec3 key=normalize(vec3(-.42,-.69,1.0)), fill=normalize(vec3(.45,.62,.55));
  float lambert=max(dot(normal,key),0.), back=max(dot(normal,fill),0.);
  float shine=pow(max(0.,dot(normal,normalize(key+v))),material.x);
  float rim=pow(1.-abs(dot(normal,v)),2.5);
  vec3 c=tint;
  if(style==1){
    vec2 q=world.xy*8.;
    vec2 grid=abs(fract(q-.5)-.5)/max(fwidth(q),vec2(.001));
    vec2 major=abs(fract(q*.25-.5)-.5)/max(fwidth(q*.25),vec2(.001));
    float line=1.-min(min(grid.x,grid.y),1.);
    float strong=1.-min(min(major.x,major.y),1.);
    c+=vec3(.07,.13,.14)*(line*.42+strong*.43);
    c*=1.-.23*min(1.,length(world.xy)*.45);
  }
  if(style==2){
    c*=.96+.04*cos(local.x*1100.);
    c=mix(c,vec3(.91,.42,.25),clamp(bending,0.,.84));
  }
  vec3 lit=c*(.44+.58*lambert+.24*back)+shine*vec3(.26,.30,.28)+rim*.11*vec3(.58,.88,.90);
  if(style==3) lit=c*(.80+.18*lambert)+shine*.22;
  outColor=vec4(lit,material.y);
}`;

class LatheScene {
  constructor(canvas,metadata){
    this.canvas=canvas;this.meta=metadata;
    this.gl=canvas.getContext("webgl2",{alpha:true,antialias:true,premultipliedAlpha:false});
    if(!this.gl) throw new Error("WebGL 2 is unavailable on this device. Telemetry and exports remain available.");
    const gl=this.gl;
    this.program=gl.createProgram();
    gl.attachShader(this.program,shader(gl,gl.VERTEX_SHADER,vertex));
    gl.attachShader(this.program,shader(gl,gl.FRAGMENT_SHADER,fragment));
    gl.linkProgram(this.program);
    if(!gl.getProgramParameter(this.program,gl.LINK_STATUS)) throw new Error(gl.getProgramInfoLog(this.program));
    this.uniform=Object.fromEntries(["model","normals","eye","right","up","view","scale","tint","material","style"].map(k=>[k,gl.getUniformLocation(this.program,k)]));
    this.mesh={
      tube:this.upload(cylinder(20)),bolt:this.upload(cylinder(8)),cone:this.upload(cylinder(13,true)),
      box:this.upload(box()),ball:this.upload(sphere(8,14)),ring:this.upload(torus(26,7)),
      stock:this.upload(new Float32Array(0),true),line:this.upload(new Float32Array(0),true),
    };
    gl.enable(gl.DEPTH_TEST);gl.enable(gl.BLEND);gl.blendFunc(gl.SRC_ALPHA,gl.ONE_MINUS_SRC_ALPHA);
    this.yaw=-1.015;this.pitch=.32;this.radius=2.93;
    this.lastSize=[0,0];
  }
  upload(data,dynamic=false){
    const gl=this.gl,vao=gl.createVertexArray(),buffer=gl.createBuffer();
    gl.bindVertexArray(vao);gl.bindBuffer(gl.ARRAY_BUFFER,buffer);
    gl.bufferData(gl.ARRAY_BUFFER,data,dynamic?gl.STREAM_DRAW:gl.STATIC_DRAW);
    for(const [location,size,offset] of [[0,3,0],[1,3,12],[2,1,24]]){
      gl.enableVertexAttribArray(location);gl.vertexAttribPointer(location,size,gl.FLOAT,false,28,offset);
    }
    return {vao,buffer,count:data.length/7};
  }
  transform(kind,pos,frame,size,tint,shine=32,style=0,alpha=1,line=false){
    const gl=this.gl,u=this.uniform,mesh=this.mesh[kind];
    const model=[];
    for(let i=0;i<3;i++) model.push(...V.scale(frame[i],size[i]),0);
    model.push(...pos,1);
    const normal=frame.flatMap((v,i)=>V.scale(v,1/size[i]));
    gl.uniformMatrix4fv(u.model,false,model);gl.uniformMatrix3fv(u.normals,false,normal);
    gl.uniform3fv(u.tint,tint);gl.uniform2f(u.material,shine,alpha);gl.uniform1i(u.style,style);
    gl.bindVertexArray(mesh.vao);gl.drawArrays(line?gl.LINE_STRIP:gl.TRIANGLES,0,mesh.count);
  }
  dynamic(name,data){
    const gl=this.gl,o=this.mesh[name];gl.bindBuffer(gl.ARRAY_BUFFER,o.buffer);
    gl.bufferData(gl.ARRAY_BUFFER,data,gl.STREAM_DRAW);o.count=data.length/7;
  }
  rod(a,b,r,c,kind="tube",shine=30){
    const d=V.sub(b,a);
    if(V.len(d)<1e-6) return;
    this.transform(kind,V.lerp(a,b,.5),orient(d),[r,r,V.len(d)],c,shine);
  }
  disk(center,axis,r,depth,color,kind="tube"){
    this.rod(V.add(center,V.scale(axis,-depth/2)),V.add(center,V.scale(axis,depth/2)),r,color,kind,42);
  }
  ball(center,r,color,style=0){this.transform("ball",center,I3,[r,r,r],color,42,style);}
  ring(center,axis,r,color,style=0){this.transform("ring",center,orient(axis),[r,r,r],color,44,style);}
  box(center,axes,size,color,style=0){this.transform("box",center,axes,size,color,29,style);}
  line(points,color,alpha=.72){
    if(points.length<2) return;
    this.dynamic("line",packed(points.map(p=>[p,[0,0,1]])));
    this.transform("line",[0,0,0],I3,[1,1,1],color,1,3,alpha,true);
  }
  arrow(p,f,color){
    const norm=V.len(f);
    if(norm<.4) return;
    const d=V.unit(f),tip=V.add(p,V.scale(d,Math.min(.35,.00195*norm)));
    const tail=V.add(tip,V.scale(d,-.021));
    if(V.len(V.sub(tip,p))<.026) return;
    this.rod(p,tail,.0026,color);this.rod(tail,tip,.009,color,"cone");
  }
  spring(a,b,frame,color){
    const out=[];
    for(let i=0;i<=78;i++){
      const t=i/78,u=t*tau*6.5,center=V.lerp(a,b,t);
      out.push(V.add(center,V.add(V.scale(frame[0],.038*Math.cos(u)),V.scale(frame[1],.038*Math.sin(u)))));
    }
    this.line(out,color,.85);
  }
  builtStation(item,i,latch,active,frame){
    const {base,elbow,wrist,tip,lower,upper}=item;
    const rotor=i===4?upper:item.rotor;
    const z=I3[2],tone=i===2||i===3?metal.amber:i>=4?metal.steel:metal.teal;
    const led=active.some((value,k)=>!value&&this.meta.torque[6*i+k]>0)?metal.amber:(latch>.45?metal.lamp:metal.teal);
    const lowerPt=t=>V.lerp(base,elbow,t),upperPt=t=>V.lerp(elbow,wrist,t);
    this.disk(V.add(base,[0,0,-.011]),z,.106,.024,metal.black);
    this.disk(V.add(base,[0,0,.008]),z,.094,.021,metal.dark);
    this.ring(V.add(base,[0,0,.021]),z,.079,metal.darkTeal);
    for(let j=0;j<4;j++){
      const a=j*tau/4+.78;const p=V.add(base,[.077*Math.cos(a),.077*Math.sin(a),.021]);
      this.disk(p,z,.006,.009,metal.bolt,"bolt");
    }
    this.ball(base,.050,metal.dark);
    this.disk(base,lower[0],.060,.105,metal.steel);
    this.disk(V.add(base,V.scale(lower[0],-.055)),lower[0],.043,.013,tone);
    this.ring(V.add(base,V.scale(lower[0],-.063)),lower[0],.029,led,3);
    this.rod(lowerPt(.07),lowerPt(.94),.027,metal.darkTeal);
    this.rod(lowerPt(.15),lowerPt(.80),.033,tone);
    this.rod(lowerPt(.20),lowerPt(.76),.037,metal.dark);
    this.rod(V.add(lowerPt(.23),V.scale(lower[0],.028)),V.add(lowerPt(.75),V.scale(lower[0],.028)),.004,metal.teal);
    this.disk(elbow,upper[0],.047,.093,metal.steel);
    this.ball(elbow,.039,metal.dark);
    this.disk(V.add(elbow,V.scale(upper[0],.047)),upper[0],.034,.008,tone);
    this.rod(upperPt(.08),upperPt(.92),.020,metal.nickel);
    this.rod(upperPt(.12),upperPt(.63),.029,metal.dark);
    this.rod(upperPt(.25),upperPt(.55),.033,tone);
    this.spring(upperPt(.13),upperPt(.60),upper,metal.steel);
    for(const t of [.13,.61,.88]) this.disk(upperPt(t),upper[2],.035,.014,metal.steel);
    this.ball(wrist,.038,metal.dark);
    if(i===0||i===1){
      const direction=V.scale(upper[0],i===0?-1:1);
      this.rod(V.add(wrist,V.scale(direction,.016)),V.add(wrist,V.scale(direction,.182)),i===0?.091:.066,metal.dark);
      this.rod(V.add(wrist,V.scale(direction,.043)),V.add(wrist,V.scale(direction,.124)),i===0?.083:.058,tone);
      this.disk(V.add(wrist,V.scale(direction,.027)),direction,i===0?.095:.067,.028,metal.steel,"bolt");
      this.disk(V.add(wrist,V.scale(direction,.006)),direction,.072,.018,metal.nickel);
      this.ring(V.add(wrist,V.scale(direction,.002)),direction,.066,led,3);
      const colletRadius = .047 + .033*(1.-latch);
      for(let k=0;k<3;k++){
        const angle=tau*k/3,center=V.add(wrist,V.add(V.scale(direction,-.010),V.add(V.scale(rotor[1],colletRadius*Math.cos(angle)),V.scale(rotor[2],colletRadius*Math.sin(angle)))));
        this.box(center,mm(rotor,rotateAxis(angle,0)),[.018,.027,.027],metal.dark);
      }
      this.ring(V.add(wrist,V.scale(direction,.173)),direction,.072,metal.black);
    }else if(i===2||i===3||i===5){
      this.box(wrist,upper,[.091,.085,.091],metal.dark);
      this.disk(wrist,rotor[0],.045,.109,tone);
      this.ring(V.add(wrist,V.scale(rotor[0],.062)),rotor[0],.030,led,3);
      this.rod(V.lerp(wrist,tip,.06),V.lerp(wrist,tip,.85),.022,metal.steel,"bolt");
      const finishing=i===3&&frame.insert[1];
      this.rod(V.lerp(wrist,tip,.75),tip,finishing?.011:.014,finishing?metal.violet:metal.amber,"cone");
      if(i===5) this.disk(wrist,rotor[0],.066,.031,metal.dark);
    }else if(i===4){
      this.rod(V.add(wrist,V.scale(rotor[0],-.218)),V.add(wrist,V.scale(rotor[0],.218)),.027,metal.dark,"bolt");
      for(const x of [-.195,.195]){
        const p=V.add(tip,V.scale(rotor[0],x)),foot=V.add(wrist,V.scale(rotor[0],x));
        this.rod(foot,V.add(p,V.scale(rotor[2],-.073)),.018,metal.steel);
        for(const side of [-1,1]){
          const wing=V.add(p,V.add(V.scale(rotor[1],side*(.054+.020*(1-latch))),V.scale(rotor[2],-.052)));
          const end=V.add(wing,V.scale(rotor[2],.064));
          this.rod(V.add(p,V.scale(rotor[2],-.075)),wing,.017,metal.steel,"bolt");
          this.rod(wing,end,.014,tone,"bolt");
          this.ball(end,.016,led);
        }
      }
    }else{
      this.rod(wrist,tip,.015,metal.steel);
      this.disk(tip,rotor[0],.028,.070,tone);
      this.ring(V.add(tip,V.scale(rotor[0],.041)),rotor[0],.021,led,3);
    }
  }
  stock(q,radii,xgrid,angles,options){
    const idx=6*this.meta.stations.length,center=q.slice(idx,idx+3),spin=q[idx+5];
    const b=mm(rotateAxis(q[idx+3],2),rotateAxis(q[idx+4],1)),r=mm(b,rotateAxis(spin,0));
    const nx=xgrid.length,na=angles.length,nv=options.section?Math.ceil(na*.66):na;
    const L=this.meta.length,rows=[],thermal=[],normals=[];
    for(let i=0;i<nx;i++){
      const x=xgrid[i],phi=Math.PI*(x/L+.5),f1=Math.sin(phi),f2=Math.sin(2*phi);
      const y=q[idx+6]*f1+q[idx+8]*f2,z=q[idx+7]*f1+q[idx+9]*f2,multiply=options.flex?12:1;
      const pivot=V.add(center,mv(b,[x,y*multiply,z*multiply]));
      const curvature=(Math.PI/L)**2*Math.hypot(q[idx+6]*f1+4*q[idx+8]*f2,q[idx+7]*f1+4*q[idx+9]*f2);
      thermal.push(options.flex?Math.min(.84,.90*curvature):0);
      const line=[],nn=[];
      for(let j=0;j<=nv;j++){
        const k=j%na,a=angles[k],rad=radii[i*na+k];
        const normal=V.add(V.scale(r[1],Math.cos(a)),V.scale(r[2],Math.sin(a)));
        line.push(V.add(pivot,V.scale(normal,rad)));nn.push(normal);
      }
      rows.push(line);normals.push(nn);
    }
    const count=6*(nx-1)*nv+6*nv+(options.section?12*(nx-1):0);
    const data=new Float32Array(count*7);
    let o=0;
    function add(p,n,heat){data[o++]=p[0];data[o++]=p[1];data[o++]=p[2];data[o++]=n[0];data[o++]=n[1];data[o++]=n[2];data[o++]=heat;}
    for(let i=0;i<nx-1;i++)for(let j=0;j<nv;j++){
      for(const [a,c] of [[i,j],[i+1,j],[i+1,j+1],[i,j],[i+1,j+1],[i,j+1]]) add(rows[a][c],normals[a][c],thermal[a]);
    }
    const ends=[V.add(center,V.scale(b[0],xgrid[0])),V.add(center,V.scale(b[0],xgrid[nx-1]))];
    for(const [i,direction] of [[0,-1],[nx-1,1]]) for(let j=0;j<nv;j++){
      const normal=V.scale(b[0],direction);
      add(ends[direction===1?1:0],normal,0);add(rows[i][j],normal,0);add(rows[i][j+1],normal,0);
    }
    if(options.section)for(const j of [0,nv])for(let i=0;i<nx-1;i++){
      const p=V.add(center,V.scale(b[0],xgrid[i])),next=V.add(center,V.scale(b[0],xgrid[i+1]));
      const normal=V.unit(V.cross(b[0],normals[i][j]));
      for(const value of [p,next,rows[i+1][j],p,rows[i+1][j],rows[i][j]]) add(value,normal,.43);
    }
    this.dynamic("stock",data);
    this.transform("stock",[0,0,0],I3,[1,1,1],metal.light,58,2);
    // Chuck-end indexing mark exposes the actual spin direction without moving the stock mesh.
    const mark=V.add(ends[0],V.scale(r[1],.066));
    this.ball(mark,.004,metal.amber,3);
    return {center,axis:b[0],ends,r};
  }
  draw(frame,radii,series,options){
    const gl=this.gl,u=this.uniform,canvas=this.canvas;
    const size=canvas.getBoundingClientRect(),dpr=Math.min(window.devicePixelRatio||1,1.65);
    const pw=Math.round(size.width*dpr),ph=Math.round(size.height*dpr);
    if(!pw||!ph) return;
    if(canvas.width!==pw||canvas.height!==ph){canvas.width=pw;canvas.height=ph;}
    const modules=geometry(this.meta,frame.q,series.anchors);
    let aim=[.035,-.035,.696],yaw=this.yaw,pitch=this.pitch,distance=this.radius;
    if(options.camera==="film"){
      yaw=-1.10+.36*Math.sin(frame.time*.24);
      pitch=.29+.13*Math.sin(frame.time*.16+.7);
      distance=2.74+.21*Math.cos(frame.time*.24);
      if(frame.stage===8||frame.stage===10){
        aim=V.lerp(aim,[.22,.06,.97],.26);distance-=.27;
      }
    }else if(options.camera==="cut"){
      const p=frame.forces[3]&&V.len(frame.forces[3])>1?modules[3].tip:modules[2].tip;
      aim=V.lerp([.02,0,1.085],p,.39);yaw=-1.14;pitch=.34;distance=1.37;
    }else if(options.camera==="axis"){
      aim=[.04,.005,.78];yaw=.10;pitch=.30;distance=2.67;
    }
    const eye=V.add(aim,[distance*Math.cos(yaw)*Math.cos(pitch),distance*Math.sin(yaw)*Math.cos(pitch),distance*Math.sin(pitch)]);
    const direction=V.unit(V.sub(aim,eye)),right=V.unit(V.cross(direction,[0,0,1])),up=V.cross(right,direction);
    gl.viewport(0,0,pw,ph);gl.clearColor(0,0,0,0);gl.clear(gl.COLOR_BUFFER_BIT|gl.DEPTH_BUFFER_BIT);gl.useProgram(this.program);
    gl.uniform3fv(u.eye,eye);gl.uniform3fv(u.right,right);gl.uniform3fv(u.up,up);gl.uniform3fv(u.view,direction);
    const fov=pw/ph<1.3?2.10:2.43;
    gl.uniform2f(u.scale,fov/(pw/ph),fov);
    this.box([0,0,-.051],I3,[6.2,6.2,.049],metal.ground,1);
    for(let i=0;i<modules.length;i++) this.builtStation(modules[i],i,frame.latch[i],frame.active[i],frame);
    if(series.settings.brace>0)for(let i=0;i<this.meta.pairs.length;i++){
      const [a,b]=this.meta.pairs[i],p=modules[a].elbow,q=modules[b].elbow;
      const c=V.lerp(metal.darkTeal,metal.amber,options.forces?Math.min(.9,Math.abs(frame.braces[i])/56):.14);
      this.rod(p,q,.010,c);this.rod(V.lerp(p,q,.35),V.lerp(p,q,.65),.015,metal.steel,"bolt");
    }
    const part=this.stock(frame.q,radii,series.visual_x,series.visual_angles,options);
    if(options.forces){
      for(let i=0;i<modules.length;i++) this.arrow(modules[i].tip,frame.forces[i],i===2||i===3?metal.amber:metal.lamp);
      this.line([V.add(part.ends[0],V.scale(part.axis,-.13)),V.add(part.ends[1],V.scale(part.axis,.13))],metal.violet);
      this.ball(frame.com,.013,metal.violet,3);
      const torque=frame.effort[5],head=modules[0],loop=[];
      if(Math.abs(torque)>.15){
        for(let i=0;i<20;i++){
          const a=Math.sign(torque)*1.62*Math.PI*i/19;
          loop.push(V.add(head.wrist,mv(head.upper,[.032,.122*Math.cos(a),.122*Math.sin(a)])));
        }
        this.line(loop,metal.amber);
        this.rod(loop.at(-2),loop.at(-1),.008,metal.amber,"cone");
      }
    }
    if(options.paths){
      const next=geometry(this.meta,frame.q.map((x,k)=>x+.045*frame.v[k]),series.anchors);
      const target=geometry(this.meta,frame.reference,series.anchors);
      for(let i=0;i<modules.length;i++){
        this.line(frame.paths[i],metal.teal,.52);
        this.line([modules[i].tip,next[i].tip],metal.amber);
        this.ball(target[i].tip,.009,metal.violet,3);
      }
    }
    for(const p of frame.chips) this.ball(p.center,p.size,metal.cut,3);
    const triad=[-.83,-.76,.010];
    for(let i=0;i<3;i++) this.arrow(triad,V.scale(I3[i],68),[metal.amber,metal.teal,metal.violet][i]);
  }
}
