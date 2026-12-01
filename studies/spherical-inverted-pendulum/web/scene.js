"use strict";

const add = (a,b) => a.map((x,i)=>x+b[i]);
const mul = (a,b) => a.map(x=>x*b);
const sub = (a,b) => add(a,mul(b,-1));
const cross = (a,b) => [a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
const unit = a => mul(a,1/Math.hypot(...a));

class SphereScene {
  constructor(canvas) {
    this.canvas = canvas;
    const gl = this.gl = canvas.getContext("webgl2",{antialias:true});
    if (!gl) throw new Error("WebGL 2 is required for the 3D view.");
    this.yaw = -.72;
    this.pitch = .48;
    this.radius = 2.48;
    const p = this.program = gl.createProgram();
    const shaders = [
      [gl.VERTEX_SHADER,`#version 300 es
      in vec3 position;
      uniform vec3 eye, right, vertical, forward;
      uniform float aspect, pointSize;
      void main() {
        vec3 d = position-eye;
        float z = dot(d, forward);
        gl_Position = vec4(2.1*dot(d,right)/aspect,2.1*dot(d,vertical),1.01*z-.041,z);
        gl_PointSize = pointSize;
      }`],
      [gl.FRAGMENT_SHADER,`#version 300 es
      precision mediump float;
      uniform vec4 tint;
      out vec4 color;
      void main() { color=tint; }`],
    ];
    for (const [type,source] of shaders) {
      const f = gl.createShader(type);
      gl.shaderSource(f,source);
      gl.compileShader(f);
      if (!gl.getShaderParameter(f,gl.COMPILE_STATUS)) throw new Error(gl.getShaderInfoLog(f));
      gl.attachShader(p,f);
    }
    gl.linkProgram(p);
    if (!gl.getProgramParameter(p,gl.LINK_STATUS)) throw new Error(gl.getProgramInfoLog(p));
    gl.useProgram(p);
    this.uniform = Object.fromEntries(["eye","right","vertical","forward","aspect","pointSize","tint"]
      .map(key=>[key,gl.getUniformLocation(p,key)]));
    gl.bindBuffer(gl.ARRAY_BUFFER,gl.createBuffer());
    const position = gl.getAttribLocation(p,"position");
    gl.enableVertexAttribArray(position);
    gl.vertexAttribPointer(position,3,gl.FLOAT,false,0,0);
    gl.enable(gl.DEPTH_TEST);
    gl.enable(gl.BLEND);
    gl.blendFunc(gl.SRC_ALPHA,gl.ONE_MINUS_SRC_ALPHA);
  }

  orbit(dx,dy) {
    this.yaw += dx;
    this.pitch = Math.max(.07,Math.min(1.48,this.pitch+dy));
  }

  paint(mode,vertices,tint,size=5) {
    const gl = this.gl;
    gl.bufferData(gl.ARRAY_BUFFER,new Float32Array(vertices.flat()),gl.STREAM_DRAW);
    gl.uniform4fv(this.uniform.tint,tint);
    gl.uniform1f(this.uniform.pointSize,size);
    gl.drawArrays(mode,0,vertices.length);
  }

  draw(run,i) {
    const gl=this.gl;
    const {width,height}=this.canvas;
    const target=[0,0,-.10];
    const eye=add(target,mul([Math.cos(this.pitch)*Math.cos(this.yaw),
      Math.cos(this.pitch)*Math.sin(this.yaw),Math.sin(this.pitch)],this.radius));
    const forward=unit(sub(target,eye));
    const right=unit(cross(forward,[0,0,1]));
    const vertical=cross(right,forward);
    gl.viewport(0,0,width,height);
    gl.clearColor(.087,.146,.218,1);
    gl.clear(gl.COLOR_BUFFER_BIT|gl.DEPTH_BUFFER_BIT);
    for (const [key,value] of Object.entries({eye,forward,right,vertical})) gl.uniform3fv(this.uniform[key],value);
    gl.uniform1f(this.uniform.aspect,width/height);
    const grid=[];
    for(let k=-6;k<=6;k++){
      const x=k*.19;
      grid.push([x,-1.14,-.60],[x,1.14,-.60],[-1.14,x,-.60],[1.14,x,-.60]);
    }
    this.paint(gl.LINES,grid,[.25,.37,.51,.68]);
    const alpha=run.heading*Math.PI/180;
    const area=Array.from({length:96},(_,k)=>{
      const phi=k*2*Math.PI/96;
      const [u,v]=[run.area[0]*Math.cos(phi),run.area[1]*Math.sin(phi)];
      return [Math.cos(alpha)*u-Math.sin(alpha)*v,Math.sin(alpha)*u+Math.cos(alpha)*v,-.59];
    });
    this.paint(gl.LINE_LOOP,area,[.61,.70,.88,.65]);
    const anchor=run.p.map(p=>[...p,0]);
    const tip=anchor.map((p,j)=>add(p,mul(run.n[j],run.length)));
    this.paint(gl.LINE_STRIP,run.d.map(p=>[...p,-.575]),[.68,.74,.91,.65]);
    if(i>0) {
      this.paint(gl.LINE_STRIP,anchor.slice(0,i+1),[.33,.86,.82,.63]);
      this.paint(gl.LINE_STRIP,tip.slice(0,i+1),[.93,.57,.34,.68]);
    }
    const pos=anchor[i];
    const deck=[[-.09,-.07,-.035],[.09,-.07,-.035],[.09,.07,-.035],[-.09,.07,-.035]].map(v=>add(pos,v));
    this.paint(gl.TRIANGLE_FAN,deck,[.43,.59,.78,1]);
    this.paint(gl.LINE_LOOP,deck,[.56,.73,.89,1]);
    this.paint(gl.LINES,[pos,tip[i]],[.94,.96,1,1]);
    this.paint(gl.POINTS,[pos],[.43,.94,.88,1],10);
    this.paint(gl.POINTS,[tip[i]],[.99,.70,.43,1],11);
    const force=run.f[i];
    if(Math.hypot(...force)>.12){
      const vector=mul([...force,0],.021);
      const end=add(pos,vector);
      const u=unit(vector);
      const lateral=cross([0,0,1],u);
      const back=add(end,mul(u,-.053));
      this.paint(gl.LINES,[pos,end,end,add(back,mul(lateral,.022)),end,add(back,mul(lateral,-.022))],
                 [.94,.38,.68,1]);
    }
  }
}
