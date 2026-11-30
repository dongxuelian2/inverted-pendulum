"use strict";

const add = (a,b) => a.map((x,i)=>x+b[i]);
const mul = (a,b) => a.map(x=>x*b);
const sub = (a,b) => add(a,mul(b,-1));
const cross = (a,b) => [a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
const unit = a => mul(a,1/Math.hypot(...a));
const wheelColors = [[.35,.94,.87,1],[.99,.67,.34,1],[.61,.64,1,1]];

function rotated(q,v) {
  const b = q.slice(0,3);
  const bcv = cross(b,v);
  return add(v,mul(add(mul(bcv,q[3]),cross(b,bcv)),2));
}

class CubeScene {
  constructor(canvas) {
    this.canvas = canvas;
    const gl = this.gl = canvas.getContext("webgl2",{antialias:true});
    if (!gl) throw new Error("WebGL 2 is required for the 3D view.");
    this.yaw = -.72;
    this.pitch = .48;
    this.radius = .63;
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

  draw(data,i) {
    const gl = this.gl;
    const {width,height} = this.canvas;
    const target = [.056,.04,.095];
    const eye = add(target,mul([Math.cos(this.pitch)*Math.cos(this.yaw),
      Math.cos(this.pitch)*Math.sin(this.yaw),Math.sin(this.pitch)],this.radius));
    const forward = unit(sub(target,eye));
    const right = unit(cross(forward,[0,0,1]));
    const vertical = cross(right,forward);
    gl.viewport(0,0,width,height);
    gl.clearColor(.087,.146,.218,1);
    gl.clear(gl.COLOR_BUFFER_BIT|gl.DEPTH_BUFFER_BIT);
    for (const [key,value] of Object.entries({eye,forward,right,vertical})) gl.uniform3fv(this.uniform[key],value);
    gl.uniform1f(this.uniform.aspect,width/height);
    const grid = [];
    for (let i=-6;i<=8;i++) {
      const x=i*.048;
      grid.push([x,-.28,-.001],[x,.38,-.001],[-.28,x,-.001],[.38,x,-.001]);
    }
    this.paint(gl.LINES,grid,[.25,.37,.51,.68]);
    const q = data.q[i];
    const place = v => add(rotated(q,v),data.p[i]);
    const a = data.side/2;
    const cube = Array.from({length:8},(_,k)=>[4,2,1].map(bit=>k&bit?a:-a));
    const faceIdx = [[0,1,3,2],[4,6,7,5],[0,4,5,1],[2,3,7,6],[0,2,6,4],[1,5,7,3]];
    const vertices = cube.map(place);
    gl.depthMask(false);
    faceIdx.forEach(face=>{
      this.paint(gl.TRIANGLE_FAN,face.map(j=>vertices[j]),[.40,.57,.76,.09]);
      this.paint(gl.LINE_LOOP,face.map(j=>vertices[j]),[.69,.79,.93,.92]);
    });
    const rotationAngle = data.r[i];
    data.axes.forEach((axis,j)=>{
      const tangent = unit(cross(axis,Math.abs(axis[2])<.8?[0,0,1]:[1,0,0]));
      const normal = cross(axis,tangent);
      const radius = .051 - .006 * j;
      const wheel = s => mul(add(mul(tangent,Math.cos(s)),mul(normal,Math.sin(s))),radius);
      this.paint(gl.LINE_LOOP,Array.from({length:64},(_,k)=>place(wheel(k*Math.PI/32))),wheelColors[j]);
      const spokes = [];
      for (let k=0;k<3;k++) spokes.push(place([0,0,0]),place(wheel(rotationAngle[j]+2*Math.PI*k/3)));
      this.paint(gl.LINES,spokes,wheelColors[j]);
      const vector = mul(axis,data.w[i][j]*.00026);
      this.paint(gl.LINES,[place([0,0,0]),place(vector)],wheelColors[j]);
      this.paint(gl.POINTS,[place(vector)],wheelColors[j],4);
    });
    const contacts = vertices.filter(p=>Math.abs(p[2])<.0006);
    if (contacts.length) this.paint(gl.POINTS,contacts,[1,.78,.49,1],10);
    if (data.impulse && Math.abs(data.t[i]-data.event)<.018 && contacts.length) {
      const p = contacts.reduce((l,r)=>l[2]<r[2]?l:r);
      this.paint(gl.LINES,[p,add(p,mul(data.impulse,.14))],[1,.64,.35,1]);
    }
    gl.depthMask(true);
  }
}
