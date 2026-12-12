// Small dependency-free WebGL renderer. Units: millimetres / 30.
export class RobotView {
 constructor(canvas){
  this.canvas=canvas;this.gl=canvas.getContext('webgl',{antialias:true,alpha:true});this.angle=.65;this.height=.55;this.zoom=8.6;this.tilt=[0,0,0];this.wheels=[0,0];this.ranges=[null,null,null,null];
  if(!this.gl)throw new Error('Trình duyệt chưa bật WebGL. Hãy bật hardware acceleration.');
  const g=this.gl;
  const shader=(type,src)=>{const s=g.createShader(type);g.shaderSource(s,src);g.compileShader(s);if(!g.getShaderParameter(s,g.COMPILE_STATUS))throw Error(g.getShaderInfoLog(s));return s;};
  const p=g.createProgram();g.attachShader(p,shader(g.VERTEX_SHADER,'attribute vec3 a;attribute vec3 n;uniform mat4 m;uniform mat4 vp;varying vec3 normal;void main(){normal=mat3(m)*n;gl_Position=vp*m*vec4(a,1.);}'));g.attachShader(p,shader(g.FRAGMENT_SHADER,'precision mediump float;varying vec3 normal;uniform vec3 color;void main(){float light=.56+.44*max(dot(normalize(normal),normalize(vec3(-.5,1.,.6))),0.);gl_FragColor=vec4(color*light,1.);}'));g.linkProgram(p);if(!g.getProgramParameter(p,g.LINK_STATUS))throw Error(g.getProgramInfoLog(p));g.useProgram(p);this.p=p;this.loc={a:g.getAttribLocation(p,'a'),n:g.getAttribLocation(p,'n'),m:g.getUniformLocation(p,'m'),vp:g.getUniformLocation(p,'vp'),color:g.getUniformLocation(p,'color')};
  this.box=this.mesh(box());this.cyl=this.mesh(cylinder());
  let drag=null;canvas.addEventListener('pointerdown',e=>{drag=[e.clientX,e.clientY];canvas.setPointerCapture(e.pointerId);});canvas.addEventListener('pointermove',e=>{if(!drag)return;this.angle-=(e.clientX-drag[0])*.008;this.height=Math.max(.15,Math.min(1.35,this.height+(e.clientY-drag[1])*.007));drag=[e.clientX,e.clientY];});for(const ev of ['pointerup','pointercancel'])canvas.addEventListener(ev,()=>drag=null);canvas.addEventListener('wheel',e=>{e.preventDefault();this.zoom=Math.max(5,Math.min(15,this.zoom+e.deltaY*.007));},{passive:false});
  this.observer=new ResizeObserver(()=>this.render());this.observer.observe(canvas);this.render();
 }
 mesh(data){const g=this.gl,b=g.createBuffer();g.bindBuffer(g.ARRAY_BUFFER,b);g.bufferData(g.ARRAY_BUFFER,new Float32Array(data),g.STATIC_DRAW);return{b,count:data.length/6};}
 reset(){this.angle=.65;this.height=.55;this.zoom=8.6;this.render();}
 render(){
  const g=this.gl,c=this.canvas,dpr=Math.min(devicePixelRatio||1,2),w=Math.max(1,Math.round(c.clientWidth*dpr)),h=Math.max(1,Math.round(c.clientHeight*dpr));if(c.width!==w||c.height!==h){c.width=w;c.height=h;}g.viewport(0,0,w,h);g.clearColor(0,0,0,0);g.clear(g.COLOR_BUFFER_BIT|g.DEPTH_BUFFER_BIT);g.enable(g.DEPTH_TEST);g.useProgram(this.p);
  const eye=[Math.sin(this.angle)*Math.cos(this.height)*this.zoom,Math.sin(this.height)*this.zoom,Math.cos(this.angle)*Math.cos(this.height)*this.zoom];g.uniformMatrix4fv(this.loc.vp,false,mul(perspective(.68,w/h,.1,80),lookAt(eye,[0,.45,0])));
  const root=mul(rotY(this.tilt[2]),mul(rotZ(this.tilt[0]),rotX(this.tilt[1])));
  const draw=(mesh,pos,size,color,rx=0,parent=root)=>{const m=mul(parent,mul(translate(...pos),mul(rotX(rx),scale(...size))));g.bindBuffer(g.ARRAY_BUFFER,mesh.b);g.enableVertexAttribArray(this.loc.a);g.enableVertexAttribArray(this.loc.n);g.vertexAttribPointer(this.loc.a,3,g.FLOAT,false,24,0);g.vertexAttribPointer(this.loc.n,3,g.FLOAT,false,24,12);g.uniformMatrix4fv(this.loc.m,false,m);g.uniform3fv(this.loc.color,color);g.drawArrays(g.TRIANGLES,0,mesh.count);};
  const green=[.20,.35,.23],pcb=[.16,.35,.25],black=[.13,.16,.14],gold=[.70,.54,.26],white=[.8,.83,.73],silver=[.63,.68,.65];
  // Ground grid, axis reference and soft-looking concentric footprint.
  for(let i=-7;i<=7;i++){draw(this.box,[i*.65,-.4,0],[.012,.007,9],[.76,.80,.70],0,identity());draw(this.box,[0,-.4,i*.65],[9,.007,.012],[.76,.80,.70],0,identity());}
  draw(this.cyl,[0,0,0],[.01,2.2,2.2],[.82,.85,.77],0,mul(translate(0,-.395,0),rotZ(Math.PI/2)));
  // 100 x 90 chassis; wheel diameter 34 mm.
  draw(this.box,[0,.32,0],[2.55,.13,3.33],green);draw(this.box,[0,.43,-.05],[2.25,.08,2.95],[.24,.40,.27]);
  for(const x of [-1.08,1.08])for(const z of [-1.4,1.4])draw(this.box,[x,.48,z],[.10,.14,.10],gold);
  for(let i=0;i<2;i++){const x=i===0?-1.5:1.5;draw(this.cyl,[x,.2,.3],[.48,.57,.57],black);draw(this.cyl,[x*1.01,.2,.3],[.50,.30,.30],silver);const wheelRoot=mul(root,mul(translate(x,.2,.3),rotX(this.wheels[i])));for(let k=0;k<8;k++){const a=k*Math.PI/4;draw(this.box,[0,Math.sin(a)*.46,Math.cos(a)*.46],[.52,.10,.10],[.23,.27,.23],0,wheelRoot);}draw(this.cyl,[x*.67,.2,.3],[.45,.20,.20],gold);}
  // Battery, controller PCB, HC-05, IMU and top deck.
  draw(this.box,[0,.67,.68],[1.35,.48,.95],[.22,.25,.23]);draw(this.box,[0,.93,.68],[.38,.04,.97],[.69,.75,.48]);
  draw(this.box,[0,.61,-.43],[1.23,.08,1.4],pcb);draw(this.box,[0,.70,-.43],[.43,.09,.43],black);for(const x of [-.52,.52])for(let k=0;k<7;k++)draw(this.box,[x,.70,-.98+k*.16],[.06,.12,.07],gold);draw(this.box,[0,.70,-1.10],[.34,.15,.20],silver);
  draw(this.box,[-.78,.58,.65],[.3,.08,.98],pcb);draw(this.box,[-.78,.64,.88],[.23,.04,.31],[.68,.73,.53]);draw(this.box,[.78,.58,-.25],[.4,.08,.5],[.28,.42,.60]);
  const positions=[[-.84,.63,-1.48],[0,.63,-1.48],[.84,.63,-1.48],[0,.63,1.48]];
  positions.forEach((p,i)=>{draw(this.box,p,[.40,.39,.12],pcb);draw(this.box,[p[0],p[1],p[2]+(i===3?.08:-.08)],[.23,.20,.10],black);if(Number.isFinite(this.ranges[i])){const length=Math.max(.15,Math.min(2.8,this.ranges[i]/120)),sign=i===3?1:-1;draw(this.box,[p[0],.38,p[2]+sign*length/2],[.016,.018,length],[.76,.55,.28]);draw(this.box,[p[0],.38,p[2]+sign*length],[.20,.015,.10],[.77,.56,.30]);}});
  for(const x of [-.8,.8])draw(this.box,[x,.30,-1.70],[.25,.18,.22],black);
 }
}
function identity(){return[1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1];}
function mul(a,b){const o=new Float32Array(16);for(let c=0;c<4;c++)for(let r=0;r<4;r++)for(let k=0;k<4;k++)o[c*4+r]+=a[k*4+r]*b[c*4+k];return o;}
function translate(x,y,z){const m=identity();m[12]=x;m[13]=y;m[14]=z;return m;}function scale(x,y,z){return[x,0,0,0,0,y,0,0,0,0,z,0,0,0,0,1];}
function rotX(a){const c=Math.cos(a),s=Math.sin(a);return[1,0,0,0,0,c,s,0,0,-s,c,0,0,0,0,1];}function rotY(a){const c=Math.cos(a),s=Math.sin(a);return[c,0,-s,0,0,1,0,0,s,0,c,0,0,0,0,1];}function rotZ(a){const c=Math.cos(a),s=Math.sin(a);return[c,s,0,0,-s,c,0,0,0,0,1,0,0,0,0,1];}
function perspective(fov,aspect,n,f){const t=1/Math.tan(fov/2);return[t/aspect,0,0,0,0,t,0,0,0,0,(f+n)/(n-f),-1,0,0,2*f*n/(n-f),0];}
function lookAt(e,t){const norm=a=>{const l=Math.hypot(...a);return a.map(v=>v/l);},cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]],dot=(a,b)=>a.reduce((s,v,i)=>s+v*b[i],0);const z=norm(e.map((v,i)=>v-t[i])),x=norm(cross([0,1,0],z)),y=cross(z,x);return[x[0],y[0],z[0],0,x[1],y[1],z[1],0,x[2],y[2],z[2],0,-dot(x,e),-dot(y,e),-dot(z,e),1];}
function box(){const out=[],faces=[[[1,0,0],[1,-1,-1],[1,1,-1],[1,1,1],[1,-1,1]],[[-1,0,0],[-1,-1,1],[-1,1,1],[-1,1,-1],[-1,-1,-1]],[[0,1,0],[-1,1,-1],[-1,1,1],[1,1,1],[1,1,-1]],[[0,-1,0],[-1,-1,1],[-1,-1,-1],[1,-1,-1],[1,-1,1]],[[0,0,1],[-1,-1,1],[1,-1,1],[1,1,1],[-1,1,1]],[[0,0,-1],[1,-1,-1],[-1,-1,-1],[-1,1,-1],[1,1,-1]]];for(const[n,...p]of faces)for(const i of [0,1,2,0,2,3])out.push(...p[i].map(v=>v/2),...n);return out;}
function cylinder(){const out=[],push=(p,n)=>out.push(...p,...n);for(let i=0;i<32;i++){const a=i/32*Math.PI*2,b=(i+1)/32*Math.PI*2,na=[0,Math.cos(a),Math.sin(a)],nb=[0,Math.cos(b),Math.sin(b)],p=[[-.5,na[1],na[2]],[.5,na[1],na[2]],[.5,nb[1],nb[2]],[-.5,nb[1],nb[2]]];for(const j of [0,1,2,0,2,3])push(p[j],j<2?na:nb);for(const sign of [-1,1]){push([sign*.5,0,0],[sign,0,0]);push([sign*.5,na[1],na[2]],[sign,0,0]);push([sign*.5,nb[1],nb[2]],[sign,0,0]);}}return out;}
