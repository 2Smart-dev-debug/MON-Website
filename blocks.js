// MonkeX blocks: every character is thousands of little blocks that burst apart and build the next thing.
{
const $=q=>document.querySelector(q), root=document.documentElement;
const clamp=(v,a=0,b=1)=>Math.min(b,Math.max(a,v)), mix=(a,b,t)=>a+(b-a)*t, smooth=t=>t*t*(3-2*t);
const cv=$('#stage'), gl=cv.getContext('webgl2',{alpha:true,antialias:false,powerPreference:'high-performance'});
const isCalm=()=>root.classList.contains('calm');
if(!gl)root.classList.add('nogl');

// ---------- small maths (column-major 4x4) ----------
const V=(a,b,k=1)=>[a[0]+b[0]*k,a[1]+b[1]*k,a[2]+b[2]*k], sub=(a,b)=>V(a,b,-1), dot=(a,b)=>a[0]*b[0]+a[1]*b[1]+a[2]*b[2], len=a=>Math.hypot(...a);
const norm=a=>{const l=len(a)||1;return a.map(v=>v/l)}, cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
const I=()=>[1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1];
const mul=(a,b)=>{const o=new Array(16);for(let c=0;c<4;c++)for(let r=0;r<4;r++)o[c*4+r]=a[r]*b[c*4]+a[4+r]*b[c*4+1]+a[8+r]*b[c*4+2]+a[12+r]*b[c*4+3];return o};
const rot=(yaw,pitch,roll)=>{const c=Math.cos,s=Math.sin;
  return mul(mul([1,0,0,0,0,c(pitch),s(pitch),0,0,-s(pitch),c(pitch),0,0,0,0,1],[c(yaw),0,-s(yaw),0,0,1,0,0,s(yaw),0,c(yaw),0,0,0,0,1]),[c(roll),s(roll),0,0,-s(roll),c(roll),0,0,0,0,1,0,0,0,0,1])};
const turn=(a,b)=>{a=norm(a);b=norm(b);const v=cross(a,b),c=dot(a,b),k=1/(1+c+1e-6),[x,y,z]=v;
  return [c+x*x*k,z+x*y*k,-y+x*z*k,0,-z+x*y*k,c+y*y*k,x+y*z*k,0,y+x*z*k,-x+y*z*k,c+z*z*k,0,0,0,0,1]};
const about=(m,from,to)=>{const o=m.slice();for(let i=0;i<3;i++)o[12+i]=to[i]-(m[i]*from[0]+m[4+i]*from[1]+m[8+i]*from[2]);return o};
const put=(m,p)=>[0,1,2].map(i=>m[i]*p[0]+m[4+i]*p[1]+m[8+i]*p[2]+m[12+i]);

// ---------- skeletons, in each model's own metres (x right, y up, z to the viewer) ----------
const RIG={
  monke:{neck:[0,.18,0],arm:[[.08,.14,0],[.34,.14,-.03],[.59,.14,0]]}};
const flip=(p,s)=>[p[0]*s,p[1],p[2]];
// Two-bone arm that reaches a hand target. Returns matrices for upper arm, lower arm and hand.
const reach=(A,s,target,pole,hand)=>{const [S,E,W]=A.map(p=>flip(p,s)),a=len(sub(E,S)),b=len(sub(W,E));
  let d=sub(target,S),L=clamp(len(d),Math.abs(a-b)+.01,(a+b)*.995);d=norm(d);
  const x=(a*a-b*b+L*L)/(2*L),h=Math.sqrt(Math.max(0,a*a-x*x)),p=norm(sub(pole,d.map(v=>v*dot(pole,d))));
  const e=V(V(S,d,x),p,h),w=V(S,d,L),u=turn(sub(E,S),sub(e,S)),l=turn(sub(W,E),sub(w,e));
  return [about(u,S,S),about(l,E,e),about(hand?turn(sub(W,E),hand):l,W,w)]};
const POSE={
  // hanging about: breathing, arms loose, knuckles down
  idle(t){const b=Math.sin(t*1.7)*.012;return{hands:[[.27+Math.sin(t*.9)*.02,-.27+b,.10],[-.27-Math.sin(t*.9+1)*.02,-.27-b,.10]],pole:[[1,0,-.5],[-1,0,-.5]],hand:[[.1,-1,.25],[-.1,-1,.25]],root:[Math.sin(t*.5)*.10,0,Math.sin(t*.8)*.02],lift:Math.sin(t*1.7)*.012}},
  // climbing: one hand reaches while the other pulls
  climb(t){const k=t*3.1,f=q=>[.17+.05*Math.sin(q),.17+.36*Math.cos(q),.20+.13*Math.sin(q)],a=f(k),c=f(k+Math.PI);
    return{hands:[a,flip(c,-1)],pole:[[1,-.5,0],[-1,-.5,0]],hand:[[0,.75,.65],[0,.75,.65]],root:[Math.sin(k)*.22,-.10,-Math.sin(k)*.13],lift:Math.abs(Math.sin(k))*.07}},
  wave(t){const i=POSE.idle(t),w=Math.sin(t*7)*.11;i.hands[1]=[-.33+w,.47,.10];i.pole[1]=[-1,-.6,0];i.hand[1]=[w*3,1,.1];i.root[2]+=.05;return i},
};
const blendPose=(a,b,k)=>{const m=(x,y)=>Array.isArray(x)?x.map((v,i)=>m(v,y[i])):mix(x,y,k),o={};for(const n in a)o[n]=m(a[n],b[n]);return o};
const flat=ms=>new Float32Array(ms.flat());
const REST=flat(Array.from({length:12},I));
function monkeBones(P,look){const R=RIG.monke,h=about(rot(look[0],look[1],P.root[2]*-.6),R.neck,V(R.neck,[0,P.lift*.4,0]));
  const [a,b,c]=reach(R.arm,1,P.hands[0],P.pole[0],P.hand[0]),[d,e,f]=reach(R.arm,-1,P.hands[1],P.pole[1],P.hand[1]);return flat([I(),h,a,b,c,d,e,f])}
// The monster plays his own walk and run from the game, and his head follows you.
let MOVES=null,step=0;
function monsterBones(run,look,dt){if(!MOVES)return REST;const n=MOVES.walk.length;step+=dt*MOVES.fps*mix(.75,1.5,run);const f=step%n,i=f|0,k=f-i,k2=k*k,k3=k2*k,ix=[(i+n-1)%n,i,(i+1)%n,(i+2)%n],wt=[(-k3+2*k2-k)/2,(3*k3-5*k2+2)/2,(-3*k3+4*k2+k)/2,(k3-k2)/2],W1=MOVES.walk,R1=MOVES.run,out=[],at4=(M,q)=>M[ix[0]][q]*wt[0]+M[ix[1]][q]*wt[1]+M[ix[2]][q]*wt[2]+M[ix[3]][q]*wt[3];
  for(let b=0;b<11;b++){const m=new Array(16);for(let c=0;c<4;c++){for(let r=0;r<3;r++){const q=b*12+c*3+r;m[c*4+r]=mix(at4(W1,q),at4(R1,q),run)}m[c*4+3]=c===3?1:0}out.push(m)}
  const at=put(out[2],MOVES.head);out[2]=mul(about(rot(look[0]*.8,look[1]*.7,Math.sin(step*.35)*.12),at,at),out[2]);out.push(I());return flat(out)}

// ---------- shapes ----------
const phone=innerWidth<820, N=phone?30000:34000, shapes={};
const vs=`#version 300 es
precision highp float;
layout(location=0)in vec3 pa;layout(location=1)in vec2 ga;layout(location=2)in vec4 na;layout(location=3)in vec4 ca;
layout(location=4)in vec3 pb;layout(location=5)in vec2 gb;layout(location=6)in vec4 nb;layout(location=7)in vec4 cb;layout(location=8)in vec4 rnd;layout(location=9)in vec3 off;layout(location=10)in vec3 vel;out vec3 vOff;out vec3 vVel;
uniform vec4 hand;/* pointer x,y, radius, on */uniform vec2 swipe;uniform vec4 blast;/* x,y, radius, power */uniform float dt;
uniform mat4 BA[12],BB[12],RA,RB;uniform vec4 fa,fb;/* half, scale px, block, spin */uniform vec3 ma,mb,oa,ob;/* model middle, screen offset */
uniform vec2 half_;uniform float t,time,D,dpr,burst,grow,pop;uniform vec3 key,keyC,amb,rim;uniform vec4 lamp;uniform float dark,flick;
out vec3 col;
void bone(mat4 B[12],vec3 p,vec3 n,vec4 nw,vec4 c,vec3 mid,float half_m,mat4 R,vec4 f,vec3 o,vec2 g,out vec3 P,out vec3 Nn,out vec3 C,out float s){
  if(f.w>0.){float r=fract(p.x-time*.09*(1.+rnd.z*.6)),a=p.y*6.2832+r*-5.5-time*.5;r=mix(.02,1.,r);
    P=vec3(cos(a)*r,sin(a)*r*1.05,(r-1.)*.9+p.z*.12)*f.y+o;Nn=vec3(0,0,1);C=mix(mix(vec3(1.,.62,.2),vec3(1.,.25,.06),smoothstep(.0,.35,r)),vec3(.42,.02,.03),smoothstep(.3,.95,r));C*=.75+rnd.x*.4;s=f.z*f.y*(.5+rnd.y*.9)*smoothstep(1.,.86,r);return;}
  int k=int(c.w*255.+.5);mat4 M=B[k/16]*(1.-nw.w)+B[k%16]*nw.w;
  vec3 q=(M*vec4(p*half_m+mid,1)).xyz-mid;P=(R*vec4(q/half_m,1)).xyz*f.y+o;Nn=normalize(mat3(R)*mat3(M)*nw.xyz);C=c.rgb;s=f.z*f.y*g.y*1.6;}
void main(){
  vec3 A,B_,Na,Nb,Ca,Cb;float sa,sb;
  bone(BA,pa,na.xyz,vec4(na.xyz,na.w),ca,ma,fa.x,RA,fa,oa,ga,A,Na,Ca,sa);
  bone(BB,pb,nb.xyz,vec4(nb.xyz,nb.w),cb,mb,fb.x,RB,fb,ob,gb,B_,Nb,Cb,sb);
  float k=clamp(t*1.6-rnd.w*.6,0.,1.),e=k*k*k*(k*(k*6.-15.)+10.),h=sin(k*3.1416);h*=h;
  vec3 dir=rnd.xyz*2.-1.;float an=e*4.+rnd.w*6.28;
  vec3 p=mix(A,B_,e)+h*burst*(dir*vec3(.75,.6,.5)+vec3(cos(an),sin(an*1.3)+.25,sin(an))*.35);
  // springy blocks: the pointer shoves them, a click blasts them, and they swing back home
  {vec3 o=off,v=vel;float w0=max(1.-p.z/D,.05);vec2 d=(p.xy+o.xy)/w0-hand.xy;float l=length(d)+1e-3,near=smoothstep(hand.z,0.,l)*hand.w,loose=.55+rnd.x*.9;
    vec3 f=-o*(62.+30.*rnd.y)-v*(7.+3.*rnd.z);
    f+=vec3(d/l*near*3600.+swipe*near*13.,near*2600.*(rnd.y-.25))*loose;
    vec2 b=(p.xy+o.xy)/w0-blast.xy;float bl=length(b)+1e-3;v+=vec3(b/bl,rnd.z*1.2-.2)*exp(-bl*bl/(blast.z*blast.z))*blast.w*loose;
    v+=f*dt;o+=v*dt;float m=length(o);if(m>700.){o*=700./m;v*=.5;}vOff=o;vVel=v;p+=o;}
  float moved=min(length(vOff)/90.,1.);
  vec3 n=normalize(mix(Na,Nb,e)+1e-4);float g=mix(ga.x,gb.x,e);vec3 c=mix(Ca,Cb,step(.5,e));
  if(fa.w>0.&&k<.5||fb.w>0.&&k>=.5)g=1.;
  float w=1.-p.z/D;gl_Position=vec4(p.xy/half_,-p.z/D*.4*w,w);
  vec2 scr=p.xy/max(w,.05);
  float dif=max(dot(n,key),0.),rm=pow(1.-abs(n.z),2.5)*step(0.,n.z+.3);
  vec3 lit=c*(amb+keyC*dif)+rim*rm*(.35+c)*(.4+.6*max(n.y,0.));
  float beam=smoothstep(lamp.z,lamp.z*.25,distance(scr,lamp.xy));
  vec3 night=c*(vec3(.018,.010,.012)+vec3(3.4,2.75,2.1)*beam*(.25+.85*max(n.z,0.)));
  lit=mix(lit,night,dark*(1.-g*.999));lit=mix(lit,c*mix(1.,flick,dark),g);
  col=lit+h*.12*vec3(1.,.9,.8)*(1.-dark)+moved*(.04+.4*c)*vec3(.6,.8,1.)*(1.-dark)+moved*vec3(.5,.06,.02)*dark;
  gl_PointSize=w>.05?max(1.,mix(sa,sb,e)*(1.+h*.35)*grow*pop*dpr/w):0.;}`;
const fs=`#version 300 es
precision mediump float;in vec3 col;out vec4 o;void main(){o=vec4(pow(min(col,1.),vec3(1.)),1);}`;
// snow, and embers once you are through the portal
const vs2=`#version 300 es
precision highp float;layout(location=0)in vec4 r;uniform vec2 half_;uniform float fall,drift,D,dpr,time,streak,dark;uniform vec3 tint;uniform vec4 lamp;out vec4 c;
void main(){float z=mix(-.9,.42,r.z)*D,w=1.-z/D;vec2 b=half_*w*1.1;float sp=.5+r.w;
  vec2 p=vec2(mod(r.x*2.*b.x+drift*sp+sin(time*.8+r.w*20.)*22.,2.*b.x)-b.x,b.y-mod(r.y*2.*b.y+fall*sp,2.*b.y));
  gl_Position=vec4(p/half_,-z/D*.4*w,w);float s=(2.+r.w*r.w*5.)/w;gl_PointSize=s*dpr*(1.+streak);
  float beam=smoothstep(lamp.z*1.1,0.,distance(p/w,lamp.xy));float a=mix(.55+.4*r.w,.04+beam*.7,dark);c=vec4(tint*a,a);}`;
const fs2=`#version 300 es
precision mediump float;in vec4 c;out vec4 o;void main(){o=c;}`;
let P1,P2,U1,U2,vao2,rndBuf,phys,tf,flip2=0;const FL=phone?150:320;
if(gl){
  const prog=(v,f)=>{const p=gl.createProgram();for(const[k,s]of[[gl.VERTEX_SHADER,v],[gl.FRAGMENT_SHADER,f]]){const o=gl.createShader(k);gl.shaderSource(o,s);gl.compileShader(o);if(!gl.getShaderParameter(o,gl.COMPILE_STATUS))console.error(gl.getShaderInfoLog(o));gl.attachShader(p,o)}if(v===vs)gl.transformFeedbackVaryings(p,['vOff','vVel'],gl.INTERLEAVED_ATTRIBS);gl.linkProgram(p);return p};
  const names=p=>{const o={};for(let i=0;i<gl.getProgramParameter(p,gl.ACTIVE_UNIFORMS);i++){const n=gl.getActiveUniform(p,i).name;o[n.replace('[0]','')]=gl.getUniformLocation(p,n)}return o};
  P1=prog(vs,fs);P2=prog(vs2,fs2);U1=names(P1);U2=names(P2);
  const buf=d=>{const b=gl.createBuffer();gl.bindBuffer(gl.ARRAY_BUFFER,b);gl.bufferData(gl.ARRAY_BUFFER,d,gl.STATIC_DRAW);return b};
  rndBuf=buf(Float32Array.from({length:N*4},Math.random));
  vao2=gl.createVertexArray();gl.bindVertexArray(vao2);buf(Float32Array.from({length:FL*4},Math.random));gl.enableVertexAttribArray(0);gl.vertexAttribPointer(0,4,gl.FLOAT,false,0,0);gl.bindVertexArray(null);
  phys=[0,1].map(()=>{const b=gl.createBuffer();gl.bindBuffer(gl.ARRAY_BUFFER,b);gl.bufferData(gl.ARRAY_BUFFER,new Float32Array(N*6),gl.DYNAMIC_COPY);return b});tf=gl.createTransformFeedback();
  gl.enable(gl.DEPTH_TEST);
  shapes.portal={buf:buf((()=>{const a=new ArrayBuffer(N*16),v=new DataView(a);for(let i=0;i<N;i++){v.setInt16(i*16,Math.random()*32000,true);v.setInt16(i*16+2,((i%3)/3+(Math.random()+Math.random()-1)*.13)*32000,true);v.setInt16(i*16+4,(Math.random()*2-1)*32000,true);v.setUint8(i*16+7,200)}return a})()),half:1,mid:[0,0,0],block:phone?.022:.014,spin:1};
  shapes.load=async name=>{if(shapes[name]!==undefined)return;shapes[name]=null;try{
    const j=await(await fetch(`blocks/${name}.json`)).json(),raw=Uint8Array.from(atob(j.data),c=>c.charCodeAt(0)),out=new Uint8Array(N*16),v=new DataView(raw.buffer),w=new DataView(out.buffer);
    for(let i=0;i<N;i++){const s=(i%j.count)*16,d=i*16;out.set(raw.subarray(s,s+16),d);  // the models are z-up, the page is y-up
      const y=v.getInt16(s+2,true),z=v.getInt16(s+4,true),ny=v.getInt8(s+9),nz=v.getInt8(s+10);w.setInt16(d+2,z,true);w.setInt16(d+4,-y,true);w.setInt8(d+9,nz);w.setInt8(d+10,-ny)}
    shapes[name]={buf:buf(out),half:j.half,mid:[j.mid[0],j.mid[2],-j.mid[1]],block:j.block*(N<j.count?Math.sqrt(j.count/N):1)*(phone?1.32:1.22),spin:0};wake()}catch(e){console.warn('could not load',name,e)}};
}
const point=(s,at)=>{gl.bindBuffer(gl.ARRAY_BUFFER,s.buf);const a=(i,n,k,nm,o)=>{gl.enableVertexAttribArray(at+i);gl.vertexAttribPointer(at+i,n,k,nm,16,o)};
  a(0,3,gl.SHORT,true,0);a(1,2,gl.UNSIGNED_BYTE,true,6);a(2,4,gl.BYTE,true,8);a(3,4,gl.UNSIGNED_BYTE,true,12)};
let vao;if(gl)vao=gl.createVertexArray();

// ---------- the story: which section shows what, and where ----------
let W=1,H=1,dpr=1;
const secs=[...document.querySelectorAll('[data-scene]')].map(el=>({el,name:el.dataset.scene}));
const day={amb:[.40,.43,.52],keyC:[.85,.78,.68],rim:[.42,.55,.8],dark:0}, warm={amb:[.46,.40,.36],keyC:[.95,.74,.5],rim:[.8,.45,.2],dark:0}, red={amb:[.4,.2,.2],keyC:[.8,.3,.2],rim:[1,.25,.1],dark:0}, night={amb:[.1,.05,.05],keyC:[0,0,0],rim:[0,0,0],dark:1}, sun={amb:[.50,.54,.62],keyC:[.70,.66,.58],rim:[.1,.1,.12],dark:0};
const SCENE={
  hero:p=>({shape:'monke',pose:'idle',light:day,x:phone?.5:.76,y:phone?.745:.60,s:phone?Math.min(H*.33,W*.62):Math.min(H*.66,W*.42),yaw:phone?0:-.16,pitch:.04,snow:[1,1,1]}),
  forest:p=>({shape:'monke',pose:'climb',light:day,x:phone?.5:.73,y:(phone?.70:.56)+mix(.10,-.08,p),s:phone?Math.min(H*.27,W*.56):Math.min(H*.56,W*.38),yaw:phone?-.35:-.45,pitch:.05,snow:[1,1,1]}),
  shop:(p,t)=>({shape:'monke',pose:'idle',light:warm,x:phone?.5:.68,y:phone?.63:.585,s:phone?Math.min(H*.25,W*.5):H*.37,yaw:Math.sin(t*.8)*.85,pitch:.10,snow:[1,.62,.3]}),
  portal:p=>({shape:'portal',light:red,x:.5,y:.485,s:Math.max(W,H*1.447)*.172*(1+p**2*3.8),yaw:0,pitch:0,snow:[1,.3,.1]}),
  horror:p=>{const g=smooth(clamp((p-.3)/.65));return{shape:'monster',light:night,run:g,x:phone?.5:.62,y:mix(phone?.42:.44,phone?.52:.60,g),s:mix(phone?.60:.80,phone?.95:1.45,g)*H,yaw:phone?0:mix(-.25,-.05,g),pitch:.04,snow:[1,.75,.5]}},
  team:p=>({shape:'monke',pose:'wave',light:warm,x:phone?.70:.80,y:phone?.17:.56,s:phone?H*.12:Math.min(H*.46,W*.25),yaw:phone?-.2:-.3,pitch:.03,snow:[1,.45,.15]}),
  end:(p,t)=>({shape:'map',light:sun,x:.5,y:phone?.76:.85,s:phone?W*.50:Math.min(W*.33,H*.46),yaw:t*.16,pitch:.62,snow:[1,1,1]}),
};
let mid=null,A=null,B=null,tr=1,next=null,cur=null,scene='hero',prog=0,want=[0,0],look=[0,0],lastPoint=-9,poseMix={idle:1,climb:0,wave:0},lamp=[0,0],lampTo=[0,0],soft=0,softGate=0,fall=0,drift=0,lastY=scrollY,streak=0,born=0;
let hand=[.5,.5],handTo=[.5,.5],handV=[0,0],handOn=0,blast=[0,0,0],spinYaw=0,spinV=0,tip=0,tipV=0,grab=null,hop=0,hopV=0;
const over=e=>cur&&scene!=='portal'&&Math.hypot(e.clientX-cur.x*W,(e.clientY-cur.y*H)*.8)<cur.s*(scene==='horror'?.42:.8);
const touched=()=>root.classList.add('touched');
addEventListener('pointermove',e=>{if(!e.isPrimary)return;want=[e.clientX/innerWidth,e.clientY/innerHeight];lastPoint=now();handTo=want.slice();
  if(grab){const dx=e.clientX-grab.x,dy=e.clientY-grab.y,s=Math.max(.008,now()-grab.t);spinYaw+=dx*.0085;spinV=mix(spinV,dx*.0085/s,.5);tip=clamp(tip+dy*.004,-.7,.7);grab={x:e.clientX,y:e.clientY,t:now(),far:grab.far+Math.abs(dx)+Math.abs(dy)};if(grab.far>12)touched()}
  else if(e.pointerType==='mouse')root.classList.toggle('grabby',!isCalm()&&!e.target.closest('a,button')&&over(e))},{passive:true});
addEventListener('pointerdown',e=>{if(!e.isPrimary)return;want=[e.clientX/innerWidth,e.clientY/innerHeight];lastPoint=now();handTo=want.slice();if(e.pointerType!=='mouse')hand=want.slice();
  if(isCalm()||e.button||e.target.closest('a,button')||!cur)return;
  if(over(e)||scene==='portal'){grab={x:e.clientX,y:e.clientY,t:now(),far:0,down:now()};root.classList.add('grabbing')}},{passive:true});
const drop=e=>{if(!grab)return;if(e.type==='pointerup'&&grab.far<12&&now()-grab.down<.5){blast=[e.clientX-W/2,H/2-e.clientY,clamp(cur.s*4.2,900,2600)];hopV=2.6;touched()}grab=null;root.classList.remove('grabbing');if(e.pointerType!=='mouse')lastPoint=-9};
addEventListener('pointerup',drop);addEventListener('pointercancel',drop);document.addEventListener('pointerleave',()=>lastPoint=-9);
addEventListener('mousedown',e=>{if(grab)e.preventDefault()});   // so grabbing him does not select the text

// Mouse-wheel scrolling glides instead of jumping. Touch and trackpads already glide by themselves.
let glide=null;const top_=()=>document.documentElement.scrollHeight-innerHeight;
addEventListener('wheel',e=>{if(isCalm()||e.ctrlKey||e.shiftKey||Math.abs(e.deltaX)>Math.abs(e.deltaY))return;const px=e.deltaY*(e.deltaMode===1?33:e.deltaMode===2?innerHeight:1);
  if(glide===null&&Math.abs(px)<40)return;e.preventDefault();glide={to:clamp((glide?glide.to:scrollY)+px,0,top_()),at:glide?glide.at:scrollY,v:glide?glide.v:0};wake()},{passive:false});
for(const n of['keydown','touchstart','mousedown'])addEventListener(n,()=>glide=null,{passive:true});
document.addEventListener('click',e=>{const a=e.target.closest('a[href^="#"]');if(!a||isCalm())return;const el=document.querySelector(a.getAttribute('href'));if(!el)return;e.preventDefault();glide={to:clamp(el.getBoundingClientRect().top+scrollY+(el.id==='top'?0:2),0,top_()),at:scrollY,v:0,slow:1};history.replaceState(null,'',a.getAttribute('href'));wake()});
const now=()=>performance.now()/1000;
const size=()=>{W=cv.clientWidth;H=cv.clientHeight;dpr=2*quality /* drawn at double size, then shrunk: smooth edges, square blocks */;cv.width=W*dpr;cv.height=H*dpr;if(gl)gl.viewport(0,0,cv.width,cv.height)};
const find=()=>{let best=secs[0],p=0;for(const s of secs){const b=s.el.getBoundingClientRect();if(b.top<=H*.5&&b.bottom>H*.5){best=s;p=clamp(-b.top/Math.max(1,b.height-H))}}if(best.name!==scene)soft=p;scene=best.name;prog=p};
const go=(name)=>{if(B===name){next=null;return}if(!shapes[name]){shapes.load(name);return}
  if(!B){A=B=name;tr=1;born=now();return}if(tr>=.999){A=B;B=name;tr=0;next=null}else next=name};
const lerpA=(a,b,k)=>a.map((v,i)=>mix(v,b[i],k));
let slow=0,quality=1;
let last=0,places={},queued=false;
const pin=$('#pin'),portal=$('#portal'),horror=$('#horror'),nav=$('#nav');
function frame(ms){
  queued=false;const calm=isCalm(),t=ms/1000,dt=Math.min(.05,t-last||.016);{const real=t-last;if(!calm&&last&&real<.25){slow=mix(slow,real,.03);if(slow>.024&&quality>.45&&t-born>3){quality*=.82;slow=.016;W=0}}}last=t;const T=calm?1.2:t;
  if(glide){const g=glide,w=g.slow?4.2:11;const acc=w*w*(g.to-g.at)-2*w*g.v;g.v+=acc*dt;g.at+=g.v*dt;scrollTo({top:g.at,behavior:'instant'});if(Math.abs(g.to-g.at)<.4&&Math.abs(g.v)<4)glide=null}
  if(cv.clientWidth!==W||cv.clientHeight!==H)size();
  {const was=scene;find();if(was!==scene&&(was==='shop'||scene==='shop')&&B==='monke'&&SCENE[scene](0,0).shape==='monke'&&tr>=1&&!isCalm()){A=B;tr=0}}nav.classList.toggle('on',scrollY>H*.55);
  // portal picture and wall light are ordinary page parts
  {const b=portal.getBoundingClientRect(),raw=clamp(-b.top/(b.height-H)),p=softGate=calm?raw:mix(softGate,raw,1-Math.exp(-dt*12)),st=portal.style;st.setProperty('--z',1+p**3*16);st.setProperty('--s',clamp((p-.44)/.09)*.8);st.setProperty('--r',p*420+T*50%360+'deg');st.setProperty('--k',1+clamp(p-.5)*2.4);st.setProperty('--d',clamp((p-.8)/.17));st.setProperty('--t',clamp(1-(p-.2)/.18))}
  soft=calm?prog:mix(soft,prog,1-Math.exp(-dt*7));
  const target=SCENE[scene](soft,T);go(target.shape);
  if(tr<1){tr=calm?1:Math.min(1,tr+dt/(next?.7:1.7));if(tr>=1&&next){A=B;B=next;next=null;tr=calm?1:0}}
  // ease the camera and lights towards this section
  const k=calm?1:1-Math.exp(-dt*(scene==='horror'||scene==='portal'?9:4.5));
  if(!cur)mid={...target};
  if(!cur)cur={x:target.x,y:target.y,s:target.s,yaw:target.yaw,pitch:target.pitch,snow:target.snow,...target.light};
  const spin=scene==='shop'||scene==='end';
  for(const n of['x','y','s','pitch','dark']){const to=n==='dark'?target.light.dark:target[n];mid[n]=calm||mid[n]===undefined?to:mix(mid[n],to,1-Math.exp(-dt*7));cur[n]=calm?to:mix(cur[n],mid[n],1-Math.exp(-dt*7))}
  for(const n of['amb','keyC','rim'])cur[n]=lerpA(cur[n],target.light[n],k);cur.snow=lerpA(cur.snow,target.snow,k);
  places[target.shape]={yaw:target.yaw,pitch:target.pitch,x:target.x,y:target.y,s:target.s};
  for(const n in poseMix)poseMix[n]=mix(poseMix[n],target.pose===n?1:0,calm?1:1-Math.exp(-dt*5));
  // hand, spin and hop
  if(!calm){const o=hand;hand=lerpA(hand,handTo,1-Math.exp(-dt*22));handV=lerpA(handV,[(hand[0]-o[0])*W/dt,(hand[1]-o[1])*H/dt],.35);{const go=grab||t-lastPoint>1.2?0:.10+.9*clamp(Math.hypot(...handV)/900);handOn=mix(handOn,go,1-Math.exp(-dt*(go>handOn?14:4)))}
    if(!grab){spinV*=Math.exp(-dt*1.6);spinYaw+=spinV*dt;if(scene!=='end'){const home=Math.round(spinYaw/6.2832)*6.2832;if(Math.abs(spinV)<2.2)spinV+=((home-spinYaw)*9-spinV*3)*dt}tipV+=(-tip*60-tipV*9)*dt;tip+=tipV*dt}
    else tipV=0;
    hopV+=(-hop*90-hopV*7)*dt;hop+=hopV*dt}
  else{spinYaw=tip=hop=0}
  // where the head and the light point
  const idle=t-lastPoint>3.5, px=idle||calm?.5+Math.sin(T*.55)*.32:want[0], py=idle||calm?.45+Math.sin(T*.83)*.18:want[1];
  look=lerpA(look,[clamp((px-cur.x)*1.5,-.9,.9),clamp((py-(cur.y-.12))*.9,-.45,.5)],calm?1:1-Math.exp(-dt*7));
  lampTo=scene==='horror'&&idle?[cur.x+Math.sin(T*.9)*.2,.36+Math.sin(T*1.31)*.2]:[px,py];lamp=lerpA(lamp,lampTo,calm?1:1-Math.exp(-dt*14));
  const R=clamp(Math.min(W*.42,H*.46),170,420);
  {const b=horror.getBoundingClientRect();if(b.top<H&&b.bottom>0){horror.style.setProperty('--x',lamp[0]*W+'px');horror.style.setProperty('--y',lamp[1]*H+'px');horror.style.setProperty('--R',R+'px')}}
  const vy=scrollY-lastY;lastY=scrollY;streak=mix(streak,clamp(Math.abs(vy)/60,0,1.2),.2);
  const ember=scene==='team'||scene==='portal'||scene==='horror';fall+=calm?0:dt*(ember?-34:58)+vy*.55;drift+=calm?0:dt*(ember?6:-16);
  if(!gl||!B){if(!calm&&gl)wake();return}
  // ---------- draw ----------
  gl.clearColor(0,0,0,0);gl.clear(gl.COLOR_BUFFER_BIT|gl.DEPTH_BUFFER_BIT);const D=H*2.7,lampPx=[(lamp[0]-.5)*W,(.5-lamp[1])*H,R,0];
  let P=POSE.idle(T);if(poseMix.climb>.01)P=blendPose(P,POSE.climb(T),poseMix.climb/(poseMix.idle+poseMix.climb+1e-6));if(poseMix.wave>.01)P=blendPose(P,POSE.wave(T),poseMix.wave);if(hop>.01)P=blendPose(P,{...P,hands:[[.36,.42,.1],[-.36,.42,.1]],hand:[[.2,1,.1],[-.2,1,.1]]},clamp(hop*5));
  const setup=(name,q)=>{const s=shapes[name],isM=name==='monke',pl=places[name]||cur,live=name===target.shape;let yaw=pl.yaw,pitch=live?cur.pitch:pl.pitch,roll=0,lift=0;
    if(!live&&name==='map')yaw=T*.16;
    if(live&&!spin){pl.live=mix(pl.live??yaw,yaw,1);}
    if(isM){cur.myaw=cur.myaw===undefined?yaw:mix(cur.myaw,yaw,k);yaw=cur.myaw+P.root[0];pitch+=P.root[1];roll=P.root[2];lift=P.lift}
    if(name!=='portal'){yaw+=spinYaw;pitch+=tip;if(isM)lift+=hop}
    const S=live?cur.s:pl.s,x=live?cur.x:pl.x,y=live?cur.y:pl.y;
    gl.uniformMatrix4fv(U1['B'+q],false,isM?monkeBones(P,[look[0]-(yaw-spinYaw)*.6,look[1]-pitch]):name==='monster'?monsterBones(target.run||0,look,calm?0:dt):REST);
    gl.uniformMatrix4fv(U1['R'+q],false,flat([rot(yaw,pitch,roll)]));q=q.toLowerCase();
    gl.uniform4f(U1['f'+q],s.half,S,s.block,s.spin);gl.uniform3fv(U1['m'+q],s.mid);gl.uniform3f(U1['o'+q],(x-.5)*W,(.5-y)*H+lift*S,0)};
  gl.useProgram(P1);gl.bindVertexArray(vao);point(shapes[A],0);point(shapes[B],4);gl.bindBuffer(gl.ARRAY_BUFFER,rndBuf);gl.enableVertexAttribArray(8);gl.vertexAttribPointer(8,4,gl.FLOAT,false,0,0);
  setup(A,'A');setup(B,'B');
  // first appearance: blow in from everywhere
  const intro=calm?1:clamp((t-born)/1.5),first=intro<1&&A===B;
  gl.uniform2f(U1.half_,W/2,H/2);gl.uniform1f(U1.t,first?.5+intro*.5:tr);gl.uniform1f(U1.time,T);gl.uniform1f(U1.D,D);gl.uniform1f(U1.dpr,dpr);gl.uniform1f(U1.burst,Math.max(W,H)*(first?.55:.36));gl.uniform1f(U1.grow,1);gl.uniform1f(U1.pop,first?smooth(intro):1);
  gl.uniform3fv(U1.key,norm([-.45,.75,.62]));gl.uniform3fv(U1.keyC,cur.keyC);gl.uniform3fv(U1.amb,cur.amb);gl.uniform3fv(U1.rim,cur.rim);gl.uniform4fv(U1.lamp,lampPx);gl.uniform1f(U1.dark,cur.dark);
  gl.uniform1f(U1.flick,calm?.7:(Math.sin(T*31)+Math.sin(T*47.3)>1.55?.25:.62+.12*Math.sin(T*9)));
  {const px=[(hand[0]-.5)*W,(.5-hand[1])*H],r=clamp(cur.s*.34,60,190);
    gl.uniform4f(U1.hand,px[0],px[1],r,calm?0:handOn*(scene==='horror'?.55:1));gl.uniform2f(U1.swipe,clamp(handV[0],-2600,2600),clamp(-handV[1],-2600,2600));gl.uniform4f(U1.blast,blast[0],blast[1],clamp(cur.s*.55,110,380),calm?0:blast[2]);blast[2]=0;gl.uniform1f(U1.dt,calm?0:Math.min(dt,.033))}
  gl.bindBuffer(gl.ARRAY_BUFFER,phys[flip2]);for(const[l,o]of[[9,0],[10,12]]){gl.enableVertexAttribArray(l);gl.vertexAttribPointer(l,3,gl.FLOAT,false,24,o)}gl.bindBuffer(gl.ARRAY_BUFFER,null);
  gl.bindTransformFeedback(gl.TRANSFORM_FEEDBACK,tf);gl.bindBufferBase(gl.TRANSFORM_FEEDBACK_BUFFER,0,phys[1-flip2]);gl.beginTransformFeedback(gl.POINTS);
  gl.drawArrays(gl.POINTS,0,N);gl.endTransformFeedback();gl.bindBufferBase(gl.TRANSFORM_FEEDBACK_BUFFER,0,null);gl.bindTransformFeedback(gl.TRANSFORM_FEEDBACK,null);flip2=1-flip2;
  gl.useProgram(P2);gl.bindVertexArray(vao2);gl.enable(gl.BLEND);gl.blendFunc(gl.ONE,gl.ONE_MINUS_SRC_ALPHA);gl.depthMask(false);
  gl.uniform2f(U2.half_,W/2,H/2);gl.uniform1f(U2.fall,fall+4e4);gl.uniform1f(U2.drift,drift+4e4);gl.uniform1f(U2.D,D);gl.uniform1f(U2.dpr,dpr);gl.uniform1f(U2.time,T);gl.uniform1f(U2.streak,streak);gl.uniform1f(U2.dark,cur.dark);gl.uniform3fv(U2.tint,cur.snow);gl.uniform4fv(U2.lamp,lampPx);
  gl.drawArrays(gl.POINTS,0,FL);gl.depthMask(true);gl.disable(gl.BLEND);gl.bindVertexArray(null);
  root.classList.add('ready');if(!calm)wake()}
function wake(){if(!queued){queued=true;requestAnimationFrame(frame)}}
addEventListener('scroll',wake,{passive:true});addEventListener('resize',wake);
if(gl){shapes.load('monke');const rest=()=>{['monster','map'].forEach(shapes.load);fetch('blocks/monster-moves.json').then(r=>r.json()).then(m=>{MOVES=m;wake()}).catch(()=>{})};addEventListener('load',()=>setTimeout(rest,600));cv.addEventListener('webglcontextlost',()=>root.classList.add('nogl'))}

// ---------- headings build themselves letter by letter ----------
const seen=new IntersectionObserver(es=>es.forEach(e=>{if(e.isIntersecting){e.target.classList.add('in');seen.unobserve(e.target)}}),{threshold:.4});
for(const h of document.querySelectorAll('h2')){const text=h.textContent;let i=0;h.setAttribute('aria-label',text);
  h.replaceChildren(...text.split(' ').flatMap((w,n)=>{const s=document.createElement('span');s.className='w';s.ariaHidden='true';for(const c of w){const l=document.createElement('i');l.textContent=c;l.style.setProperty('--i',i++);s.append(l)}return n?[' ',s]:[s]}));seen.observe(h)}

// ---------- the animation switch ----------
const sync=()=>{const c=isCalm();document.querySelectorAll('[data-motion]').forEach(b=>b.textContent=c?'Turn animation on':'Turn animation off');wake()};
document.querySelectorAll('[data-motion]').forEach(b=>b.addEventListener('click',()=>{const c=root.classList.toggle('calm');try{localStorage.setItem('monkex-motion',c?'off':'on')}catch{}born=now();sync()}));
size();sync();
}
