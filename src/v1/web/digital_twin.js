// Original Qt geometry, interleaved as xyz, normal, material and belt UV.
async function twin(){
 const canvas=document.querySelector('canvas'),g=canvas.getContext('webgl2',{antialias:true});
 if(!g)throw Error('WebGL 2 unavailable');
 const [m,mesh]=await Promise.all([fetch('model.json').then(r=>r.json()),fetch('mesh.bin').then(r=>r.arrayBuffer())]);
 const program=g.createProgram();
 for(const [type,src] of [[g.VERTEX_SHADER,m.vert],[g.FRAGMENT_SHADER,m.frag]]){
  const shader=g.createShader(type);g.shaderSource(shader,src);g.compileShader(shader);
  if(!g.getShaderParameter(shader,g.COMPILE_STATUS))throw Error(g.getShaderInfoLog(shader));
  g.attachShader(program,shader);
 }
 g.linkProgram(program);
 if(!g.getProgramParameter(program,g.LINK_STATUS))throw Error(g.getProgramInfoLog(program));
 g.useProgram(program);g.enable(g.DEPTH_TEST);
 g.bindBuffer(g.ARRAY_BUFFER,g.createBuffer());g.bufferData(g.ARRAY_BUFFER,mesh,g.STATIC_DRAW);
 [3,3,4,2].forEach((n,i)=>{g.enableVertexAttribArray(i);g.vertexAttribPointer(i,n,g.FLOAT,false,48,[0,12,24,40][i])});
 const u=Object.fromEntries('part view eye pose phase faultParts warnParts pulse'.split(' ').map(k=>[k,g.getUniformLocation(program,k)]));
 let yaw,pitch,zoom,drag,last=0;
 const phase=[0,0,0,0];
 const reset=()=>{yaw=.85;pitch=.44;zoom=1};
 reset();document.querySelector('#home').onclick=reset;
 canvas.onpointerdown=e=>{canvas.setPointerCapture(e.pointerId);drag=[e.clientX,e.clientY]};
 canvas.onlostpointercapture=()=>drag=null;
 canvas.onpointermove=e=>{
  if(drag){yaw-=(e.clientX-drag[0])*.01;pitch+=(e.clientY-drag[1])*.01;drag=[e.clientX,e.clientY]}
 };
 canvas.onwheel=e=>{e.preventDefault();zoom*=Math.exp(-.001*e.deltaY)};
 canvas.onkeydown=e=>{
  const action={ArrowLeft:()=>yaw-=.12,ArrowRight:()=>yaw+=.12,ArrowUp:()=>pitch+=.1,ArrowDown:()=>pitch-=.1,'+':()=>zoom*=1.1,'-':()=>zoom/=1.1}[e.key];
  if(action){e.preventDefault();action()}
 };
 function draw(i,y=0,z=0,a=0){
  const c=Math.cos(a),s=Math.sin(a);
  g.uniformMatrix4fv(u.part,false,[1,0,0,0,0,c,s,0,0,-s,c,0,0,y,z,1]);
  g.drawArrays(g.TRIANGLES,m.counts[i],m.counts[i+1]-m.counts[i]);
 }
 function frame(now){
  requestAnimationFrame(frame);
  if(now-last<32)return;
  const dt=Math.min(.1,(now-last)/1000);last=now;
  const w=canvas.clientWidth,h=canvas.clientHeight;
  if(!w||!h)return;
  if(canvas.width!==w||canvas.height!==h){canvas.width=w;canvas.height=h}
  g.viewport(0,0,w,h);g.clearColor(.91,.94,.97,1);g.clear(g.COLOR_BUFFER_BIT|g.DEPTH_BUFFER_BIT);
  pitch=Math.max(.07,Math.min(1.56,pitch));zoom=Math.max(.6,Math.min(2.3,zoom));
  const c=Math.cos(yaw),s=Math.sin(yaw),p=Math.sin(pitch),q=Math.cos(pitch);
  const x=zoom/Math.max(2.04,1.64*w/h),y=x*w/h;
  g.uniformMatrix4fv(u.view,false,[c*x,-s*p*y,-s*q/10,0,s*x,c*p*y,c*q/10,0,0,q*y,-p/10,0,-s*.2*x,-(.2*c*p+.66*q)*y,0,1]);
  g.uniform3f(u.eye,7*s*q,-7*c*q,7*p+.66);
  const t=window.snapshot||{},rpm=t.rpm||[0,0];
  [rpm[0]/80,rpm[1]/80,-.008*t.conveyor_rpm,-.00733*t.elevator_rpm].forEach((v,i)=>phase[i]+=dt*(v||0));
  g.uniform4fv(u.phase,phase);g.uniform3fv(u.pose,t.pose||[0,0,0]);
  let faults=0,warnings=0;
  for(const d of t.diagnostics||[]){
   const bit=1<<({left_track:1,right_track:2,conveyor:3,elevator:4,actuator:6}[d.part]||5);
   if(d.severity==='fault')faults|=bit;else warnings|=bit;
  }
  g.uniform1i(u.faultParts,faults);g.uniform1i(u.warnParts,warnings);g.uniform1f(u.pulse,.5+.5*Math.sin(now*.006));
  const [dy,dz]=m.start.map((v,i)=>v+(m.offset[i]-v)*(t.actuator_pos??.3));
  draw(0);draw(1,dy,dz);draw(2);
  for(let i=0;i<8;i++){
   const k=Math.floor(800*((phase[3]+.1)/m.loop+i/8));
   const [b,e,a]=m.poses[(k%800+800)%800];draw(3,b+dy,e+dz,a);
  }
 }
 requestAnimationFrame(frame);
}
twin().catch(e=>{document.querySelector('#hint').textContent='3D unavailable · '+e.message});
