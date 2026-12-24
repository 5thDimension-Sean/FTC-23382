import * as T from 'three';
import {OrbitControls} from 'three/addons/controls/OrbitControls.js';
import {X,Z,table,aim,flight,unpack} from './physics.js';
const $=id=>document.getElementById(id),val=id=>+$(id).value;
const sliders=[
 ['distance','Range',36,90,.5,48,' in'],['rpm','Flywheel',1100,2100,1,1524,' TPS'],
 ['angle','Launch angle',55,82,.1,70.5,'°'],['height','Release height',8,16,.1,10.5,' in'],
 ['strafe','Strafe',-50,50,1,0,' in/s'],['forward','Approach',-40,40,1,0,' in/s']];
for(const [i,[id,label,min,max,step,v]] of sliders.entries()){
 $(i<4?'ranges':'movement').insertAdjacentHTML('beforeend','<label><span class="row">'+label+'<output id="'+id+'Out"></output></span><input id="'+id+'" type="range" min="'+min+'" max="'+max+'" step="'+step+'" value="'+v+'"></label>');
}
const match=[[48,1460],[60,1480],[70,1600],[80,1753.076923],[83,1790]];
function old(d){
 const i=match.findIndex(a=>a[0]>=d);
 if(i<0||d<48)return '';
 if(i===0)return 1460;
 const [x,p]=match[i-1],[y,q]=match[i];return Math.round(p+(q-p)*(d-x)/(y-x))
}
const csv=['range_in,model_tps,flight_s,match_baseline_tps,speed_fit'];
for(const [d,p,t] of table){
 const fit=p>=1470&&p<=1620?'In band':'Extended';
 csv.push([d,p,t,old(d),fit].join(','));
 $('rows').insertAdjacentHTML('beforeend','<tr id="r'+d+'"><td>'+d+'</td><td>'+p+'</td><td>'+(old(d)||'—')+'</td><td>'+t.toFixed(4)+'</td><td>'+fit+'</td></tr>');
}
$('csv').onclick=()=>{const a=document.createElement('a');a.href='data:text/csv;charset=utf-8,'+encodeURIComponent(csv.join('\n'));a.download='Hive-v1.csv';a.click()};
async function start(){
 const root=$('scene'),scene=new T.Scene(),camera=new T.PerspectiveCamera(42,1,.2,800);
 const renderer=new T.WebGLRenderer({alpha:true,antialias:true});
 renderer.setPixelRatio(Math.min(devicePixelRatio,1.75));root.append(renderer.domElement);
 const controls=new OrbitControls(camera,renderer.domElement);
 controls.minDistance=7;controls.maxDistance=300;controls.maxPolarAngle=Math.PI*.55;
 const robot=new T.Group(),turret=new T.Group(),walls=new T.Group();robot.add(turret);scene.add(robot,walls);
 const raw=await new Response(new Blob([Uint8Array.from(atob(cad),s=>s.charCodeAt(0))]).stream().pipeThrough(new DecompressionStream('gzip'))).arrayBuffer();
 unpack(raw,(tag,color,V,I)=>{
  const g=new T.BufferGeometry();g.setAttribute('position',new T.BufferAttribute(V,3));g.setIndex(new T.BufferAttribute(I,1));
  const glass=tag.endsWith('Glass'),body=tag==='robot'||tag==='turret';
  const mat=new T.MeshStandardMaterial({color,roughness:.72,metalness:.14,flatShading:true,side:T.DoubleSide,transparent:glass,opacity:glass?.2:1,depthWrite:!glass});
  const mesh=new T.Mesh(g,mat);(body?(tag==='robot'?robot:turret):tag==='wall'?walls:scene).add(mesh);
 });
 const plane=new T.Mesh(new T.PlaneGeometry(192,192),new T.MeshStandardMaterial({color:0x283848,roughness:1}));
 plane.rotation.x=-Math.PI/2;plane.position.set(0,-.08,24);scene.add(plane);
 const grid=new T.GridHelper(192,8,0x506780,0x506780);grid.position.z=24;scene.add(grid);
 const light=new T.DirectionalLight(0xfff3df,2.35);light.position.set(-70,110,50);
 scene.add(new T.HemisphereLight(0xe2f2ff,0xabb6d8,1.9),light);
 const ball=new T.Mesh(new T.SphereGeometry(1.4,36,20),new T.MeshStandardMaterial({color:0xffc617,emissive:0x996600}));scene.add(ball);
 const path=new T.Mesh(undefined,new T.MeshBasicMaterial({color:0xffcb43}));scene.add(path);
 const end=new T.Mesh(new T.SphereGeometry(.78,20,12),new T.MeshBasicMaterial());scene.add(end);
 let shot,side,forward,d,progress=0,play=false,prev=0,view='orbit',dirty=true;
 const render=()=>{dirty=true};controls.addEventListener('change',render);
 function frame(){
  const z=Z+d/2,y=Math.max(30,shot.apex*.47),r=Math.max(shot.apex*1.04,(d+24)/camera.aspect*.83,68);
  controls.target.set(X,y,z);
  if(view==='bot'){controls.target.set(X,6,Z+d);camera.position.set(X-28,20,Z+d-22)}
  else if(view==='rim'){controls.target.set(X,57,Z);camera.position.set(X-29,65,Z+25)}
  else if(view==='top'){controls.target.set(X,0,z);camera.position.set(X-1,Math.max(125,r*1.25),z+.001)}
  else if(view==='side')camera.position.set(X-r*1.48,y,z);
  else camera.position.set(X-r*1.34,y+r*.33,z+r*.39);
  controls.update();render();
 }
 for(const name of ['orbit','side','rim','top','bot'])$(name).onclick=()=>{view=name;document.querySelector('nav .on').classList.remove('on');$(name).classList.add('on');frame()};
 function position(){
  const t=progress*shot.time;
  robot.position.set(X-side*t,0,Z+d-forward*t);ball.position.copy(shot.position(t));
  $('clock').textContent=t.toFixed(3)+' s';$('time').value=progress*1000;render();
 }
 function toggle(flag){play=flag;$('play').textContent=play?'Ⅱ Pause':'▶ Launch';prev=performance.now()}
 function update(){
  toggle(false);progress=0;d=val('distance');side=val('strafe');forward=val('forward');
  const on=$('lead').checked,sol=aim(d,on?side:0,on?forward:0),yaw=sol?.yaw||0;
  if($('auto').checked&&sol)$('rpm').value=sol.tps;
  const p=val('rpm'),a=val('angle'),h=val('height');
  for(const [id,,,,,,unit] of sliders)$(id+'Out').textContent=val(id)+unit;
  shot=flight(d,p,a,h,side,forward,yaw);
  robot.rotation.y=Math.PI;turret.rotation.y=yaw;walls.visible=d<=49;
  const pts=Array.from({length:101},(_,i)=>shot.position(shot.time*i/100));
  path.geometry.dispose();path.geometry=new T.TubeGeometry(new T.CatmullRomCurve3(pts),100,.155,7,false);
  end.position.copy(shot.point);end.material.color.set(shot.status==='Clear entry'?0x57efca:0xff7657);
  $('status').textContent=shot.status+'  ·  '+shot.time.toFixed(3)+' s';
  $('status').style.color=shot.status==='Clear entry'?'#65e3c3':'#ff987e';
  const count=samples.filter(([nom,speed,deg])=>flight(d,p*speed/(nom*.00356134),a+deg-70.5,h,side,forward,yaw).status==='Clear entry').length;
  const stats=[['Exit speed',(p*.00356134).toFixed(2)+' m/s'],['Apex',shot.apex.toFixed(1)+' in'],['Aim offset',(yaw*180/Math.PI).toFixed(1)+'°'],['Spread cleared',count+' / 14']];
  $('stats').innerHTML=stats.map(([k,v])=>'<div><small>'+k+'</small><div class="value">'+v+'</div></div>').join('');
  $('note').textContent=[!sol?'Outside lead table. Holding TPS with no aim correction.':'',p<1470||p>1620?'Speed extrapolated.':'',d>49?'Extended test lane.':'',a!==70.5||h!==10.5?'Table stays at nominal geometry.':''].join(' ');
  for(const [r] of table)$('r'+r).classList.toggle('active',r===d);
  position();
 }
 for(const [id] of sliders)$(id).oninput=()=>{if(id==='rpm')$('auto').checked=false;update();if(view!=='rim'&&['distance','rpm','angle'].includes(id))frame()};
 $('auto').onchange=$('lead').onchange=update;
 function reset(range){
  for(const [id,,,,,v] of sliders)$(id).value=v;
  $('distance').value=range;$('auto').checked=$('lead').checked=true;update();$('orbit').click();
 }
 $('reset').onclick=()=>reset(48);
 for(const [d] of table)$('r'+d).onclick=()=>{reset(d);root.scrollIntoView({block:'nearest'})};
 $('play').onclick=()=>{if(progress>=1)progress=0;toggle(!play)};
 $('time').oninput=()=>{toggle(false);progress=val('time')/1000;position()};
 function loop(now){
  if(play){progress=Math.min(1,progress+Math.max(0,now-prev)*.001*val('rate')/shot.time);prev=now;position();if(progress>=1)toggle(false)}
  if(dirty){renderer.render(scene,camera);dirty=false}requestAnimationFrame(loop)
 }
 update();
 new ResizeObserver(()=>{renderer.setSize(root.clientWidth,root.clientHeight,false);camera.aspect=root.clientWidth/root.clientHeight;camera.updateProjectionMatrix();frame()}).observe(root);
 requestAnimationFrame(loop)
}
start().catch(e=>{$('status').textContent='3D unavailable • '+e.message;console.error(e)});
