import {Triangle,Vector3} from 'three';
import parts from './parts.json';
export const X=-12.74,Z=15.18,H=58.6,G=386.09,R=1.4,K=.00356134/.0254;
export const distances=[36,40,44,48,52,56,60,64,68,70,72,76,80,83,86,90];
export const table=distances.map(d=>{
 const a=70.5*Math.PI/180,t=Math.sqrt(2*(d*Math.tan(a)-H+10.5)/G);
 return [d,Math.round(d/(t*Math.cos(a)*K)),+t.toFixed(4)];
});
export function lookup(d){
 if(d<36||d>90)return null;
 const i=Math.max(1,table.findIndex(r=>r[0]>=d)),a=table[i-1],b=table[i];
 return a.map((v,j)=>v+(b[j]-v)*(d-a[0])/(b[0]-a[0]));
}
export function aim(d,side,forward){
 // Find the intercept with a constant velocity pivot, including the effect of motion on flight time.
 if(Math.hypot(side,forward)<1)side=forward=0;
 const gap=r=>Math.hypot(d-forward*lookup(r)[2],side*lookup(r)[2])-r;
 let l=36,h=90;
 if(gap(l)<0||gap(h)>0)return null;
 for(let i=0;i<30;i++){const m=(l+h)/2;if(gap(m)>0)l=m;else h=m}
 const [range,tps,t]=lookup(side===0&&forward===0?d:(l+h)/2);
 return {range,tps:Math.round(tps),t,yaw:Math.atan2(-side*t,d-forward*t)};
}
const bins=new Map(),key=(x,y,z)=>x+128*y+16384*z;
export function unpack(raw,draw){
 const data=new DataView(raw);let offset=0;
 for(const [tag,color,n,m] of parts){
  const V=new Float32Array(n*3),I=new Uint32Array(m);
  for(let j=0;j<V.length;j++,offset+=2)V[j]=data.getInt16(offset,true)/300;
  for(let j=0;j<m;j++,offset+=4)I[j]=data.getUint32(offset,true);
  draw(tag,color,V,I);
  if(!tag.startsWith('target'))continue;
  const point=i=>new Vector3().fromArray(V,3*I[i]);
  for(let i=0;i<m;i+=3){
   const a=point(i),b=point(i+1),c=point(i+2),tri=new Triangle(a,b,c);
   const lo=a.clone().min(b).min(c).addScalar(-R).multiplyScalar(.25).floor();
   const hi=a.clone().max(b).max(c).addScalar(R).multiplyScalar(.25).floor();
   for(let x=lo.x;x<=hi.x;x++)for(let y=lo.y;y<=hi.y;y++)for(let z=lo.z;z<=hi.z;z++){
    const k=key(x,y,z);if(!bins.has(k))bins.set(k,[]);bins.get(k).push(tri);
   }
  }
 }
 if(offset!==raw.byteLength)throw Error('CAD bundle size mismatch');
}
const nearest=new Vector3();
function hit(p){
 const cell=bins.get(key(Math.floor(p.x/4),Math.floor(p.y/4),Math.floor(p.z/4)));
 return cell?.some(tri=>tri.closestPointToPoint(p,nearest).distanceToSquared(p)<=R*R);
}
export function flight(d,tps,angle,height,side=0,forward=0,yaw=0){
 const rad=angle*Math.PI/180,speed=K*tps,v=speed*Math.cos(rad),up=speed*Math.sin(rad);
 const vx=side+v*Math.sin(yaw),vz=forward+v*Math.cos(yaw);
 const position=t=>new Vector3(X-vx*t,height+up*t-G*t*t/2,Z+d-vz*t);
 const apex=height+up*up/(2*G);
 const result=(status,time)=>({status,time,apex,position,point:position(time)});
 let entered=false;
 for(let j=0;j<=4000;j++){
  const t=j*.0005,p=position(t),depth=(p.z-Z)*.866+(p.y-H)*.5;
  if(p.y<R)return result('Miss',t);
  if(p.z>23||p.y>69||p.y<43||Math.abs(p.x-X)>13)continue;
  if(hit(p))return result('Contact',t);
  if(Math.abs(depth)<.12 && Math.abs(p.x-X)<10 && p.y>51 && p.y<66 && up-G*t<0)entered=true;
  if(entered&&depth<-R)return result('Clear entry',t);
 }
 return result('Miss',2);
}
