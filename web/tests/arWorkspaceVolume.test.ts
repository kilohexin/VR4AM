import {expect,it} from 'vitest';
import {buildArSweepVolume} from '../src/scenes/arWorkspaceVolume';

const bounds={min_m:[-.75,-.35,-.05],max_m:[.35,.35,.25]};
const radius=.65;
const sweep=Array.from({length:65},(_,i)=>{
 const angle=Math.PI*i/64+Math.PI/2;
 return [radius*Math.cos(angle),radius*Math.sin(angle)];
});
sweep.push([0,0]);

it('clips a swept sector to the TCP box and extrudes it in GLB coordinates',()=>{
 const geometry=buildArSweepVolume({...bounds,sweep_xy_m:sweep})!;
 expect(geometry).not.toBeNull();
 geometry.computeBoundingBox();
 const {min,max}=geometry.boundingBox!;
 expect(min.x).toBeCloseTo(-radius);
 expect(max.x).toBeCloseTo(0);
 expect(min.y).toBeCloseTo(-.05);
 expect(max.y).toBeCloseTo(.25);
 expect(min.z).toBeCloseTo(-.35);
 expect(max.z).toBeCloseTo(.35);
 const positions=geometry.attributes.position;
 let caps=0;
 for(let i=0;i<positions.count;i++){
  const x=positions.getX(i),y=positions.getY(i),z=positions.getZ(i);
  expect(x).toBeLessThanOrEqual(1e-7);
  expect(Math.hypot(x,z)).toBeLessThanOrEqual(radius+1e-7);
  expect(Math.abs(z)).toBeLessThanOrEqual(.35+1e-7);
  if(Math.abs(y-.25)<1e-7)caps++;
 }
 expect(caps).toBeGreaterThan(0);
});

it('omits invented geometry when the sector is absent, invalid or misses the box',()=>{
 expect(buildArSweepVolume(bounds)).toBeNull();
 expect(buildArSweepVolume({...bounds,sweep_xy_m:[[0,0],[NaN,0],[0,1]]})).toBeNull();
 expect(buildArSweepVolume({min_m:[.1,-.3,0],max_m:[.5,.3,.3],sweep_xy_m:sweep})).toBeNull();
});

it('keeps a clipped concave sector closed without adding internal walls',()=>{
 const outline=[[-.8,-.4],[.2,-.4],[.2,-.2],[-.2,-.2],[-.2,.2],[.2,.2],[.2,.4],[-.8,.4]];
 const geometry=buildArSweepVolume({min_m:[-.6,-.3,0],max_m:[0,.3,.2],sweep_xy_m:outline})!;
 expect(geometry).not.toBeNull();
 const points=geometry.attributes.position;
 const edges=new Map<string,number>();
 const key=(i:number)=>[points.getX(i),points.getY(i),points.getZ(i)].map(x=>Math.round(x*1e6)).join(',');
 for(let i=0;i<points.count;i+=3){
  const triangle=[key(i),key(i+1),key(i+2)];
  expect(new Set(triangle).size).toBe(3);
  for(let j=0;j<3;j++){
   const edge=[triangle[j],triangle[(j+1)%3]].sort().join(';');
   edges.set(edge,(edges.get(edge)??0)+1);
  }
 }
 expect([...edges.values()].every(n=>n===2)).toBe(true);
});
