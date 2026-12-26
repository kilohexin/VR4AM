// The build installs this suite in the V1.1 stage only, never against V1.0.
import {it,expect} from 'vitest';
import {readControllers} from '../src/xr/controllerInput';
import {FinitePositionInput} from '../src/ui/finitePositionInput';
import {FiniteXRInput} from '../src/xr/finiteInput';
import {isFinitePositionInputMessage} from '../src/protocol/messages';

function rig(){
 let now=0;
 const wire:any[]=[],claw:any[]=[];
 const position=new FinitePositionInput(m=>wire.push(m),()=>{});
 position.reset('xr-finite-controller',2);
 const xr=new FiniteXRInput(position,m=>claw.push(m),()=>{},()=>now);
 const source=(handedness:string,value:number)=>({handedness,gripSpace:{},gamepad:{buttons:[{value}],axes:[]},profiles:[]});
 const frame={getPose:()=>({transform:{position:{x:0,y:1,z:-.4},orientation:{x:0,y:0,z:0,w:1}}})};
 const tick=(l=0,r=0,tracked=true,d:-1|0|1=0,grip=false)=>{
  now+=20;
  xr.update({backend:'LEBAI_DOCKER',mode:'ARMED',robot_state:'IDLE',manual_input_ready:true,
    gripper:.5,finite_position:{generation:2,policy:'finite_position_docker',grasp_pose:'side',
    vr_enabled:true,arm_sweep:true,phase:'ready'}} as any,now);
  const pair=readControllers(frame as any,{} as any,[source('left',l),source('right',r)] as any);
  xr.leftTrigger(pair.left.trigger!,tracked,false);
  xr.holdClaw(d,now,tracked);
  xr.apply({v:1,type:'vr_frame',session_id:'quest',seq:now,client_mono_ms:now,tracking_valid:true,
      visibility:'visible',right:{p:[0,1,-.4],q:[0,0,0,1],trigger:pair.right.trigger,grip}},
      {p:[0,1.5,0],q:[0,0,0,1]});
 };
 tick();
 return {wire,claw,tick};
}

it.each([-1,1])('uses signed wrist and cancels without rearming after tracking loss %i',sign=>{
 const {wire,tick}=rig();
 const press=(tracked=true)=>tick(sign<0?1:0,sign>0?1:0,tracked);
 for(let i=0;i<12;i++)press();
 expect(wire.length).toBeGreaterThan(0);
 expect(wire.every(m=>isFinitePositionInputMessage(m)&&m.spin===sign)).toBe(true);
 press(false);
 expect(wire.at(-1).kind).toBe('release');
 const count=wire.length;
 for(let i=0;i<12;i++)press();
 expect(wire.length).toBe(count);
});
it('both triggers and grip conflict do not submit motion',()=>{
 const {tick,wire}=rig();
 for(let i=0;i<20;i++)tick(1,1);
 tick();
 for(let i=0;i<20;i++)tick(1,0,true,0,true);
 expect(wire).toEqual([]);
});
it('X/Y preview cancels on lost tracking and commits once on a genuine release',()=>{
 const {tick,claw}=rig();
 for(let i=0;i<15;i++)tick(0,0,true,1);
 tick(0,0,false);
 tick();
 expect(claw).toEqual([]);
 for(let i=0;i<15;i++)tick(0,0,true,-1);
 expect(claw).toEqual([]);
 tick();tick();tick();
 expect(claw).toHaveLength(1);
});
