import {expect, it} from 'vitest';
import {RollTriggers} from '../candidates/rollTriggers';

const neutral = {left:0, right:0, tracked:true, ready:true, grip:false, claw:false, stop:false};

it.each([-1,1] as const)('requires neutral then 150 ms of exclusive hold for direction %i', direction=>{
  const control=new RollTriggers();
  const held={...neutral, left:direction===-1?1:0, right:direction===1?1:0};
  expect(control.sample(held,0)).toBe(0);
  control.sample(neutral,20);
  for(let t=40;t<190;t+=25)expect(control.sample(held,t)).toBe(0);
  expect(control.sample(held,190)).toBe(direction);
  expect(control.sample({...held,ready:false},210)).toBe(direction);
  expect(control.sample(neutral,230)).toBe(0);
});

it.each([{left:1,right:1},{left:0,right:1},{tracked:false},{grip:true},{claw:true},{stop:true},
         {right:Number.NaN},{left:1.1}])('conflict requires a new neutral, %o', conflict=>{
  const control=new RollTriggers();
  const held={...neutral,left:1};
  control.sample(neutral,0);
  for(let t=25;t<175;t+=25)control.sample(held,t);
  expect(control.sample(held,175)).toBe(-1);
  expect(control.sample({...held,...conflict},190)).toBe(0);
  for(let t=210;t<550;t+=20)expect(control.sample(held,t)).toBe(0);
});

it('a lost frame interval or reset cannot resume a held trigger',()=>{
  const control=new RollTriggers();
  const held={...neutral,right:1};
  control.sample(neutral,0);
  control.sample(held,30);
  expect(control.sample(held,230)).toBe(0);
  control.sample(neutral,250);
  for(let t=270;t<420;t+=30)control.sample(held,t);
  control.reset();
  expect(control.sample(held,430)).toBe(0);
});
