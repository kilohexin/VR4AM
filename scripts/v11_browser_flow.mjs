// Fresh test browser only. Never route to a lab address or a product port.
import {homedir} from 'node:os';
import {resolve} from 'node:path';
import {pathToFileURL} from 'node:url';
import assert from 'node:assert/strict';
const {chromium}=await import(pathToFileURL(resolve(homedir(),
  '.cache/codex-runtimes/codex-primary-runtime/dependencies/node/node_modules/playwright/index.mjs')));
const port=Number(process.argv[2]);
assert(Number.isInteger(port)&&port>1024&&port<65536&&![8446,8769].includes(port));
const url='https://127.0.0.1:'+port;
const browser=await chromium.launch({channel:'msedge',headless:true,args:[
  '--disable-background-networking','--no-proxy-server','--enable-unsafe-swiftshader',
  '--host-resolver-rules=MAP * ~NOTFOUND, EXCLUDE 127.0.0.1']});
try {
  const ctx=await browser.newContext({ignoreHTTPSErrors:true,serviceWorkers:'block'});
  await ctx.route('**/*',r=>r.request().url().startsWith(url+'/')?r.continue():r.abort());
  await ctx.addInitScript(()=>{
    if(!navigator.xr)Object.defineProperty(navigator,'xr',{value:{isSessionSupported:async()=>false}});
  });
  let page=await ctx.newPage();
  for(let i=0;i<6;i++){
    page.setDefaultTimeout(7000);
    if(i%3===1)await page.reload();
    else await page.goto(url+'/?mode=real');
    await page.getByRole('button',{name:'连接真机',exact:true}).click();
    await page.locator('.entry-status[data-connected=true]').waitFor();
    const cookie=(await ctx.cookies(url)).find(c=>c.name==='__Host-vr4arm-run');
    assert(cookie?.httpOnly&&cookie.secure&&cookie.sameSite==='Strict','missing run cookie');
    const status=await page.evaluate(async()=>{
      const path='/teleop/real/control/sweep-settings';
      const {acceleration_radps2,motion_scale,joint_speed_radps}=await (await fetch(path)).json();
      return (await fetch(path,{method:'PUT',headers:{'Content-Type':'application/json'},
        body:JSON.stringify({acceleration_radps2,motion_scale,joint_speed_radps})})).status;
    });
    assert.equal(status,200);
    console.log('mock web connection',i+1,'state + settings OK');
    if(i%3===1){
      await page.close();
      page=await ctx.newPage();
    }else if(i!==2)await page.getByRole('button',{name:'断开真机',exact:true}).click();
  }
  const finished=await page.evaluate(async()=>{
    // Close while a state reply can still be in transit. No control messages.
    for(let seq=1;seq<=20;seq++){
      await new Promise(r=>setTimeout(r,120));
      await new Promise((resolve,reject)=>{
        const socket=new WebSocket('wss://'+location.host+'/teleop/real/ws/v1/teleop?control=operator');
        const timer=setTimeout(()=>reject(new Error('state timeout '+seq)),1500);
        socket.onopen=()=>socket.send(JSON.stringify({v:1,type:'vr_frame',session_id:'desktop-test',
          seq,client_mono_ms:seq,tracking_valid:true,visibility:'visible',
          right:{p:[0,0,0],q:[0,0,0,1],grip:false,trigger:0}}));
        socket.onmessage=evt=>{
          const msg=JSON.parse(evt.data);
          if(msg.type==='connection_rejected')reject(new Error(msg.reason));
          else setTimeout(()=>socket.close(),seq%3===0?20:0);
        };
        socket.onclose=e=>{clearTimeout(timer);if(!e.wasClean)reject(new Error('non-clean '+seq));else resolve()};
      });
    }
    return 20;
  });
  console.log('neutral socket turnovers',finished);
}finally{await browser.close()}
