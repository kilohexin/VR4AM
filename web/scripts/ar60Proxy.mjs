import {isIPv4} from 'node:net';
import {networkInterfaces} from 'node:os';
import {preview,loadConfigFromFile} from 'vite';
import {fileURLToPath} from 'node:url';
import {resolve} from 'node:path';
import {execFileSync} from 'node:child_process';
import {X509Certificate} from 'node:crypto';
import https from 'node:https';
import assert from 'node:assert/strict';
const dir=fileURLToPath(new URL('../..',import.meta.url));
const live=process.argv[2]==='--lab';
const lan=live?process.argv[3]:'127.0.0.1';
assert(isIPv4(lan));
const checked=execFileSync(resolve(dir,'.venv/Scripts/python.exe'),[
  resolve(dir,'scripts/check_ar60_release.py'),...(live?['--release-id']:[])
],{encoding:'utf8',windowsHide:true}).trim();
if(live){
  assert.equal(process.argv.length,4);
  assert(!lan.startsWith('127.') && lan!=='0.0.0.0');
  assert(Object.values(networkInterfaces()).flat().some(ip=>!ip.internal && ip.address===lan));
  const response=await fetch('http://127.0.0.1:8769/control/identity',{redirect:'error',signal:AbortSignal.timeout(2000)});
  assert(response.ok);
  const id=await response.json();
  assert.match(checked,/^[0-9a-f]{64}$/);
  assert.equal(id.ar60_release_id,checked,'AR60 网页与运行中的后端版本不匹配');
  assert(id.lead_profile==='ar60-spatial-smooth-v1' && id.side_lead_mm===60 && id.translation_lead_mm===60 && id.kinematics_subscription===false && id.plan_period_ms===100);
  assert(id.return_monitor_after_receipt_ms===200 && id.confirmed_stop_regrip_radps===0.02);
  assert(!id.latched_fault && !id.control_fault && !id.session_owned);
}else assert.equal(process.argv.length,2);
const host=live?lan:'127.0.0.1';
const port=live?8446:0;
const pwsh='pwsh.exe';
const pair=JSON.parse(execFileSync(pwsh,['-NoProfile','-NonInteractive','-Command',`
$ErrorActionPreference='Stop'
$rsa=[Security.Cryptography.RSA]::Create(2048)
$r=[Security.Cryptography.X509Certificates.CertificateRequest]::new('CN=${lan}',$rsa,[Security.Cryptography.HashAlgorithmName]::SHA256,[Security.Cryptography.RSASignaturePadding]::Pkcs1)
$s=[Security.Cryptography.X509Certificates.SubjectAlternativeNameBuilder]::new()
$s.AddIpAddress([ipaddress]'${lan}')
if ('${lan}' -ne '127.0.0.1') { $s.AddIpAddress([ipaddress]'127.0.0.1') }
$r.CertificateExtensions.Add($s.Build())
$r.CertificateExtensions.Add([Security.Cryptography.X509Certificates.X509BasicConstraintsExtension]::new($false,$false,0,$true))
$oids=[Security.Cryptography.OidCollection]::new()
[void]$oids.Add([Security.Cryptography.Oid]::new('1.3.6.1.5.5.7.3.1'))
$r.CertificateExtensions.Add([Security.Cryptography.X509Certificates.X509EnhancedKeyUsageExtension]::new($oids,$false))
$c=$r.CreateSelfSigned([DateTimeOffset]::UtcNow.AddHours(-1),[DateTimeOffset]::UtcNow.AddDays(2))
@{key=$rsa.ExportPkcs8PrivateKeyPem();cert=$c.ExportCertificatePem()} | ConvertTo-Json -Compress
`],{encoding:'utf8',windowsHide:true}));
const cert=new X509Certificate(pair.cert);
assert.equal(cert.checkIP(lan),lan);
process.chdir(resolve(dir,'web'));
const ipTLS={name:'lab-ip-tls',enforce:'post',configResolved(c){
 assert.equal(c.preview.proxy['/teleop/real/ws/v1/teleop'].target,live?'http://127.0.0.1:8769':'http://127.0.0.1:1');
 c.preview.https={key:pair.key,cert:pair.cert};
}};
const {config}=await loadConfigFromFile({command:'serve',mode:'production',isPreview:true},resolve('vite.teleop.config.ts'),process.cwd(),'error',undefined,'runner');
if(!live) for(const proxy of Object.values(config.preview.proxy))proxy.target='http://127.0.0.1:1';
const server=await preview({...config,configFile:false,plugins:[...config.plugins.filter(p=>p.name!=='vite:basic-ssl'),ipTLS],
 build:{outDir:resolve(dir,'web/dist')},preview:{...config.preview,host,port,strictPort:true,open:false,
   headers:{'Cache-Control':'no-store'}}});
const s=server.httpServer;
const log=(...v)=>console.log(new Date().toISOString(),...v);
s.on('connection',c=>log('TCP',c.remoteAddress));
s.on('tlsClientError',(e,c)=>log('tls-error',c?.remoteAddress,e.code));
s.on('secureConnection',c=>log('TLS',c.remoteAddress,c.getProtocol()));
s.prependListener('request',(q,r)=>{const who=q.socket.remoteAddress;const p=q.url.split('?')[0].slice(0,80);r.on('finish',()=>log('HTTP',who,p,r.statusCode));});
s.prependListener('upgrade',q=>log('WS',q.socket.remoteAddress));
log('listening',s.address(),cert.fingerprint256);
const req=https.get({host,port:s.address().port,ca:pair.cert,agent:false,timeout:4000,path:'/'},res=>{
 assert.equal(res.statusCode,200);res.resume();res.on('end',()=>{log('verified');if(!live)server.close();});
});
req.on('timeout',()=>req.destroy(new Error('timeout')));
