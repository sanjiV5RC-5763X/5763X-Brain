// Headless controller tests. Rendering calls are no-ops here.
const assert=require('node:assert/strict'),fs=require('node:fs'),vm=require('node:vm');
const dir=process.argv[2];
const html=fs.readFileSync('5763X-Simulator.html','utf8');
const elements={}, labels=[];
const context=new Proxy({fillText(s){labels.push(s)}},{get:(o,k)=>o[k]||(()=>{})});
function element(){return {
  style:{},appendChild(){},setAttribute(){},getContext(){return context},
  click(){if(this.onclick)this.onclick()}
}}
let now=0;
const scope={assert,console,labels,document:{
  querySelector:s=>{assert(s==='canvas'||html.includes('id="'+s.slice(1)+'"'));return elements[s]??=element()},
  createElement:element
},performance:{now:()=>now},advanceTime:d=>now+=d,setInterval:()=>{},
source:fs.readFileSync('include/auton_code.hpp','utf8'),
expected:fs.readFileSync(dir+'/frames.tsv','utf8').trim().split('\n'),
exportHeader:s=>fs.writeFileSync(dir+'/auton_code.hpp',s)};
vm.runInNewContext(html.split('<script>')[1].split('</script>')[0]+`
assert.equal(original,source);
assert.equal(page,0);assert.equal(selected,-1);
let checked=0;
for(const line of expected){
  const [i,ms,x,y,a,k,msg,px,py]=line.split('\\t');
  const f=model.routes[+i].frames.at(+ms/50);
  for(let [actual,want] of [[f[0],x],[f[1],y],[f[2],a],[f[3],k],[f[6],px],[f[7],py]]){
    assert(Math.abs(actual-Number(want))<1e-6, line+' got '+JSON.stringify(f));
  }
  assert.equal(f[5],msg);
  checked++;
}
assert.equal(model.routes.reduce((n,r)=>n+r.frames.length,0),checked);
console.log('PASS Browser and C++ agree on '+checked+' frames across all six routines.');
for(let i=0;i<6;i++){
 tabs[0].click();picks[i].click();assert(id===i&&playing&&frame===0);
 actions[1].click();assert(blue[i]);actions[0].click();assert(!blue[i]);actions[2].click();assert(selected===i);
 advanceTime(400);tick();assert(frame===8);tabs[2].click();assert(id===i&&selected===i&&frame===8);
 play.click();advanceTime(500);tick();assert(!playing&&frame===8);
 timeline.value=3;timeline.oninput();assert(frame===3);play.click();advanceTime(20000);tick();
 assert.equal(frame,currentFrames().length-1);assert(!playing);
 tabs[1].click();advanceTime(510);tick();tabs[0].click();assert(selected===i&&!blue[i]&&!picks[i].hidden);
}
tabs[1].click();labels.length=0;$('#example').click();
assert(labels.includes('P3')&&labels.includes('P4')&&labels.includes('Solo motor'));
labels.length=0;prev.click();assert(labels.includes('LEFT DRIVE')&&labels.includes('CASCADE'));
$('#example').click();tabs[0].click();picks[0].click();
for(const bad of ['drive(0)','turn(90,0)','leftSwing(90,90,90)','drive(12) turn(90)','ramp(24,40,-6)','drive(12,100,true)','lift(100,999)','bad()']){
 entry.value=bad;entry.oninput();assert($('#save').disabled,bad);
}
entry.value='drive(36, 110), turn(90), drive(-7)';entry.oninput();
assert(!$('#save').disabled);
assert(Math.abs(currentFrames().at(frame)[6]+7)<1e-6&&Math.abs(currentFrames().at(frame)[7]-36)<1e-6);
assert.equal(selected,5);
const header=writeHeader(model.routes), roundtrip=readHeader(header);
for(let i=0;i<6;i++)assert.equal(makeRoute(roundtrip[i]).frames.length,model.routes[i].frames.length);
exportHeader(header);
$('#reset').click();assert.equal(entry.value,saved[0].body);
console.log('PASS Editing, invalid input, header export, reimport, solo motors, playback, selection and tabs.');
`,scope);
