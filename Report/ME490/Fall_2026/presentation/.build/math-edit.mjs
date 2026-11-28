import fs from 'node:fs/promises';
import crypto from 'node:crypto';
import {execFileSync} from 'node:child_process';
import {pathToFileURL} from 'node:url';
import {PresentationFile,FileBlob} from '@oai/artifact-tool';
const root='/Users/gaoshenghan/Desktop/Matlab_Simu4Unicycle/Report/ME490/Fall_2026/presentation';
const source=root+'/ME490_before_math.pptx';
const original='/Users/gaoshenghan/Library/CloudStorage/GoogleDrive-shenghan@umich.edu/我的云端硬盘/Unicycle_Umich/ME490.pptx';
await fs.copyFile(original,source);
const p=await PresentationFile.importPptx(await FileBlob.load(source));
const inspection=(await p.inspect({kind:'textbox',maxChars:100000})).ndjson.split('\n').filter(Boolean).map(x=>JSON.parse(x)).filter(x=>x.kind==='textbox');
const manifest=JSON.parse(await fs.readFile(root+'/.build/equations/manifest.json','utf8'));
function find(slide,part){const a=inspection.filter(a=>a.slideIndex===slide-1 && a.text.startsWith(part));if(a.length!==1)throw Error('Expected exact match '+slide+' '+part);return p.resolve(a[0].id);}
for(const m of manifest){
 const s=p.slides.items[m.slide-1];
 if(m.match)find(m.slide,m.match).delete();
 let pos={left:m.x,top:m.y,width:m.width,height:m.height};
 if(m.name==='drift')pos={...pos,top:287,height:Math.min(30,pos.height),width:pos.width*Math.min(1,30/pos.height)};
 const b=await fs.readFile(root+'/.build/equations/'+m.name+'.png');
 s.images.add({blob:b.buffer.slice(b.byteOffset,b.byteOffset+b.byteLength),contentType:'image/png',position:pos,fit:'contain',alt:'LaTeX equation: '+m.formula});
 s.speakerNotes.append('\nEquation source: '+m.formula);
}
const sheet=find(10,'Finite lean requires');sheet.text='Nonlinear equilibrium sheet';sheet.position={left:785,top:567,width:430,height:60};
const drift=find(17,'Rod motion and finite lean');drift.text='Rod motion and finite lean introduce nonlinear corrections.';drift.position={left:70,top:250,width:1120,height:33};
const s12=p.slides.items[11];const sh=s12.shapes.add({geometry:'textbox',position:{left:730,top:259,width:470,height:45},fill:'none',line:{fill:'none',width:0}});sh.text='Four controllable directions';sh.text.style={fontFamily:'Gill Sans MT',fontSize:26,color:'#333333'};sh.text.insets=0;
await fs.mkdir(root+'/.build/math-preview',{recursive:true});
for(let i=0;i<p.slides.items.length;i++){
 const b=await p.export({slide:p.slides.items[i],format:'png',scale:1});await fs.writeFile(root+'/.build/math-preview/'+(i+1)+'.png',new Uint8Array(await b.arrayBuffer()));
}
const candidate=root+'/.build/math-candidate.pptx';await(await PresentationFile.exportPptx(p)).save(candidate);
const python='/Users/gaoshenghan/.cache/codex-runtimes/codex-primary-runtime/dependencies/python/bin/python3';
execFileSync(python,[root+'/.build/preserve_chart.py',source,candidate]);
const skill='/Users/gaoshenghan/.codex/plugins/cache/openai-primary-runtime/presentations/26.1026.10807/skills/presentations';
const {finalizePresentation}=await import(pathToFileURL(skill+'/container_tools/artifact_tool_utils.mjs').href);
const r=await finalizePresentation({workspaceDir:root,candidatePath:candidate,finalPath:root+'/output/ME490_LaTeX_Equations_v2.pptx',pythonExecutable:python,integrityValidatorPath:skill+'/container_tools/inspect_presentation_package_integrity.py',layoutValidatorPath:skill+'/container_tools/inspect_presentation_layout_geometry.py',layoutArgs:['--expected-slide-size-emu','12192000,6858000','--validate-heading-fit','--require-native-table-slide','15'],explicitTotalSlideCount:19,requiredNativeTableOwnerSlides:[15],requiredNativeChartOwnerSlides:[13],fontPolicy:{basis:'reference',families:['Gill Sans MT'],referencePath:source,referenceSha256:crypto.createHash('sha256').update(await fs.readFile(source)).digest('hex')},verifyArtifactToolImport:true,receiptPath:root+'/.build/math-validation.json'});
console.log(r.finalPath);
