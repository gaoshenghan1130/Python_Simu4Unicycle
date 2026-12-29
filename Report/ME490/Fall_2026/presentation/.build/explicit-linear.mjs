import sharp from'sharp';import fs from'node:fs/promises';import crypto from'node:crypto';import{pathToFileURL}from'node:url';import{PresentationFile,FileBlob}from'@oai/artifact-tool';
const root='/Users/gaoshenghan/Desktop/Matlab_Simu4Unicycle/Report/ME490/Fall_2026/presentation',orig='/Users/gaoshenghan/Library/CloudStorage/GoogleDrive-shenghan@umich.edu/我的云端硬盘/Unicycle_Umich/ME490_15slides_20261203.pptx',w='/tmp/me490-explicit-linear';await fs.mkdir(w,{recursive:true});const src=w+'/source.pptx';await fs.copyFile(orig,src);const p=await PresentationFile.importPptx(await FileBlob.load(src));const rs=(await p.inspect({kind:'textbox',maxChars:300000})).ndjson.split('\n').filter(Boolean).map(JSON.parse).filter(x=>x.kind==='textbox');
function edit(i,start,value){const r=rs.find(r=>r.slideIndex===i&&r.text.startsWith(start));if(!r)throw Error(start);p.resolve(r.id).text=value;}


function tx(s,t,x,y,w,h,size=27,bold=false,col='#333333'){const a=s.shapes.add({geometry:'textbox',position:{left:x,top:y,width:w,height:h},fill:'none',line:{fill:'none',width:0}});a.text=t;a.text.style={fontFamily:'Gill Sans MT',fontSize:size,bold,color:col};a.text.insets=0;return a;}
function clear(i,t){const s=p.slides.items[i];for(const a of [...s.shapes.items])a.delete();for(const a of [...s.images.items])a.delete();tx(s,t,62,96,1150,80,t.length>58?36:40,true,'#FFFFFF');return s;}
async function pic(s,file,x,y,w,h){const d=await fs.readFile(file),m=await sharp(d).metadata(),k=Math.min(w/m.width,h/m.height);s.images.add({blob:d.buffer.slice(d.byteOffset,d.byteOffset+d.byteLength),contentType:file.endsWith('.gif')?'image/gif':'image/png',position:{left:x+(w-m.width*k)/2,top:y+(h-m.height*k)/2,width:m.width*k,height:m.height*k},fit:'contain',alt:file.split('/').at(-1)});}



const eq=root+'/LaTeX_Equations/Explicit_Linear/',old=root+'/LaTeX_Equations/Gabor_Story/';
const lin=clear(4,'Linearized equations of motion');
await pic(lin,old+'workpoint.png',65,205,1140,55);
await pic(lin,eq+'full.png',65,280,1140,310);
await pic(lin,old+'latconstants.png',65,610,1140,48);
await pic(lin,eq+'lonconst.png',65,665,1140,34);
const sep=clear(5,'Lateral and longitudinal dynamics');
tx(sep,'Lateral motion',60,220,630,40,30,true,'#4D1434');tx(sep,'Longitudinal motion',775,220,440,40,30,true,'#0068B5');
await pic(sep,eq+'lat.png',55,285,685,290);await pic(sep,eq+'lon.png',775,285,440,240);await pic(sep,eq+'lonconst.png',775,550,440,60);
tx(sep,'Input: lateral force F',60,610,660,40,26,true,'#4D1434');tx(sep,'Input: wheel torque M₂',775,620,440,40,26,true,'#0068B5');
tx(sep,'No cross-coupling at first order about upright straight rolling.',60,675,1150,35,26,true,'#4D1434');
const lat=p.slides.items[6];for(const im of [...lat.images.items])if(im.position.top>=300&&im.position.top<550)im.delete();await pic(lat,eq+'lat.png',60,325,1150,220);
const exp=p.slides.items[15];for(const im of [...exp.images.items])if(im.position.left<900)im.delete();await pic(exp,root+'/Prototype_Media/Nov28/launch_descent.gif',55,230,850,420);
for(const slide of p.slides.items)slide.speakerNotes.text='';
for(const i of [4,5,6,15]){const bb=await p.export({slide:p.slides.items[i],format:'png',scale:.8});await fs.writeFile(w+'/'+i+'.png',new Uint8Array(await bb.arrayBuffer()));}
const can=root+'/.build/explicit-linear-candidate.pptx';await(await PresentationFile.exportPptx(p)).save(can);const skill='/Users/gaoshenghan/.codex/plugins/cache/openai-primary-runtime/presentations/26.1026.10807/skills/presentations';const{finalizePresentation}=await import(pathToFileURL(skill+'/container_tools/artifact_tool_utils.mjs').href);await finalizePresentation({workspaceDir:root,candidatePath:can,finalPath:root+'/output/ME490_ExplicitLinear_Checked.pptx',pythonExecutable:'/Users/gaoshenghan/.cache/codex-runtimes/codex-primary-runtime/dependencies/python/bin/python3',integrityValidatorPath:skill+'/container_tools/inspect_presentation_package_integrity.py',layoutValidatorPath:skill+'/container_tools/inspect_presentation_layout_geometry.py',layoutArgs:['--expected-slide-size-emu','12192000,6858000','--validate-heading-fit'],explicitTotalSlideCount:17,requiredNativeTableOwnerSlides:[],requiredNativeChartOwnerSlides:[],fontPolicy:{basis:'reference',families:['Gill Sans MT'],referencePath:src,referenceSha256:crypto.createHash('sha256').update(await fs.readFile(src)).digest('hex')},verifyArtifactToolImport:true,receiptPath:root+'/.build/explicit-linear-v3-check.json'});
