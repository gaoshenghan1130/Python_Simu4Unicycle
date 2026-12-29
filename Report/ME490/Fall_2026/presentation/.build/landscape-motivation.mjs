import sharp from'sharp';import fs from'node:fs/promises';import crypto from'node:crypto';import{pathToFileURL}from'node:url';import{PresentationFile,FileBlob}from'@oai/artifact-tool';
const root='/Users/gaoshenghan/Desktop/Matlab_Simu4Unicycle/Report/ME490/Fall_2026/presentation',orig='/Users/gaoshenghan/Library/CloudStorage/GoogleDrive-shenghan@umich.edu/我的云端硬盘/Unicycle_Umich/ME490_15slides_20261203.pptx',w='/tmp/me490-landscape-motivation';await fs.mkdir(w,{recursive:true});const src=w+'/source.pptx';await fs.copyFile(orig,src);const p=await PresentationFile.importPptx(await FileBlob.load(src));const rs=(await p.inspect({kind:'textbox',maxChars:300000})).ndjson.split('\n').filter(Boolean).map(JSON.parse).filter(x=>x.kind==='textbox');
function edit(i,start,value){const r=rs.find(r=>r.slideIndex===i&&r.text.startsWith(start));if(!r)throw Error(start);p.resolve(r.id).text=value;}


function tx(s,t,x,y,w,h,size=27,bold=false,col='#333333'){const a=s.shapes.add({geometry:'textbox',position:{left:x,top:y,width:w,height:h},fill:'none',line:{fill:'none',width:0}});a.text=t;a.text.style={fontFamily:'Gill Sans MT',fontSize:size,bold,color:col};a.text.insets=0;return a;}
function clear(i,t){const s=p.slides.items[i];for(const a of [...s.shapes.items])a.delete();for(const a of [...s.images.items])a.delete();tx(s,t,62,96,1150,80,t.length>58?36:40,true,'#FFFFFF');return s;}
async function pic(s,file,x,y,w,h){const d=await fs.readFile(file),m=await sharp(d).metadata(),k=Math.min(w/m.width,h/m.height);s.images.add({blob:d.buffer.slice(d.byteOffset,d.byteOffset+d.byteLength),contentType:file.endsWith('.gif')?'image/gif':'image/png',position:{left:x+(w-m.width*k)/2,top:y+(h-m.height*k)/2,width:m.width*k,height:m.height*k},fit:'contain',alt:file.split('/').at(-1)});}



const sl=clear(1,'Electric unicycles and autonomous balance');
await pic(sl,root+'/Prototype_Media/Motivation/landscape_euc.gif',55,260,570,321);
await pic(sl,root+'/Prototype_Media/Motivation/human_euc.gif',660,220,205,365);
tx(sl,'Electric unicycles in motion',60,205,550,36,29,true,'#4D1434');
tx(sl,'Electric unicycle',655,605,245,36,25,true,'#4D1434');
tx(sl,'Balance recovery\nthrough feedback',910,265,305,110,30,true,'#4D1434');
tx(sl,'How can a model\nguide recovery\nfrom disturbances?',910,450,305,130,28);
tx(sl,'Outdoor electric unicycle riding',60,605,570,35,24,true,'#4D1434');
tx(sl,'Clips: French Electric UniCycle Adventures, CC BY 3.0; Svetlov Artem, CC BY 4.0. Edited excerpts.',60,655,1140,28,18,false,'#777777');
for(const slide of p.slides.items)slide.speakerNotes.text='';
const bb=await p.export({slide:sl,format:'png',scale:.8});await fs.writeFile(w+'/preview.png',new Uint8Array(await bb.arrayBuffer()));
const can=root+'/.build/landscape-motivation-candidate.pptx';await(await PresentationFile.exportPptx(p)).save(can);const skill='/Users/gaoshenghan/.codex/plugins/cache/openai-primary-runtime/presentations/26.1026.10807/skills/presentations';const{finalizePresentation}=await import(pathToFileURL(skill+'/container_tools/artifact_tool_utils.mjs').href);await finalizePresentation({workspaceDir:root,candidatePath:can,finalPath:root+'/output/ME490_LandscapeMotivation_v2_Checked.pptx',pythonExecutable:'/Users/gaoshenghan/.cache/codex-runtimes/codex-primary-runtime/dependencies/python/bin/python3',integrityValidatorPath:skill+'/container_tools/inspect_presentation_package_integrity.py',layoutValidatorPath:skill+'/container_tools/inspect_presentation_layout_geometry.py',layoutArgs:['--expected-slide-size-emu','12192000,6858000','--validate-heading-fit'],explicitTotalSlideCount:17,requiredNativeTableOwnerSlides:[],requiredNativeChartOwnerSlides:[],fontPolicy:{basis:'reference',families:['Gill Sans MT'],referencePath:src,referenceSha256:crypto.createHash('sha256').update(await fs.readFile(src)).digest('hex')},verifyArtifactToolImport:true,receiptPath:root+'/.build/landscape-motivation-v3-check.json'});
