import fs from 'node:fs/promises';
import crypto from 'node:crypto';
import {pathToFileURL} from 'node:url';
import {PresentationFile,FileBlob} from '@oai/artifact-tool';
const root='/Users/gaoshenghan/Desktop/Matlab_Simu4Unicycle/Report/ME490/Fall_2026/presentation';
const orig='/Users/gaoshenghan/Library/CloudStorage/GoogleDrive-shenghan@umich.edu/我的云端硬盘/Unicycle_Umich/ME490_NotesRevised_20261207.pptx';
const w='/tmp/me490-numbering-dec10';
await fs.mkdir(w,{recursive:true});
const src=w+'/source.pptx';await fs.copyFile(orig,src);
const p=await PresentationFile.importPptx(await FileBlob.load(src));
console.log('slides',p.slides.items.length);
for(let i=0;i<p.slides.items.length;i++){
 const s=p.slides.items[i];
 if([0,7,16,19].includes(i)) {const b=await p.export({slide:s,format:'png',scale:.7});await fs.writeFile(w+'/before-'+(i+1)+'.png',new Uint8Array(await b.arrayBuffer()));}
 const a=s.shapes.add({geometry:'textbox',name:'Slide number',position:{left:1222,top:686,width:36,height:26},fill:'none',line:{fill:'none',width:0}});
 a.text=String(i+1);a.text.style={fontFamily:'Gill Sans MT',fontSize:18,color:'#4D1434',alignment:'right'};a.text.insets=0;
 const b=await p.export({slide:s,format:'png',scale:.7});await fs.writeFile(w+'/after-'+(i+1)+'.png',new Uint8Array(await b.arrayBuffer()));
}
const can=w+'/candidate.pptx';await(await PresentationFile.exportPptx(p)).save(can);
const skill='/Users/gaoshenghan/.codex/plugins/cache/openai-primary-runtime/presentations/26.1123.11515/skills/presentations';
const{finalizePresentation}=await import(pathToFileURL(skill+'/container_tools/artifact_tool_utils.mjs').href);
await finalizePresentation({workspaceDir:w,candidatePath:can,finalPath:w+'/output/numbered.pptx',pythonExecutable:'/Users/gaoshenghan/.cache/codex-runtimes/codex-primary-runtime/dependencies/python/bin/python3',integrityValidatorPath:skill+'/container_tools/inspect_presentation_package_integrity.py',layoutValidatorPath:skill+'/container_tools/inspect_presentation_layout_geometry.py',layoutArgs:['--expected-slide-size-emu','12192000,6858000','--validate-heading-fit'],explicitTotalSlideCount:p.slides.items.length,requiredNativeTableOwnerSlides:[],requiredNativeChartOwnerSlides:[],fontPolicy:{basis:'reference',families:['Gill Sans MT'],referencePath:src,referenceSha256:crypto.createHash('sha256').update(await fs.readFile(src)).digest('hex')},verifyArtifactToolImport:true,receiptPath:w+'/.build/check.json'});
console.log('DONE',w);
