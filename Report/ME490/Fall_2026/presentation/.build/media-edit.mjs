import fs from 'node:fs/promises';
import crypto from 'node:crypto';
import {execFileSync} from 'node:child_process';
import {pathToFileURL} from 'node:url';
import {PresentationFile,FileBlob} from '@oai/artifact-tool';
const root='/Users/gaoshenghan/Desktop/Matlab_Simu4Unicycle/Report/ME490/Fall_2026/presentation';
const dir=root+'/.build/user-media';
const original='/Users/gaoshenghan/Library/CloudStorage/GoogleDrive-shenghan@umich.edu/我的云端硬盘/Unicycle_Umich/ME490.pptx';
const source=root+'/ME490_before_own_media.pptx';await fs.copyFile(original,source);
const p=await PresentationFile.importPptx(await FileBlob.load(source));
if(p.slides.items.length!==19)throw Error('Unexpected source slide count');
const mechanism=p.slides.items[3],hardware=p.slides.items[7];
function text(s,t,x,y,w,h,size=27,bold=false,color='#333333'){
 const a=s.shapes.add({geometry:'textbox',position:{left:x,top:y,width:w,height:h},fill:'none',line:{fill:'none',width:0},name:t.slice(0,60)});a.text=t;a.text.style={fontFamily:'Gill Sans MT',fontSize:size,bold,color};a.text.insets=0;return a;
}
async function image(s,file,position,alt){const b=await fs.readFile(file);s.images.add({blob:b.buffer.slice(b.byteOffset,b.byteOffset+b.byteLength),contentType:file.endsWith('.gif')?'image/gif':'image/jpeg',position,fit:'contain',alt});}
p.slides.insert({after:mechanism,layout:'仅标题'});const photo=p.slides.items[4];
text(photo,'Our moving mass unicycle',62,96,1150,80,40,true,'#FFFFFF');
await image(photo,dir+'/image15.jpg',{left:55,top:220,width:560,height:420},'Front view of the project unicycle and transparent launcher from the SURE poster');
await image(photo,'/var/folders/3j/1msv2w4n0g7gwhjd8jm1tv640000gn/T/codex-clipboard-1cfe8eef-0b1c-4eff-ac07-750654bd2ef4.jpg',{left:660,top:220,width:560,height:420},'User supplied close-up showing the lateral moving rod and attached masses');
text(photo,'Prototype and launcher',60,656,550,38,25,true,'#4D1434');
text(photo,'Lateral moving mass assembly',665,656,550,38,25,true,'#4D1434');
photo.speakerNotes.text='Sources: Front-view photograph extracted unchanged from ppt/media/image15.jpg in the user supplied SUREposter_Unicycle_30x40 (1).pptx. Second photograph is the user attachment codex-clipboard-1cfe8eef-0b1c-4eff-ac07-750654bd2ef4.jpg. These are photographs of the project hardware. They illustrate the platform and actuator assembly without asserting a measured mass or exact match to the nominal simulation parameter set. Suggested narration: The first view shows the full prototype in its launcher. The close-up shows how the lateral rod carries the moving mass on either side of the wheel.';
p.slides.insert({after:hardware,layout:'仅标题'});const trial=p.slides.items[9];
text(trial,'Prototype launch trials',62,96,1150,80,40,true,'#FFFFFF');
text(trial,'Selected footage from earlier hardware testing',70,217,1120,50,29,true,'#4D1434');
await image(trial,dir+'/controller-trial.gif',{left:55,top:285,width:560,height:315},'Animated excerpt from the July controller trial with the project launcher');
await image(trial,dir+'/august-trial.gif',{left:660,top:285,width:560,height:315},'Animated excerpt of an August launch and balance attempt');
text(trial,'Controller trial in July 2026',60,615,555,38,25,true,'#4D1434');
text(trial,'Launch attempt in August 2026',665,615,555,38,25,true,'#4D1434');
text(trial,'Full-model manifold control still requires dedicated hardware validation.',70,672,1140,33,23);
trial.speakerNotes.text='User-provided experimental video sources in the Unicycle_Umich folder. Left: Experiment-2026 7 24/cpController7-26.MOV, excerpt 0.0 to 6.8 s. Right: Experiment-2026 8 9/IMG_4038.MOV, excerpt 137.5 to 145.0 s. GIF conversion: 12 fps, 640 px width, original timing preserved, no audio, continuous looping. Clips show earlier launch/controller attempts and are included as hardware-development context. The July footage predates the report semester. No controller comparison, successful autonomous balance, quantified recovery, or full-model manifold-controller experimental validation is inferred from these clips.';
await fs.mkdir(root+'/.build/media-preview',{recursive:true});
for(let i=0;i<p.slides.items.length;i++){
 const b=await p.export({slide:p.slides.items[i],format:'png',scale:1});await fs.writeFile(root+'/.build/media-preview/'+(i+1)+'.png',new Uint8Array(await b.arrayBuffer()));
}
const candidate=root+'/.build/media-candidate.pptx';await(await PresentationFile.exportPptx(p)).save(candidate);
const python='/Users/gaoshenghan/.cache/codex-runtimes/codex-primary-runtime/dependencies/python/bin/python3';
execFileSync(python,[root+'/.build/preserve_chart.py',source,candidate]);
const skill='/Users/gaoshenghan/.codex/plugins/cache/openai-primary-runtime/presentations/26.1026.10807/skills/presentations';
const {finalizePresentation}=await import(pathToFileURL(skill+'/container_tools/artifact_tool_utils.mjs').href);
const r=await finalizePresentation({workspaceDir:root,candidatePath:candidate,finalPath:root+'/output/ME490_Own_Prototype_Media.pptx',pythonExecutable:python,integrityValidatorPath:skill+'/container_tools/inspect_presentation_package_integrity.py',layoutValidatorPath:skill+'/container_tools/inspect_presentation_layout_geometry.py',layoutArgs:['--expected-slide-size-emu','12192000,6858000','--validate-heading-fit','--require-native-table-slide','17'],explicitTotalSlideCount:21,requiredNativeTableOwnerSlides:[17],requiredNativeChartOwnerSlides:[15],fontPolicy:{basis:'reference',families:['Gill Sans MT'],referencePath:source,referenceSha256:crypto.createHash('sha256').update(await fs.readFile(source)).digest('hex')},verifyArtifactToolImport:true,receiptPath:root+'/.build/media-validation.json'});
console.log(r.finalPath);
