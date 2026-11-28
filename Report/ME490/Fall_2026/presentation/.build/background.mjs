import fs from 'node:fs/promises';
import crypto from 'node:crypto';
import {pathToFileURL} from 'node:url';
import {PresentationFile,FileBlob} from '@oai/artifact-tool';
const root='/Users/gaoshenghan/Desktop/Matlab_Simu4Unicycle/Report/ME490/Fall_2026/presentation';
const input='/Users/gaoshenghan/Library/CloudStorage/GoogleDrive-shenghan@umich.edu/我的云端硬盘/Unicycle_Umich/ME490.pptx';
const backup=root+'/ME490_before_background.pptx';await fs.copyFile(input,backup);
const p=await PresentationFile.importPptx(await FileBlob.load(input));
p.slides.insert({after:p.slides.items[0],layout:'仅标题'});
const s=p.slides.items[1];
function text(t,x,y,w,h,size=27,bold=false,color='#333333'){
 const a=s.shapes.add({geometry:'textbox',position:{left:x,top:y,width:w,height:h},fill:'none',line:{fill:'none',width:0},name:t.slice(0,60)});a.text=t;a.text.style={fontFamily:'Gill Sans MT',fontSize:size,bold,color};a.text.insets=0;return a;
}
text('Why study robotic unicycles?',62,96,1150,80,40,true,'#FFFFFF');
text('A platform for balance control',70,225,495,45,30,true,'#4D1434');
text('A robotic unicycle provides a compact platform for studying unstable motion. A single ground contact requires continuous feedback to maintain balance.',70,285,490,155,27);
text('Our research focus',70,470,500,45,30,true,'#4D1434');
text('How can the dynamics model guide controller design so that the controller ultimately balances the physical unicycle?',70,535,490,125,28,true,'#4D1434');
const bytes=await fs.readFile(root+'/.build/unicycle.gif');
s.images.add({blob:bytes.buffer.slice(bytes.byteOffset,bytes.byteOffset+bytes.byteLength),contentType:'image/gif',fit:'contain',position:{left:600,top:275,width:610,height:343.8},alt:'Mini Wheelbot demonstrating balance recovery after a disturbance'});
text('Mini Wheelbot disturbance recovery',620,630,585,30,23,true,'#4D1434');
text('Hose, Weisgerber and Trimpe, ICRA 2025',620,675,590,26,18,false,'#666666');
s.speakerNotes.text='Research motivation: A dynamic unicycle is a compact platform for nonlinear balance control with limited actuation. Our central question is how to use the dynamics model to select compatible targets and design a controller that can ultimately control the physical unicycle. Current evidence includes modeling and simulation, while hardware validation remains outstanding.\nAnimation: Mini Wheelbot disturbance.gif, official project https://github.com/wheelbot/Mini-Wheelbot/blob/main/imgs/disturbance.gif . Reference: Henrik Hose, Jan Weisgerber and Sebastian Trimpe, The Mini Wheelbot: A Testbed for Learning-based Balancing, Flips, and Articulated Driving, ICRA 2025, https://arxiv.org/abs/2502.04582 . Animation embedded unchanged. Mini Wheelbot uses reaction-wheel actuation and is a background example, not our moving-mass robot or our experimental result.\nSuggested spoken introduction: A unicycle is interesting because it has to balance and move at the same time with only one wheel touching the ground. Our research asks how to start from its dynamics model, identify the motions we can control, and design a controller that eventually works on the real robot.';
const focus=p.slides.items[2];
for(const sh of focus.shapes.items){const value=sh.text?.toString?.()??''; if(value.includes('Main contribution'))sh.text='Model to controller to hardware'; if(value.includes('A geometric framework for selecting'))sh.text='Use model structure to design feedback, then validate physical balancing.';}
focus.speakerNotes.append('\nResearch focus: Model-based controller design is the central thread. Equilibrium geometry and controllability select targets, simulation tests feedback and constraints, and future experiments assess physical control.');
await fs.mkdir(root+'/.build/background-preview',{recursive:true});
for(let i=0;i<p.slides.items.length;i++){
 const b=await p.export({slide:p.slides.items[i],format:'png',scale:1});await fs.writeFile(root+'/.build/background-preview/'+(i+1)+'.png',new Uint8Array(await b.arrayBuffer()));
}
const candidate=root+'/.build/background-candidate.pptx'; await(await PresentationFile.exportPptx(p)).save(candidate);
const skill='/Users/gaoshenghan/.codex/plugins/cache/openai-primary-runtime/presentations/26.1026.10807/skills/presentations';
const {finalizePresentation}=await import(pathToFileURL(skill+'/container_tools/artifact_tool_utils.mjs').href);
const result=await finalizePresentation({workspaceDir:root,candidatePath:candidate,finalPath:root+'/output/ME490_With_Background.pptx',pythonExecutable:'/Users/gaoshenghan/.cache/codex-runtimes/codex-primary-runtime/dependencies/python/bin/python3',integrityValidatorPath:skill+'/container_tools/inspect_presentation_package_integrity.py',layoutValidatorPath:skill+'/container_tools/inspect_presentation_layout_geometry.py',layoutArgs:['--expected-slide-size-emu','12192000,6858000','--validate-heading-fit','--require-native-table-slide','15'],explicitTotalSlideCount:19,requiredNativeTableOwnerSlides:[15],requiredNativeChartOwnerSlides:[13],fontPolicy:{basis:'reference',families:['Gill Sans MT'],referencePath:backup,referenceSha256:crypto.createHash('sha256').update(await fs.readFile(backup)).digest('hex')},verifyArtifactToolImport:true,receiptPath:root+'/.build/background-validation.json'});
console.log(JSON.stringify({finalPath:result.finalPath,sha:result.finalSha256}));
