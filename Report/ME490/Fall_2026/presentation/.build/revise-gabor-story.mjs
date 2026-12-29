import fs from'node:fs/promises';import sharp from'sharp';import crypto from'node:crypto';import{pathToFileURL}from'node:url';import{PresentationFile,FileBlob}from'@oai/artifact-tool';
const root='/Users/gaoshenghan/Desktop/Matlab_Simu4Unicycle/Report/ME490/Fall_2026/presentation',repo='/Users/gaoshenghan/Desktop/Matlab_Simu4Unicycle',original='/Users/gaoshenghan/Library/CloudStorage/GoogleDrive-shenghan@umich.edu/我的云端硬盘/Unicycle_Umich/ME490_15slides_20261203.pptx';
const work='/tmp/me490-gabor-story';await fs.mkdir(work,{recursive:true});const source=work+'/source.pptx';await fs.copyFile(original,source);const p=await PresentationFile.importPptx(await FileBlob.load(source));const ss=p.slides.items;
const rec=(await p.inspect({kind:'textbox',maxChars:300000})).ndjson.split('\n').filter(Boolean).map(JSON.parse).filter(x=>x.kind==='textbox');
function tx(s,t,x,y,w,h,size=27,bold=false,col='#333333'){const a=s.shapes.add({geometry:'textbox',position:{left:x,top:y,width:w,height:h},fill:'none',line:{fill:'none',width:0}});a.text=t;a.text.style={fontFamily:'Gill Sans MT',fontSize:size,bold,color:col};a.text.insets=0;return a;}
function clear(s){for(const a of [...s.shapes.items])a.delete();for(const a of [...s.images.items])a.delete();}
function title(s,t){tx(s,t,62,96,1150,80,t.length>58?36:40,true,'#FFFFFF');}
async function pic(s,path,x,y,w,h,alt){let b=await fs.readFile(path);const m=await sharp(b).metadata();if(m.width>1600||m.height>1400)b=await sharp(b).resize({width:1500,height:1200,fit:'inside',withoutEnlargement:true}).toBuffer();const mm=await sharp(b).metadata(),k=Math.min(w/mm.width,h/mm.height);s.images.add({blob:b.buffer.slice(b.byteOffset,b.byteOffset+b.byteLength),contentType:path.endsWith('.jpg')?'image/jpeg':'image/png',position:{left:x+(w-mm.width*k)/2,top:y+(h-mm.height*k)/2,width:mm.width*k,height:mm.height*k},fit:'contain',alt});}
function replaceTitle(i,t){const r=rec.find(r=>r.slideIndex===i&&r.position.top>60&&r.position.top<190);if(!r)throw Error('title '+i);p.resolve(r.id).text=t;p.resolve(r.id).text.style={fontFamily:'Gill Sans MT',fontSize:t.length>58?36:40,bold:true,color:'#FFFFFF'};}
function replace(i,old,t){const r=rec.find(r=>r.slideIndex===i&&r.text===old);if(!r)throw Error(old);p.resolve(r.id).text=t;}
const media=root+'/Prototype_Media/',eq=root+'/LaTeX_Equations/';
// Cover: same template and author, now foregrounding the contribution.
for(const r of rec.filter(r=>r.slideIndex===0&&(r.text.includes('Full Model Dynamics')||r.text.includes('of a Moving Mass'))))p.resolve(r.id).delete();
tx(ss[0],'Equilibrium-Based Lateral Control\nof a Moving-Mass Robotic Unicycle',70,150,1130,140,44,true,'#4D1434');
// 2: Ground the story in the physical machine before showing any equations.
clear(ss[1]);title(ss[1],'Physical design: a driven wheel and a moving mass');
await pic(ss[1],media+'Nov28/opener_clear.jpg',60,215,650,390,'Unicycle prototype, frame from hardware test on 28 November 2026');
await pic(ss[1],media+'moving_mass_closeup.jpg',760,215,450,300,'User photograph showing translating mass assembly and wheel structure');
tx(ss[1],'Wheel motor',80,610,570,38,30,true,'#4D1434');tx(ss[1],'Drives the wheel and regulates longitudinal motion.',80,655,580,65,27);
tx(ss[1],'Lateral linear motor',760,545,450,38,30,true,'#4D1434');tx(ss[1],'Translates the mass to generate a balancing moment.',760,590,450,75,27);tx(ss[1],'Rod travel: ±11 cm',760,683,450,30,24,false,'#4D1434');
// 3: Map the physical inputs to the modeling choice.
clear(ss[2]);title(ss[2],'Actuation and the lateral reduction');
await pic(ss[2],repo+'/latex/figures/02/fullnotation.png',45,215,530,435,'Original coordinate and actuation schematic; vartheta denotes lean theta');
await pic(ss[2],media+'longitudinal_prototype_oriented.png',640,220,210,275,'Earlier longitudinal hardware prototype');
tx(ss[2],'Longitudinal control',885,235,335,45,29,true,'#4D1434');tx(ss[2],'Already implemented\non the physical robot.\n\nWheel torque M₂\nregulates wheel motion\nand body tilt.',885,295,335,230,27);
tx(ss[2],'θ: lean     r: mass displacement     ψ: heading',60,630,1140,38,25,false,'#4D1434');
tx(ss[2],'Near upright straight rolling, lateral and longitudinal dynamics decouple to first order.',60,680,1140,30,23);
// 4: One message and a causal research map, not a list of independent topics.
clear(ss[3]);title(ss[3],'Research question and controller design route');
tx(ss[3],'How should equilibrium geometry guide lateral feedback\nwhen rolling and yaw change the motion?',70,220,1140,95,34,true,'#4D1434');
function box(t,x,y,w=340){const a=ss[3].shapes.add({geometry:'rect',position:{left:x,top:y,width:w,height:68},fill:'#FFFFFF',line:{fill:'#4D1434',width:1.4}});a.text=t;a.text.style={fontFamily:'Gill Sans MT',fontSize:26,bold:true,color:'#4D1434',alignment:'center',verticalAlignment:'middle'};return a;}
const full=box('Full nonlinear model',80,345),reduced=box('Reduced lateral model',80,465),control=box('Equilibrium controller',470,465),test=box('Full-model response',865,465),inv=box('Linear invariant',865,345);
for(const[a,b,from,to]of[[full,reduced,'bottom','top'],[reduced,control,'right','left'],[control,test,'right','left'],[full,inv,'right','left']])ss[3].shapes.connect(a,b,{kind:'elbow',fromSide:from,toSide:to,line:{fill:'#4D1434',width:2},tail:{type:'triangle',width:'med',length:'med'}});
tx(ss[3],'Choose compatible targets',865,420,350,30,22,false,'#777777');tx(ss[3],'Main idea',70,595,1140,40,29,true,'#4D1434');tx(ss[3],'Use the equilibrium set to construct the mass reference.\nUse invariant geometry to interpret which steady motion is compatible.',70,635,1140,70,29);
// Retain the established MATLAB evidence and LaTeX formulas, sharpen their role.
replaceTitle(4,'Reduced equilibria define the mass reference');
replaceTitle(5,'Equilibrium control: curve attraction and lean feedback');
replace(5,'The trajectory returns\ntoward upright balance.\n\nDashed curve:\nequilibrium positions.','Mass feedback attracts\nthe state to the curve.\n\nLean feedback selects\nthe upright point.');
replaceTitle(6,'Reduced-model recovery has an initial excursion');
replaceTitle(7,'Full-model coupling changes the closed-loop trajectory');
replace(7,'Identical initial state\nand controller gains.\n\nThe full dynamics\nchange the trajectory\nin the θ–r plane.','Identical initial state\nand controller gains.\n\nRolling–yaw coupling\nchanges the path.\n\nWhich equilibrium\nshould we target?');
replaceTitle(8,'Steady turning expands the equilibrium curve into a sheet');
replaceTitle(9,'Upright balance can coexist with steady turning');
replaceTitle(10,'The yaw equation reveals a linear invariant');
replaceTitle(11,'The invariant explains residual turning');
// 13: Finish the linear geometry with the concrete target-selection rule.
clear(ss[12]);title(ss[12],'Choose a compatible target before designing feedback');
await pic(ss[12],media+'controllable_reduction_crop.jpg',60,215,1140,275,'Geometric analogy for restricting five balancing states to four controllable coordinates');
tx(ss[12],'Target on the initial invariant level',70,505,630,45,29,true,'#4D1434');
await pic(ss[12],eq+'Invariant_Story/compatible.png',70,557,600,150,'Compatible yaw, rod and lean equilibrium target with feedback F=Fe-Kz');
tx(ss[12],'Five balancing states\n→ four controllable errors',760,520,450,85,29,true,'#4D1434');tx(ss[12],'Choose the target first.\nThen design feedback\nwithin the selected level.',760,610,450,90,28);
// 14: Return to the controller and show its nonlinear response as the payoff.
clear(ss[13]);title(ss[13],'Equilibrium-based feedback in the full model');
await pic(ss[13],eq+'Final_Controller/force.png',65,215,1140,68,'Full-model equilibrium feedforward plus lean and moving-mass feedback');
await pic(ss[13],repo+'/BMD2027_Abstract/figures/controller_geometry.png',45,285,870,350,'Full nonlinear trajectory, equilibrium sheet, local linear invariant plane and lean-mass projection');
tx(ss[13],'Full nonlinear simulation',945,310,290,70,29,true,'#4D1434');tx(ss[13],'θ₀ = 1.5°\nv₀ = 1.2 m/s\n\nPeak lean: 5.95°\nPeak mass travel:\n6.91 cm',945,395,285,240,27);
tx(ss[13],'The mass reference follows the equilibrium sheet; lean feedback selects upright motion.',60,640,1140,40,26,false,'#4D1434');tx(ss[13],'After 20 s: θ ≈ 0°, r = 1.28 cm, σ₃ = 0.103 rad/s. The linear invariant plane is a local reference.',60,690,1140,28,21);
// 15: A single take-home message with the next physical test.
clear(ss[14]);title(ss[14],'Equilibrium geometry guides both reference and target');
tx(ss[14],'Build the mass reference from the equilibrium set.\nChoose a steady target consistent with the rolling dynamics.',70,225,1140,110,35,true,'#4D1434');
tx(ss[14],'Reduced model',70,385,300,45,29,true,'#4D1434');tx(ss[14],'A balance curve motivates curve attraction and lean feedback.',380,385,820,75,29);
tx(ss[14],'Full model',70,480,300,45,29,true,'#4D1434');tx(ss[14],'Rolling and yaw create a turning-equilibrium sheet.',380,480,820,75,29);
tx(ss[14],'Linear invariant',70,575,300,45,29,true,'#4D1434');tx(ss[14],'The initial level explains compatible lean, rod offset and turning.',380,575,820,75,29);
tx(ss[14],'Next: controlled tilt-angle tests on the physical unicycle.',70,675,1140,40,29,true,'#4D1434');
const notes=[
'Opening message: equilibrium geometry is a design tool, not just a plot. Build the moving-mass reference from balance conditions and use invariant geometry to interpret the steady target. About 20 seconds.',
'Hardware introduction. Point to the driven wheel and the translating rod/mass. Explain that moving mass changes the center of mass and produces inertial and gravitational balancing effects. Total lateral stroke is 220 mm. Photographs: Nov28/opener_clear.jpg from the 28 November 2026 experiment; moving_mass_closeup.jpg supplied by Shenghan. About 1 minute.',
'First connect hardware to states and inputs: wheel torque M2, lateral mass force F, lean theta, rod displacement r, heading psi. Longitudinal control was already implemented successfully, motivating the present lateral focus. First-order decoupling holds around upright straight rolling; nonlinear coupling returns in the full model. Original variable diagram: latex/figures/02/fullnotation.png (vartheta is theta). Earlier longitudinal prototype photograph supplied by Shenghan. About 1 minute.',
'Research question: how can equilibrium geometry guide lateral feedback in a rolling unicycle? Follow reduced-model design into full-model simulation; use the independent upright linearization branch to explain target compatibility. There is no validation-to-invariant arrow. Main message repeats the closing slide. About 40 seconds.',
'Reduced lateral equilibrium r_eq=C_r tan(theta) defines a reference, not a unique target. Compare the wide-angle curve with its upright tangent. These are analytical equilibria, not hardware recovery results. Existing MATLAB curve and schematic retained. About 50 seconds.',
'Explain the two functions of the control law. The s and sdot terms attract the state toward the equilibrium curve. Lean and lean-rate feedback select the upright point and shape the transient. Explain the projected path; omitted velocity states still enter feedback. Existing tuned reduced-model simulation retained. About 1 minute.',
'In the tuned reduced example the response decays but the first excursion is large: peak lean 7.36 deg and peak travel 11.60 cm, slightly above physical stroke. The higher-speed coupling statement is a hypothesis, not a demonstrated improvement. This is the motivation for checking the full model rather than a hardware claim. Existing MATLAB study retained. About 50 seconds.',
'Compare the same gains and initial condition within the matched linear/full plant test. This is a separate case from the tuned reduced example: theta0=3 deg, speed=1.2 m/s and relaxed rod travel. The changed path motivates looking at the full equilibrium geometry. About 50 seconds.',
'Full relative equilibria have constant lean, rod position and yaw rate, with gamma=0 and fixed nominal wheel-phase rate. Full dynamics introduce steady turning and expand the reduced curve to a sheet. Explain E=0 and its rolling-yaw terms; coefficient algebra is supporting detail. Existing MATLAB wide-angle geometry retained. About 1 minute.',
'Interpret two sections physically: r=0 permits banked turns; theta=0 permits upright turning with a rod offset. Thus zero lean is not synonymous with straight motion. Existing local equilibrium plot retained. About 45 seconds.',
'Circle the unactuated yaw row and linearize at upright straight rolling with fixed V. Derive sigma3_dot=-kappa theta_dot, then sigma3+kappa theta=C0. The full equations remain visible as derivation context. This invariant is exact for the fixed-speed linearization. About 1 minute.',
'Explain the initial-condition level. Lateral-force feedback moves the linear state on that level. For an initial lean perturbation with zero yaw, C0 is generally nonzero; theta_e=0 gives sigma3_e=C0. This explains residual turning within the linear model. Existing MATLAB invariant-level figure retained. About 50 seconds.',
'The invariant reduces five balancing states to four controllable coordinates. First choose a relative equilibrium on the same level; then apply LQR to the four controllable errors. The illustration is a geometric analogy for a four-dimensional affine level in five-dimensional state space, not a literal two-dimensional phase space. Compatible-target equations from the existing derivation. About 50 seconds.',
'Payoff: the nonlinear implementation updates r_ref on the full equilibrium sheet and combines equilibrium force feedforward with lean/rod feedback. Saved full nonlinear simulation at 1.2 m/s and initial lean1.5 deg for20s: peak lean5.9467deg; peak rod6.9063cm; terminal rod1.2832cm; sigma3=.103316rad/s. These metrics are not directly comparable to the earlier reduced example because the initial condition and controller differ. The overlaid linear invariant is only a local reference for the full nonlinear trajectory. Sources: BMD2027_Abstract/figures/export_equilibrium_geometry.m, archived Final_Controller/final_controller.mat and metrics.json, balance_feedforward_control.m. About 1 minute20seconds.',
'Close with the same message used at the opening. The contribution is the model-based equilibrium reference and compatible target selection, evaluated in nonlinear simulation. Next physical step: discuss the controlled tilt-angle experiment and how to use a level with Gabor. About 40 seconds.'
];
for(let i=0;i<15;i++)ss[i].speakerNotes.text=notes[i];
await fs.mkdir(work+'/after',{recursive:true});for(let i=0;i<15;i++){const b=await p.export({slide:ss[i],format:'png',scale:.8});await fs.writeFile(work+'/after/'+(i+1)+'.png',new Uint8Array(await b.arrayBuffer()));}
await fs.writeFile(work+'/inspection.ndjson',(await p.inspect({kind:'textbox,image,layout',maxChars:400000})).ndjson);
const candidate=root+'/.build/gabor-story-candidate.pptx';await(await PresentationFile.exportPptx(p)).save(candidate);
const skill='/Users/gaoshenghan/.codex/plugins/cache/openai-primary-runtime/presentations/26.1026.10807/skills/presentations';const {finalizePresentation}=await import(pathToFileURL(skill+'/container_tools/artifact_tool_utils.mjs').href);
await finalizePresentation({workspaceDir:root,candidatePath:candidate,finalPath:root+'/output/ME490_Gabor_Story_Final.pptx',pythonExecutable:'/Users/gaoshenghan/.cache/codex-runtimes/codex-primary-runtime/dependencies/python/bin/python3',integrityValidatorPath:skill+'/container_tools/inspect_presentation_package_integrity.py',layoutValidatorPath:skill+'/container_tools/inspect_presentation_layout_geometry.py',layoutArgs:['--expected-slide-size-emu','12192000,6858000','--validate-heading-fit'],explicitTotalSlideCount:15,requiredNativeTableOwnerSlides:[],requiredNativeChartOwnerSlides:[],fontPolicy:{basis:'reference',families:['Gill Sans MT'],referencePath:source,referenceSha256:crypto.createHash('sha256').update(await fs.readFile(source)).digest('hex')},verifyArtifactToolImport:true,receiptPath:root+'/.build/gabor-story-validation.json'});console.log('Validated');
