import fs from 'node:fs/promises';
import path from 'node:path';
import crypto from 'node:crypto';
import {pathToFileURL} from 'node:url';
import {PresentationFile,FileBlob} from '@oai/artifact-tool';
const root='/Users/gaoshenghan/Desktop/Matlab_Simu4Unicycle/Report/ME490/Fall_2026/presentation';
const skill='/Users/gaoshenghan/.codex/plugins/cache/openai-primary-runtime/presentations/26.1026.10807/skills/presentations';
const runtime='/Users/gaoshenghan/.cache/codex-runtimes/codex-primary-runtime/dependencies';
const source=root+'/ME490_original.pptx';
const p=await PresentationFile.importPptx(await FileBlob.load(source));
const snapshots=(await p.inspect({kind:'textbox',maxChars:100000})).ndjson.split('\n').filter(Boolean).map(x=>JSON.parse(x)).filter(x=>x.kind==='textbox');
const font='Gill Sans MT',purple='#4D1434',gray='#333333';
function txt(s,text,x,y,w,h,size=27,bold=false,color=gray){
 const sh=s.shapes.add({geometry:'textbox',name:text.slice(0,65),position:{left:x,top:y,width:w,height:h},fill:'none',line:{fill:'none',width:0}});
 sh.text=text;sh.text.style={fontFamily:font,fontSize:size,bold,color,verticalAlignment:'top'};sh.text.insets=0;return sh;
}
function reset(n,title){
 const s=p.slides.items[n-1];
 for(const a of snapshots.filter(a=>a.slideIndex===n-1)){
  const sh=p.resolve(a.id);
  if(a.placeholder==='title'){sh.text=title;continue;}
  sh.delete();
 }
 for(const im of [...s.images.items])im.delete();
 for(const t of [...s.tables.items])s.tables.deleteById(t.id);
 return s;
}
function rows(s,items,x=70,y=210,w=1120,step=112){items.forEach(([head,body],i)=>{txt(s,head,x,y+i*step,w,39,29,true,purple);txt(s,body,x,y+43+i*step,w,63,26);});}
function notes(n,text){const s=p.slides.items[n-1]; s.speakerNotes.append('\n'+text);}
async function image(s,file,pos,alt){const b=await fs.readFile(file);s.images.add({blob:b.buffer.slice(b.byteOffset,b.byteOffset+b.byteLength),contentType:'image/png',position:pos,fit:'contain',alt});}
function table(s,values,left,top,width,height,widths){
 const t=s.tables.add({rows:values.length,columns:values[0].length,left,top,width,height,columnWidths:widths,values});
 for(let r=0;r<values.length;r++)for(let c=0;c<values[0].length;c++){
  const cell=t.getCell(r,c);cell.fill=r===0?purple:'#FFFFFF';cell.text.style={fontFamily:font,fontSize:r===0?24:25,color:r===0?'#FFFFFF':gray,bold:r===0};
 }
 t.borders.assign({fill:'#AAAAAA',width:.7,style:'solid'});return t;
}
// Focused changes retain imported masters, images, and editable slide structure.
p.resolve('sh/547294r6').text='Full Model Dynamics and Manifold Control\nof a Moving Mass Robotic Unicycle';
p.resolve('sh/65g3298r').text='ME 490 Research Presentation   •   Fall 2026';
// Remove the typographic separator from the subtitle for consistency.
p.resolve('sh/65g3298r').text='ME 490 Research Presentation\nAugust–November 2026';
p.resolve('sh/65g3298r').position={left:78,top:462,width:1030,height:82};
p.resolve('sh/ts7md4r2').position={left:78,top:568,width:1030,height:48};
let s=reset(2,'Semester research focus');rows(s,[
 ['August','Reduced lateral dynamics, equilibrium control and rod safety'],
 ['September','Full nonlinear model and the residual lean problem'],
 ['October and November','Plane geometry, compatible targets and manifold feedback'],
 ['Main contribution','A geometric framework for selecting and stabilizing rolling states']]);
notes(2,'Source: project Git history from August 1 through November 27, 2026. Main milestones: 0315c9f, cb4b797, 626af3d, 96043e6, ee45b77, 55536df. Commit dates identify records, not exact task start dates.');
// Keep the original mechanical schematic and describe the full model beside it.
p.resolve('sh/4by9or6l'); // Resolve a known imported anchor before subsequent in-place changes.
const r4=snapshots.filter(a=>a.slideIndex===3);
for(const [a,text] of r4.filter(a=>!a.placeholder).map((a,i)=>[a,[
 'Reduced lateral model','Explains local balance and actuator travel demands.',
 'Full nonlinear model','Includes lean, yaw, wheel rotation and longitudinal body motion.',
 'Geometric analysis','Equilibrium surfaces and controllability guide target selection.'
][i]]))if(text)p.resolve(a.id).text=text;
s=reset(5,'Full nonlinear model');
txt(s,'Five pseudovelocities and seven configuration coordinates',75,215,1120,45,29,true,purple);
txt(s,'x = [σ₁, σ₂, σ₃, σᵣ, σg, ψ, θ, φ, r, γ, xG, yG]ᵀ',75,275,1120,55,31);
txt(s,'M(q) dσ/dt + C₀(q, σ) = Dᵤ [F, M₂]ᵀ',75,353,1120,55,34);
txt(s,'dθ/dt = σ₁       dψ/dt = σ₃ / cos θ',75,433,1120,48,31);
txt(s,'dr/dt = Rσ₁ + σᵣ       dφ/dt = σ₂ − σ₃ tan θ',75,496,1120,48,31);
txt(s,'F controls the translating mass. M₂ regulates wheel and body motion.',75,586,1120,65,27,true,purple);
notes(5,'Sources: MATLAB/Full/model/model_rhs.m, mass_matrix.m, model_residual.m, model_kinematics.m; Derivation/FullModel/full_model_conventions.md. F is the public force convention F=-F1. sigma_r is not physical rod velocity.');
s=reset(6,'Recovery objectives and limits');rows(s,[
 ['Near upright rolling','Small lean can coexist with a nonzero yaw rate.'],
 ['Straight line recovery','Requires both small lean and vanishing turning.'],
 ['Actuator constraints','Physical stroke is about ±0.11 m. Firmware peak force is 27.5 N.'],
 ['Validation scope','Continuous-force rating is 9.2 N. Delay, noise and heating require testing.']]);
notes(6,'Source: latex/chapters/03-Hardware.tex; report sections 2.1 and 6.3. Exploratory 0.4 m rod stops are not hardware limits.');
s=reset(8,'Linear invariant plane');
txt(s,'Fixed speed linearization about upright straight rolling',75,215,1120,45,29,true,purple);
txt(s,'dσ₃/dt = −κσ₁       dθ/dt = σ₁',75,281,1120,55,35);
txt(s,'σ₃ + κθ = C₀       C₀ = σ₃(0) + κθ(0)',75,365,1120,55,35,true,purple);
txt(s,'κ = Jw₁ V / c       c = Jpz + Jr + Jw₂       V = v / R',75,448,1120,50,29);
txt(s,'A lean-only disturbance generally requires residual turning at zero lean.',75,535,1120,76,29,true,purple);
txt(s,'The plane is exact for this linearization and approximate in the nonlinear plant.',75,627,1120,48,25);
notes(8,'Source: latex/Full_Unicycle_Model__Formula_Summary/reducedController.tex. This invariant is for fixed V and the upright straight-rolling linear model. It is not an impossibility theorem for nonlinear or variable-speed control.');
s=reset(9,'Equilibrium plane and nonlinear sheet');
await image(s,path.dirname(root)+'/figures/geometry.png',{left:45,top:210,width:700,height:460},'Analytical equilibrium and initial-condition planes with their intersection');
txt(s,'Local equilibrium plane',785,215,430,45,28,true,purple);
txt(s,'gmᵣ r = Gₜ θ + HVσ₃',785,275,430,55,30);
txt(s,'Intersection geometry',785,364,430,45,28,true,purple);
txt(s,'The initial-condition plane selects a line of compatible steady motions.',785,420,430,125,27);
txt(s,'Finite lean requires the nonlinear sheet E(θ, Ω, r) = 0.',785,567,430,94,27,true,purple);
notes(9,'Analytical illustration from the report, v=1.2 m/s and theta0=1.5 deg. No trajectory data are plotted. Sources: controllerUpdates.tex and general_turning_control_algorithm.md. G_T=G_l+R m_r g; H=L+R^2 m_r; L=Jw1+R^2(mp+mw)+R h mp.');
s=reset(10,'Zero force plane and equilibrium line');
await image(s,path.dirname(root)+'/figures/plane_projection.png',{left:45,top:240,width:720,height:380},'Lean yaw projection of zero-force tangent and initial-condition plane');
rows(s,[['Zero force condition','gθ + RVσ₃ = 0'],['Equilibrium line','Intersect zero force with the equilibrium plane.'],['Upright target','Zero lean can require nonzero force and rod offset.']],805,220,410,145);
notes(10,'Sources: Derivation/FullModel/analysis/eigenline_reduced_lqr_comparison.md and MATLAB/Full/analysis/eigenline/eigenline_geometry.m. The local neutral eigenline is tangent to the nonlinear zero-force equilibrium curve. The zero-force condition alone does not impose equilibrium.');
s=reset(11,'Controllability and target selection');
rows(s,[['Five balancing states','y = [σ₁, σᵣ, r, θ, σ₃]ᵀ has four controllable directions.'],['Neutral coordinate','wᵀ = [0, 0, 0, κ, 1] / √(1 + κ²)'],['Compatible target','σ₃e = σ₃(0) + κ[θ(0) − θe]'],['Feedback design','Project onto the controllable subspace, then compute LQR.']]);
notes(11,'Sources: reducedController.tex and general_turning_control_algorithm.md. At accepted general-turning points the nine-state relative model has numerical controllability rank eight. Singular values depend on scaling and tolerance. Compatibility is local and does not prove nonlinear reachability.');
s=reset(12,'Speed and transient recovery');
s.charts.add('line',{position:{left:55,top:230,width:715,height:400},categories:['1.0','1.2','1.4','1.6','1.8','2.0'],series:[{name:'First lean peak',values:[5.2958767,4.4235031,3.7286266,3.1952534,2.7901150,2.4857959],fill:purple}],hasLegend:false,title:'First lean peak (deg)',titleTextStyle:{fontFamily:font,fontSize:25},xAxis:{title:'Nominal speed (m/s)',textStyle:{fontFamily:font,fontSize:21}},yAxis:{minimumScale:0,maximumScale:6,textStyle:{fontFamily:font,fontSize:21},majorGridlines:{fill:'#DDDDDD',width:1}},dataLabels:{showValue:false}});
rows(s,[['Archived full-model study','Initial lean 1°, 5 s horizon, rod damping zero.'],['Observed trend','Higher speed reduces the first peak on this grid.'],['Terminal behavior','Residual lean and turning remain at 5 s.']],810,220,400,145);
notes(12,'Data: MATLAB/Full/results/full_model_manifold_control_study/simulation_summary.csv and manifold_operating_points.csv. Each speed uses a newly calculated target and gain. All runs completed but none passed stored reached_target at 5 s. Original study limits and other settings remain distinct from later scans.');
s=reset(13,'Manifold feedback controllers');
txt(s,'Balancing with nonlinear equilibrium feedforward',75,215,1120,45,29,true,purple);
txt(s,'F = Fff − ℓ₁σ₁ − ℓ₂σᵣ − ℓ₃(r − rdes) − ηℓ₄(θ − θe)',75,282,1120,62,31);
txt(s,'Force reference and rod reference can change independently.',75,360,1120,45,27);
txt(s,'Intersection curve feedback',75,435,1120,45,29,true,purple);
txt(s,'Strong curve attraction combines with weaker point feedback.',75,495,1120,70,28);
txt(s,'Wheel torque uses independent longitudinal feedback.',75,590,1120,55,27,true,purple);
notes(13,'Sources: controllerUpdates.tex, feedforward_comparison.md and intersection_manifold_controller.md. Fff can use fixed-target or current-state nonlinear equilibrium force. rdes can use fixed target or current nonlinear equilibrium root. Intersection F=Fc-20(Cs)1 ec-(Cp)1(chi-chi*). Both feedback terms act continuously, without stage switching. A point term does not establish tangent controllability.');
s=reset(14,'Gain tuning at 1.2 m/s');
txt(s,'Two archived studies with initial lean 1.5° and a 20 s horizon',72,210,1136,48,28,true,purple);
table(s,[['Controller','Peak lean before','Peak lean after','Final lean'],['Force feedforward','5.458°','5.137°','−0.052°'],['Intersection feedback','6.541°','5.907°','1.521°']],72,290,1136,205,[340,268,268,260]);
txt(s,'Initial yaw differs: 0 for force FF and 0.05 rad/s for intersection feedback.',75,530,1110,75,27,true,purple);
txt(s,'These compare tuning within each controller. The intersection case misses zero lean.',75,620,1110,60,25);
notes(14,'Data: controller_gain_scan_theta_only_ff/state_ff_validation.csv, candidate 3024; controller_gain_scan_rod0/intersection_validation.csv, candidate 1718. Force FF uses earlier linear references in the full nonlinear plant. Peak force rises 12.87 to 16.56 N and 16.77 to 21.40 N respectively. Different initial yaw prevents matched ranking across controllers. No saturation recorded in these selected validation cases.');
s=reset(15,'Nonlinear references and recovery limits');
rows(s,[['Reference update needs redesign','The old gain with a moving rod target reaches the 0.4 m stop near 0.698 s.'],['Redesigned current-rod controller','At 1.5° initial lean, peak travel is about 69 mm and peak lean is 5.946°.'],['Larger initial disturbance','At 3° initial lean, peak travel reaches 160 mm, beyond physical stroke.'],['Recovery boundary','The sampled 4.109°–4.113° bracket uses unlimited force and a 0.4 m rod stop.']]);
notes(15,'Source: MATLAB/Full/studies/README.md and feedforward_comparison.md. Current-rod LQR Q_error=[2,2,20,20], rho_force=0.1, initial yaw zero, v=1.2 m/s. 20 s recovery criterion and other ICs fixed. Boundary is a one-dimensional simulation slice, not certified ROA or hardware feasibility. Rod-rate feedback does not enlarge the recorded slice.');
s=reset(16,'Nonlinear drift of the invariant plane');
rows(s,[['Local approximation','Rod motion and finite lean add terms to dσ₃/dt = −κσ₁.'],['Higher-order geometry','Curved level surfaces reduce drift in some recorded cases.'],['Path dependence','Returning the rod to its initial position does not generally restore the plane label.'],['Local analysis','A transverse Lyapunov argument bounds accumulated mismatch near one closed-loop branch.']]);
notes(16,'Sources: nonlinearSigma3.tex; Derivation/FullModel/analysis/invariant_geometry/invariant_geometry_proof.tex and area_dissipation_local_proof.tex. Higher-order H=sigma3*((c+mr*r^2)*cos(theta)-R*mr*r*sin(theta))+Jw1*V*sin(theta) is not an exact full nonlinear invariant. The local dissipation result applies to unsaturated rolling_balance at v=2.375 m/s, BR=6.5, not all controller variants. No numerical nonlinear neighborhood radius is certified.');
s=reset(17,'Semester contributions');rows(s,[
 ['Full nonlinear model','Connected lateral balance with rolling, yaw and longitudinal motion.'],
 ['Plane and surface geometry','Derived compatible targets from equilibrium and controllability.'],
 ['Manifold controller development','Compared projected LQR, nonlinear feedforward and intersection feedback.'],
 ['Constraints and remaining work','Quantified overshoot and travel demand. Hardware validation remains.']]);
notes(17,'Sources: ME490_Fall_2026_Report.tex and project Git history through 55536df. Early reduced dynamics and hardware work form the baseline. Full-model manifold results are simulations.');
s=reset(18,'Conclusions and next steps');rows(s,[
 ['Main result','Compatible turning targets explain residual offsets and support recovery.'],
 ['Current evidence','Selected cases approach upright rolling with substantial transient lean.'],
 ['Next step','Use matched tests with physical travel, force, delay and sensor limits.']]);
txt(s,'Questions',70,625,1120,55,31,true,purple);
notes(18,'The results do not establish general straight-line recovery or experimental validation. Future options include increased moving mass and hybrid reaction-wheel actuation, subject to actuator and inertia tradeoffs. Reference: M. B. Vizi, D. Takacs, G. Stepan and G. Orosz, Integrating path-planning and control for robotic unicycles, arXiv:2507.02700v1, 2025.');
// Add source attribution to retained figures.
notes(3,'Source: retained mechanical schematic from the supplied ME490.pptx. Dynamic model reference: Vizi et al., Integrating path-planning and control for robotic unicycles, arXiv:2507.02700v1, 2025.');
notes(4,'Source: retained reduced-model schematic from supplied ME490.pptx and project model derivations.');
notes(7,'Source: project hardware documentation, latex/chapters/03-Hardware.tex. Full-model manifold hardware validation remains outstanding.');
await fs.mkdir(root+'/.build/after',{recursive:true});
for(let i=0;i<p.slides.items.length;i++){
 const b=await p.export({slide:p.slides.items[i],format:'png',scale:1});await fs.writeFile(root+'/.build/after/'+(i+1)+'.png',new Uint8Array(await b.arrayBuffer()));
}
const candidate=root+'/.build/candidate.pptx';await (await PresentationFile.exportPptx(p)).save(candidate);
await fs.writeFile(root+'/.build/after.inspect.txt',(await p.inspect({kind:'slide,textbox,table,chart',maxChars:100000})).ndjson);
const {finalizePresentation}=await import(pathToFileURL(skill+'/container_tools/artifact_tool_utils.mjs').href);
const result=await finalizePresentation({workspaceDir:root,candidatePath:candidate,finalPath:root+'/output/ME490_Updated_Fall_2026.pptx',pythonExecutable:runtime+'/python/bin/python3',integrityValidatorPath:skill+'/container_tools/inspect_presentation_package_integrity.py',layoutValidatorPath:skill+'/container_tools/inspect_presentation_layout_geometry.py',layoutArgs:['--expected-slide-size-emu','12192000,6858000','--validate-bullet-geometry','--validate-heading-fit','--require-native-table-slide','14'],explicitTotalSlideCount:18,requiredNativeTableOwnerSlides:[14],requiredNativeChartOwnerSlides:[12],materializeLiteralChartWorkbooks:true,fontPolicy:{basis:'reference',families:[font],referencePath:source,referenceSha256:crypto.createHash('sha256').update(await fs.readFile(source)).digest('hex')},verifyArtifactToolImport:true,receiptPath:root+'/.build/validation.json'});
console.log(JSON.stringify(result));
