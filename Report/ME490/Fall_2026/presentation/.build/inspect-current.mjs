import sharp from'sharp';import fs from'node:fs/promises';import crypto from'node:crypto';import{pathToFileURL}from'node:url';import{PresentationFile,FileBlob}from'@oai/artifact-tool';
const root='/Users/gaoshenghan/Desktop/Matlab_Simu4Unicycle/Report/ME490/Fall_2026/presentation',orig='/Users/gaoshenghan/Library/CloudStorage/GoogleDrive-shenghan@umich.edu/我的云端硬盘/Unicycle_Umich/ME490_15slides_20261203.pptx',w='/tmp/me490-explicit-linear';await fs.mkdir(w,{recursive:true});const src=w+'/source.pptx';await fs.copyFile(orig,src);const p=await PresentationFile.importPptx(await FileBlob.load(src));const rs=(await p.inspect({kind:'textbox',maxChars:300000})).ndjson.split('\n').filter(Boolean).map(JSON.parse).filter(x=>x.kind==='textbox');
function edit(i,start,value){const r=rs.find(r=>r.slideIndex===i&&r.text.startsWith(start));if(!r)throw Error(start);p.resolve(r.id).text=value;}


function tx(s,t,x,y,w,h,size=27,bold=false,col='#333333'){const a=s.shapes.add({geometry:'textbox',position:{left:x,top:y,width:w,height:h},fill:'none',line:{fill:'none',width:0}});a.text=t;a.text.style={fontFamily:'Gill Sans MT',fontSize:size,bold,color:col};a.text.insets=0;return a;}
function clear(i,t){const s=p.slides.items[i];for(const a of [...s.shapes.items])a.delete();for(const a of [...s.images.items])a.delete();tx(s,t,62,96,1150,80,t.length>58?36:40,true,'#FFFFFF');return s;}
async function pic(s,file,x,y,w,h){const d=await fs.readFile(file),m=await sharp(d).metadata(),k=Math.min(w/m.width,h/m.height);s.images.add({blob:d.buffer.slice(d.byteOffset,d.byteOffset+d.byteLength),contentType:file.endsWith('.gif')?'image/gif':'image/png',position:{left:x+(w-m.width*k)/2,top:y+(h-m.height*k)/2,width:m.width*k,height:m.height*k},fit:'contain',alt:file.split('/').at(-1)});}



console.log(JSON.stringify(p.slides.items[7].images.items.map(x=>({id:x.id,position:x.position,alt:x.alt}))));const b=await p.export({slide:p.slides.items[7],format:'png',scale:.8});await fs.writeFile('/tmp/conservation-current.png',new Uint8Array(await b.arrayBuffer()));