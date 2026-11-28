import fs from 'node:fs/promises';
import {PresentationFile, FileBlob} from '@oai/artifact-tool';
const root='/Users/gaoshenghan/Desktop/Matlab_Simu4Unicycle/Report/ME490/Fall_2026/presentation';
const p=await PresentationFile.importPptx(await FileBlob.load(root+'/ME490_original.pptx'));
console.log((await p.inspect({kind:'slide,textbox,image,table,layout',maxChars:50000})).ndjson);
await fs.mkdir(root+'/.build/before',{recursive:true});
for(let i=0;i<p.slides.items.length;i++){
 const s=p.slides.items[i];
 const b=await p.export({slide:s,format:'png',scale:1});
 await fs.writeFile(root+'/.build/before/'+(i+1)+'.png',new Uint8Array(await b.arrayBuffer()));
}
await fs.writeFile(root+'/.build/before.layout.json',JSON.stringify(await p.toProto()));
