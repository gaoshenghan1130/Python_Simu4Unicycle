import fs from 'node:fs/promises';
import {PresentationFile,FileBlob} from '@oai/artifact-tool';
const p=await PresentationFile.importPptx(await FileBlob.load('/Users/gaoshenghan/Library/CloudStorage/GoogleDrive-shenghan@umich.edu/我的云端硬盘/Unicycle_Umich/ME490.pptx'));
console.log((await p.inspect({kind:'slide,textbox,layout',maxChars:10000})).ndjson);
await fs.writeFile('tmp/me490_build/source.png',new Uint8Array(await (await p.export({slide:p.slides.items[0],format:'png',scale:1})).arrayBuffer()));
console.log('size',p.slideSize); console.log('shapes',p.slides.items[0].shapes.items.map(x=>({id:x.id,text:x.text.toString(),position:x.position,style:x.text.style}))); 
