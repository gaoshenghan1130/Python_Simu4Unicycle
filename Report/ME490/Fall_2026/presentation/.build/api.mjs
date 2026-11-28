import {PresentationFile,FileBlob} from '@oai/artifact-tool';
const p=await PresentationFile.importPptx(await FileBlob.load('/Users/gaoshenghan/Desktop/Matlab_Simu4Unicycle/Report/ME490/Fall_2026/presentation/ME490_original.pptx'));
for(const [n,o] of Object.entries({shapes:p.slides.items[8].shapes,shape:p.slides.items[8].shapes.items[0],images:p.slides.items[8].images,image:p.slides.items[8].images.items[0],tables:p.slides.items[13].tables})) console.log(n,Object.getOwnPropertyNames(Object.getPrototypeOf(o)));
