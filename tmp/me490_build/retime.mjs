import fs from 'node:fs/promises';
import {PresentationFile,FileBlob} from '@oai/artifact-tool';
const p=await PresentationFile.importPptx(await FileBlob.load('output/presentations/ME490_20min_Ready.pptx'));
const wordCounts=p.slides.items.map(s=>s.speakerNotes.text.split('\n\nSources:')[0].split('\n\n').slice(1).join(' ').split(/\s+/).filter(Boolean).length);
const total=wordCounts.reduce((a,b)=>a+b,0);
const times=wordCounts.map(n=>Math.round(n/total*1200/5)*5);
times[times.length-1]+=1200-times.reduce((a,b)=>a+b,0);
let elapsed=0; const fmt=n=>`${Math.floor(n/60)}:${String(n%60).padStart(2,'0')}`;
for(let i=0;i<p.slides.items.length;i++){let s=p.slides.items[i];s.speakerNotes.text=s.speakerNotes.text.replace(/^Timing:[^\n]+/,`Timing: ${fmt(elapsed)}–${fmt(elapsed+times[i])} (${times[i]} seconds).`);elapsed+=times[i];}
await (await PresentationFile.exportPptx(p)).save('tmp/me490_20min/timed_draft.pptx');
console.log({wordCounts,times,totalSeconds:elapsed});
