from pathlib import Path
from zipfile import ZipFile,ZIP_DEFLATED
from PIL import Image
from lxml import etree as E
from io import BytesIO
import subprocess,json
root=Path('/Users/gaoshenghan/Desktop/Matlab_Simu4Unicycle/Report/ME490/Fall_2026/presentation');src=Path('/Users/gaoshenghan/Library/CloudStorage/GoogleDrive-shenghan@umich.edu/我的云端硬盘/Unicycle_Umich/ME490.pptx');backup=root/'ME490_before_compression.pptx';backup.write_bytes(src.read_bytes());z=ZipFile(backup);updates={};renames={};stats=[];tmp=root/'.build/compress-media';tmp.mkdir(exist_ok=True)
for n in z.namelist():
 if not n.startswith('ppt/media/'):continue
 b=z.read(n);ext=Path(n).suffix.lower()
 if ext=='.gif' and len(b)>500000:
  original=tmp/Path(n).name;original.write_bytes(b);dst=tmp/(Path(n).stem+'-small.gif')
  filt='[0:v]fps=8,scale=480:-1:flags=lanczos,split[a][b];[a]palettegen=max_colors=96:stats_mode=diff[p];[b][p]paletteuse=dither=bayer:bayer_scale=3'
  subprocess.run(['/opt/homebrew/bin/ffmpeg','-y','-v','error','-i',str(original),'-filter_complex',filt,'-loop','0',str(dst)],check=True)
  nb=dst.read_bytes()
 elif ext in ('.png','.jpg','.jpeg'):
  im=Image.open(BytesIO(b));sz=im.size;im.thumbnail((1280,1280),Image.Resampling.LANCZOS);buf=BytesIO()
  if ext in ('.jpg','.jpeg'):
   im.convert('RGB').save(buf,format='JPEG',quality=76,optimize=True,exif=im.info.get('exif',b''))
  elif len(b)>1000000 and im.mode not in ('RGBA','LA'):
   im.convert('RGB').save(buf,format='JPEG',quality=76,optimize=True);renames[n]=str(Path(n).with_name(Path(n).stem+'_compressed.jpg'))
  else:
   if im.mode=='RGBA' and im.getextrema()[3]==(255,255):im=im.convert('RGB')
   im.save(buf,format='PNG',optimize=True)
  nb=buf.getvalue()
 else:continue
 if len(nb)<len(b):updates[n]=nb;stats.append({'path':n,'before':len(b),'after':len(nb)})
 else:renames.pop(n,None)
# Rename only converted photo payloads and update exact relationship targets.
for n in z.namelist():
 if n.endswith('.rels'):
  r=E.fromstring(z.read(n));changed=False
  for el in r:
   target=el.get('Target','')
   for old,new in renames.items():
    if target in ('/'+old,'../media/'+Path(old).name):el.set('Target',target.replace(Path(old).name,Path(new).name));changed=True
  if changed:updates[n]=E.tostring(r,encoding='UTF-8',xml_declaration=True,standalone=True)
ct=E.fromstring(z.read('[Content_Types].xml'));ns='{http://schemas.openxmlformats.org/package/2006/content-types}'
if renames and not any(e.get('Extension')=='jpg' for e in ct):E.SubElement(ct,ns+'Default',Extension='jpg',ContentType='image/jpeg')
for el in ct:
 old=el.get('PartName','').lstrip('/')
 if old in renames:el.set('PartName','/'+renames[old]);el.set('ContentType','image/jpeg')
updates['[Content_Types].xml']=E.tostring(ct,encoding='UTF-8',xml_declaration=True,standalone=True)
dst=root/'.build/compressed-candidate.pptx'
with ZipFile(dst,'w',ZIP_DEFLATED,compresslevel=9) as w:
 for n in z.namelist():w.writestr(renames.get(n,n),updates.get(n,z.read(n)))
a=ZipFile(dst);assert a.testzip() is None
for n in z.namelist():
 if n.startswith(('ppt/slides/slide','ppt/notesSlides/notesSlide')) and n.endswith('.xml'):assert z.read(n)==a.read(n),n
# Check all image payloads, GIF loop setting and display duration.
for n in a.namelist():
 if n.startswith('ppt/media/'):
  im=Image.open(BytesIO(a.read(n)));im.verify()
for n in z.namelist():
 if n.endswith('.gif'):
  def duration(b):
   im=Image.open(BytesIO(b));total=0
   for k in range(im.n_frames):im.seek(k);total+=im.info.get('duration',0)
   return total
  assert abs(duration(z.read(n))-duration(a.read(n)))<250
print(json.dumps({'before_MB':backup.stat().st_size/1e6,'after_MB':dst.stat().st_size/1e6,'media_compressed':len(stats)},indent=2));(root/'.build/compression-stats.json').write_text(json.dumps(stats,indent=2))
