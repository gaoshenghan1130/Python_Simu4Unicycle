import zipfile,xml.etree.ElementTree as E,sys
source,candidate=sys.argv[1:]
with zipfile.ZipFile(candidate) as z:out={n:z.read(n) for n in z.namelist()}
with zipfile.ZipFile(source) as z:
 for n in z.namelist():
  if '/charts/' in n or '/embeddings/' in n:out[n]=z.read(n)
 old=E.fromstring(z.read('[Content_Types].xml'))
new=E.fromstring(out['[Content_Types].xml'])
for e in old:
 if (e.attrib.get('Extension')=='xlsx' or '/embeddings/' in e.attrib.get('PartName','')) and not any(x.attrib==e.attrib for x in new):new.append(e)
E.register_namespace('','http://schemas.openxmlformats.org/package/2006/content-types')
out['[Content_Types].xml']=E.tostring(new,encoding='utf-8',xml_declaration=True)
with zipfile.ZipFile(candidate,'w',zipfile.ZIP_DEFLATED) as z:
 for n,v in out.items():z.writestr(n,v)
