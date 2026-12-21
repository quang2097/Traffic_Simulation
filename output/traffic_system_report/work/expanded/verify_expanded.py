from pathlib import Path
from zipfile import ZipFile
from lxml import etree
from pypdf import PdfReader
import pdfplumber,pypdfium2 as pdfium,json,sys
from PIL import ImageChops,Image
sys.stdout.reconfigure(encoding='utf-8')
HERE=Path(__file__).resolve().parent;OUT=HERE.parents[1]
PDF=OUT/'Bao_cao_mo_phong_giao_thong_mo_rong_bia_KMA.pdf';DOCX=PDF.with_suffix('.docx')
r=PdfReader(PDF);ids={p.indirect_reference.idnum for p in r.pages}
links=0
for pg in r.pages:
 for ref in pg.get('/Annots',[]):
  a=ref.get_object();dest=a.get('/Dest')
  if dest and isinstance(dest,list):
   links+=1;assert getattr(dest[0],'idnum',None) in ids
with ZipFile(DOCX) as z:
 root=etree.fromstring(z.read('word/document.xml'));ns={'w':'http://schemas.openxmlformats.org/wordprocessingml/2006/main'}
 starts=root.xpath('//w:bookmarkStart/@w:name',namespaces=ns);anchors=root.xpath('//w:hyperlink/@w:anchor',namespaces=ns)
 assert len(starts)==len(set(starts)) and all(a in starts for a in anchors)
 fields=root.xpath('//w:fldSimple[contains(@w:instr,"PAGEREF")]',namespaces=ns)
 assert fields and all(''.join(f.xpath('.//w:t/text()',namespaces=ns)).isdigit() and int(''.join(f.xpath('.//w:t/text()',namespaces=ns)))>0 for f in fields)
 with ZipFile(OUT/'Bao_cao_he_thong_mo_phong_giao_thong_bia_KMA.docx') as base:
  for name in base.namelist():
   if name.startswith('word/media/kma-cover-'):assert z.read(name)==base.read(name)
  br=etree.fromstring(base.read('word/document.xml'))
  before=br.find('w:body',ns);after=root.find('w:body',ns)
  for a,b in zip(list(before)[:23],list(after)[:23]):
   assert etree.tostring(a,method='c14n')==etree.tostring(b,method='c14n')
issues=[]
with pdfplumber.open(PDF) as doc:
 for n,pg in enumerate(doc.pages,1):
  if n==1:continue
  outside=[c for c in pg.chars if c['x0']<-1 or c['x1']>pg.width+1 or c['top']<-1 or c['bottom']>pg.height+1]
  if outside:issues.append([n,'text outside page',len(outside)])
  if '\ufffd' in (pg.extract_text() or ''):issues.append([n,'replacement glyph'])
assert not issues,issues
actual=pdfium.PdfDocument(str(PDF));approved=pdfium.PdfDocument(str(OUT/'Bao_cao_he_thong_mo_phong_giao_thong_bia_KMA.pdf'))
assert ImageChops.difference(actual[0].render(scale=1.35).to_pil(),approved[0].render(scale=1.35).to_pil()).getbbox() is None
low=[(i+1,len((p.extract_text() or '').split())) for i,p in enumerate(r.pages) if len((p.extract_text() or '').split())<90]
for file in (HERE/'rendered').glob('page-*.png'):
 if int(file.stem.split('-')[1])>len(actual):file.unlink()
for file in (HERE/'rendered').glob('contact-*.png'):
 if int(file.stem.split('-')[1])>len(actual):file.unlink()
result={'pages':len(r.pages),'links':links,'unresolved_links':0,'bookmarks':len(starts),'navigation_links':len(anchors),'cached_pagerefs':len(fields),'bounds_issues':issues,'cover_native_elements_unchanged':True,'cover_pdf_identical':True,'low_text_pages':low}
(HERE/'structure_qa.json').write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8')
print(json.dumps(result,ensure_ascii=False,indent=2))
