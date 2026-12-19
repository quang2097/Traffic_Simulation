from pathlib import Path
from zipfile import ZipFile,ZIP_DEFLATED
from lxml import etree as ET
from pypdf import PdfReader
import re,json,unicodedata,sys
sys.stdout.reconfigure(encoding='utf-8')
HERE=Path(__file__).resolve().parent
OUT=HERE.parents[1]
DOCX=OUT/'Bao_cao_mo_phong_giao_thong_mo_rong_bia_KMA.docx'
NATIVE=Path((HERE/'native_pdf_path.txt').read_text(encoding='utf-8'))
nav=json.loads((HERE/'navigation.json').read_text(encoding='utf-8'))
r=PdfReader(NATIVE)
def norm(s):return re.sub(r'\s+','',unicodedata.normalize('NFC',s).replace('\u00ad',''))
outline={}
def collect(items):
 for item in items:
  if isinstance(item,list):collect(item)
  else:outline[norm(item.title)]=r.get_destination_page_number(item)+1
collect(r.outline)
pages=[norm(p.extract_text() or '') for p in r.pages]
first_nav=outline[norm('MỤC LỤC')]
glossary_start=outline[norm('DANH MỤC KÝ HIỆU VÀ CHỮ VIẾT TẮT')]
indexes_start=outline[norm('DANH MỤC HÌNH VÀ BẢNG')]
first_body=outline[norm('CHƯƠNG 1. BÀI TOÁN MÔ PHỎNG GIAO THÔNG VÀ YÊU CẦU HỆ THỐNG')]
mapping={}
for kind,title,key in nav['headings']:
 if kind in ['h1','h2'] and norm(title) in outline:mapping[key]=outline[norm(title)]
for caption,key in nav['figures']+nav['tables']:
 hits=[i+1 for i,t in enumerate(pages) if norm(caption) in t and not (first_nav<=i+1<glossary_start or indexes_start<=i+1<first_body)]
 if len(hits)!=1:raise ValueError((caption,hits))
 mapping[key]=hits[0]
with ZipFile(DOCX) as z:parts={n:z.read(n) for n in z.namelist()}
root=ET.fromstring(parts['word/document.xml']);ns={'w':'http://schemas.openxmlformats.org/wordprocessingml/2006/main'}
fields=root.xpath('//w:fldSimple',namespaces=ns);count=0
for field in fields:
 instruction=field.get('{'+ns['w']+'}instr','');m=re.search(r'PAGEREF\s+(\S+)',instruction)
 if m:
  key=m[1];value=mapping[key];texts=field.xpath('.//w:t',namespaces=ns)
  assert len(texts)==1
  texts[0].text=str(value);count+=1
parts['word/document.xml']=ET.tostring(root,encoding='UTF-8',xml_declaration=True,standalone=True)
tmp=HERE/'references-cached.docx'
with ZipFile(tmp,'w',ZIP_DEFLATED) as z:
 for name,data in parts.items():z.writestr(name,data)
tmp.replace(DOCX)
(HERE/'reference-pages.json').write_text(json.dumps(mapping,ensure_ascii=False,indent=2),encoding='utf-8')
print('Cached',count,'native page references;',len(r.pages),'pages')
