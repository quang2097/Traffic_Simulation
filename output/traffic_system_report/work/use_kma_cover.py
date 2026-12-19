from pathlib import Path
from zipfile import ZipFile, ZIP_DEFLATED
from copy import deepcopy
from io import BytesIO
import hashlib, json, posixpath, shutil, importlib.util, sys
from lxml import etree as ET
from docx import Document
from pypdf import PdfReader, PdfWriter
from pypdf.generic import ContentStream
from reportlab.pdfgen.canvas import Canvas
import pypdfium2 as pdfium
from PIL import ImageChops

sys.stdout.reconfigure(encoding='utf-8')
HERE=Path(__file__).resolve().parent
OUT=HERE.parent
REV=HERE/'cover-revision'
REV.mkdir(exist_ok=True)
REF_DOCX=Path(r'D:\whateveraboutit\web_java\code\Bao_cao_KMA.docx')
REF_PDF=REF_DOCX.with_suffix('.pdf')
FINAL_DOCX=OUT/'Bao_cao_he_thong_mo_phong_giao_thong_bia_KMA.docx'
FINAL_PDF=OUT/'Bao_cao_he_thong_mo_phong_giao_thong_bia_KMA.pdf'
TITLE1='HỆ THỐNG MÔ PHỎNG GIAO THÔNG'
TITLE2='VÀ ĐIỀU KHIỂN ĐÈN BẰNG HỌC TĂNG CƯỜNG'
REMOVE_SENTENCE=' Tên người hướng dẫn, nhóm sinh viên và lời xác nhận trong mẫu cũng không được gán cho dự án này.'
NS={'w':'http://schemas.openxmlformats.org/wordprocessingml/2006/main',
    'r':'http://schemas.openxmlformats.org/officeDocument/2006/relationships',
    'pr':'http://schemas.openxmlformats.org/package/2006/relationships',
    'ct':'http://schemas.openxmlformats.org/package/2006/content-types',
    'wp':'http://schemas.openxmlformats.org/drawingml/2006/wordprocessingDrawing'}
def tag(prefix,name):return '{'+NS[prefix]+'}'+name
def xml(blob):return ET.fromstring(blob)
def serialize(el):return ET.tostring(el,encoding='UTF-8',xml_declaration=True,standalone=True)
def text(el):return ''.join(el.xpath('.//w:t/text()',namespaces=NS))
def target_path(rel):return posixpath.normpath(posixpath.join('word',rel.get('Target')))

for file in [FINAL_DOCX,FINAL_PDF]:
    backup=REV/('before'+file.suffix)
    if not backup.exists():shutil.copy2(file,backup)
hashes_before={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in [REF_DOCX,REF_PDF]}

# The original cover is transplanted as OOXML, including its floating frame,
# corner images, logo, run properties and intentionally blank paragraphs.
with ZipFile(REV/'before.docx') as z:parts={info.filename:z.read(info.filename) for info in z.infolist()}
with ZipFile(REF_DOCX) as z:source={info.filename:z.read(info.filename) for info in z.infolist()}
root=xml(parts['word/document.xml']);body=root.find('w:body',NS)
srcroot=xml(source['word/document.xml']);srcbody=srcroot.find('w:body',NS)
source_cover=[]
for el in srcbody:
    if text(el)=='MỤC LỤC':break
    source_cover.append(deepcopy(el))
assert len(source_cover)==23
src_rels=xml(source['word/_rels/document.xml.rels'])
rels=xml(parts['word/_rels/document.xml.rels'])
types=xml(parts['[Content_Types].xml'])
src_styles=xml(source['word/styles.xml']);styles=xml(parts['word/styles.xml'])
normal=next(s for s in src_styles if s.find('w:name',NS) is not None and s.find('w:name',NS).get(tag('w','val'))=='Normal')
cover_style=deepcopy(normal);cover_style.set(tag('w','styleId'),'KMACoverNormal')
cover_style.attrib.pop(tag('w','default'),None)
cover_style.find('w:name',NS).set(tag('w','val'),'KMA Cover Normal')
styles.append(cover_style)

replacements={'HỆ THỐNG QUẢN LÝ SIÊU THỊ':TITLE1,'SỬ DỤNG JAVA SPRING BOOT':TITLE2}
for p in source_cover:
    old=text(p)
    if old in replacements:
        nodes=p.xpath('.//w:t',namespaces=NS);nodes[0].text=replacements[old]
        for t in nodes[1:]:t.text=''
    for nested in p.iter(tag('w','p')):
        pp=nested.find('w:pPr',NS)
        if pp is None:pp=ET.Element(tag('w','pPr'));nested.insert(0,pp)
        ps=pp.find('w:pStyle',NS)
        if ps is None:ps=ET.Element(tag('w','pStyle'));pp.insert(0,ps)
        ps.set(tag('w','val'),'KMACoverNormal')

used={v for p in source_cover for el in p.iter() for k,v in el.attrib.items() if k.startswith('{'+NS['r']+'}')}
next_rid=max([int(r.get('Id')[3:]) for r in rels if r.get('Id','').startswith('rId')]+[0])+1
mapping={};assets=[]
for n,rid in enumerate(sorted(used)):
    rel=next(r for r in src_rels if r.get('Id')==rid)
    assert rel.get('Type').endswith('/image')
    old_path=target_path(rel);new_path=f'word/media/kma-cover-{n+1}{Path(old_path).suffix}'
    parts[new_path]=source[old_path];assets.append(new_path)
    new=deepcopy(rel);newid='rId'+str(next_rid+n);new.set('Id',newid);new.set('Target',posixpath.relpath(new_path,'word'));rels.append(new);mapping[rid]=newid
    ext=Path(old_path).suffix.lstrip('.')
    if not any(e.tag==tag('ct','Default') and e.get('Extension')==ext for e in types):
        content_type='image/png' if ext=='png' else 'image/jpeg'
        ET.SubElement(types,tag('ct','Default'),Extension=ext,ContentType=content_type)
docpr_ids=[int(e.get('id')) for e in root.xpath('//wp:docPr',namespaces=NS)]
next_docpr=max(docpr_ids+[0])+1
for p in source_cover:
    for el in p.iter():
        for k,v in list(el.attrib.items()):
            if k.startswith('{'+NS['r']+'}') and v in mapping:el.set(k,mapping[v])
        if el.tag==tag('wp','docPr'):el.set('id',str(next_docpr));next_docpr+=1
first_body_index=next(i for i,el in enumerate(body) if text(el)=='THÔNG TIN TÀI LIỆU VÀ LỜI MỞ ĐẦU')
for el in list(body)[:first_body_index]:body.remove(el)
for i,el in enumerate(source_cover):body.insert(i,el)
for el in body.xpath('.//w:t',namespaces=NS):
    if el.text and REMOVE_SENTENCE in el.text:el.text=el.text.replace(REMOVE_SENTENCE,'')

# Restore the same first-page page-number footer, without changing other footers.
src_ref=srcbody.find('w:sectPr/w:footerReference[@w:type="first"]',NS)
dst_ref=body.find('w:sectPr/w:footerReference[@w:type="first"]',NS)
src_footer=next(r for r in src_rels if r.get('Id')==src_ref.get(tag('r','id')))
dst_footer=next(r for r in rels if r.get('Id')==dst_ref.get(tag('r','id')))
footer=xml(source[target_path(src_footer)])
for p in footer.findall('w:p',NS):
    pp=p.find('w:pPr',NS)
    if pp is None:pp=ET.Element(tag('w','pPr'));p.insert(0,pp)
    ps=ET.SubElement(pp,tag('w','pStyle'));ps.set(tag('w','val'),'KMACoverNormal')
for t in footer.xpath('.//w:t',namespaces=NS):
    if t.text=='0':t.text='1'
parts[target_path(dst_footer)]=serialize(footer)
parts['word/document.xml']=serialize(root);parts['word/styles.xml']=serialize(styles)
parts['word/_rels/document.xml.rels']=serialize(rels);parts['[Content_Types].xml']=serialize(types)
temp_docx=REV/'updated.docx'
with ZipFile(temp_docx,'w',ZIP_DEFLATED) as z:
    for name,data in parts.items():z.writestr(name,data)
Document(temp_docx)

# Remove only the two old PDF title text operators. All other source-cover
# graphics and text are retained directly from the supplied PDF page.
source_pdf=PdfReader(REF_PDF)
cover=source_pdf.pages[0]
stream=ContentStream(cover.get_contents(),source_pdf)
ops=[];y=None;removed=0
for args,op in stream.operations:
    if op==b'BT':y=None
    elif op==b'Td':y=float(args[1])
    if op in (b'TJ',b'Tj') and y is not None and any(abs(y-v)<.001 for v in [448.389,427.939]):
        removed+=1;continue
    ops.append((args,op))
assert removed==2
stream.operations=ops;cover.replace_contents(stream)
spec=importlib.util.spec_from_file_location('traffic_report_builder',HERE/'build_report.py')
builder=importlib.util.module_from_spec(spec);spec.loader.exec_module(builder)
canvas_io=BytesIO();canvas=Canvas(canvas_io,pagesize=(float(cover.mediabox.width),float(cover.mediabox.height)))
canvas.setFont('TNR-Bold',13)
canvas.drawCentredString(304.75,448.389,TITLE1)
canvas.drawCentredString(304.75,427.939,TITLE2)
canvas.save();cover.merge_page(PdfReader(canvas_io).pages[0])

# Remove the obsolete introductory claim that the cover's names are not used.
md=HERE/'report.md';content=md.read_text(encoding='utf-8')
content=content.replace(REMOVE_SENTENCE,'');md.write_text(content,encoding='utf-8')
builder.PDF=REV/'opening-typeset.pdf'
builder.pdf_blocks(builder.parse()[:2],[])
opening=PdfReader(builder.PDF)
before=PdfReader(REV/'before.pdf')
writer=PdfWriter();writer.add_page(cover);writer.add_page(opening.pages[1])
for page in before.pages[2:]:writer.add_page(page)
writer.add_metadata({'/Title':'Hệ thống mô phỏng giao thông — Báo cáo KMA','/Author':''})
temp_pdf=REV/'updated.pdf'
with temp_pdf.open('wb') as f:writer.write(f)

# Visual and package evidence: preserve all pages after the opening exactly.
pdf=pdfium.PdfDocument(str(temp_pdf));oldpdf=pdfium.PdfDocument(str(REV/'before.pdf'))
pixel_changes=[]
for i in range(len(pdf)):
    img=pdf[i].render(scale=1.5).to_pil()
    old=oldpdf[i].render(scale=1.5).to_pil()
    if ImageChops.difference(img,old).getbbox():pixel_changes.append(i+1)
    if i in [0,1,2,35]:img.save(REV/f'page-{i+1:02}.png')
assert len(pdf)==36 and pixel_changes==[1,2],pixel_changes
saved=PdfReader(temp_pdf);cover_text=saved.pages[0].extract_text()
for expected in [TITLE1,TITLE2,'HỌC VIỆN KỸ THUẬT MẬT MÃ','Trần Hồng Quang','Bùi Quốc Trung','Đỗ Anh Hoàng']:
    assert expected in cover_text,expected
for unwanted in replacements:assert unwanted not in cover_text,unwanted
for p in [REF_DOCX,REF_PDF]:assert hashlib.sha256(p.read_bytes()).hexdigest()==hashes_before[str(p)]
shutil.copy2(temp_docx,FINAL_DOCX);shutil.copy2(temp_pdf,FINAL_PDF)
result={'pages':36,'changed_pdf_pages':pixel_changes,'cover_assets_copied':assets,
        'cover_title':[TITLE1,TITLE2],'original_reference_unchanged':True,
        'word_note':'Native original cover elements/formatting copied; Word/LibreOffice pagination unavailable on host.',
        'docx_bytes':FINAL_DOCX.stat().st_size,'pdf_bytes':FINAL_PDF.stat().st_size}
(REV/'qa.json').write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8')
print(json.dumps(result,ensure_ascii=False,indent=2))
