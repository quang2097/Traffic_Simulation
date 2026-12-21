"""Scoped student-list revision, preserving the approved KMA cover and body."""
from pathlib import Path
from copy import deepcopy
from zipfile import ZipFile
from io import BytesIO
import json
import shutil
import subprocess
import time
from lxml import etree
from PIL import ImageChops, ImageDraw
from pypdf import PdfReader, PdfWriter
from pypdf.generic import ContentStream
import pypdfium2 as pdfium
from reportlab.pdfgen.canvas import Canvas
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont

HERE = Path(__file__).resolve().parent
OUT = HERE.parents[1]
DOCX = OUT / 'Bao_cao_mo_phong_giao_thong_mo_rong_bia_KMA.docx'
PDF = DOCX.with_suffix('.pdf')
WORK = HERE / 'student-names' / str(time.time_ns())
WORK.mkdir(parents=True)
PRIOR_NATIVE = Path((HERE / 'native_pdf_path.txt').read_text(encoding='utf-8'))
OLD = [
    'Trịnh Việt Cường - CT080209',
    'Đỗ Anh Hoàng - CT080226',
    'Bùi Tuấn Hải - CT080218',
    'Trần Hồng Quang - CT080245',
]
NEW = [
    'Trần Hồng Quang - CT080245',
    'Trịnh Việt Cường - CT080209',
    'Đỗ Anh Hoàng - CT080226',
    'Bùi Tuấn Hải - CT080218',
]
NS = {'w': 'http://schemas.openxmlformats.org/wordprocessingml/2006/main'}
W = '{' + NS['w'] + '}'
def text(element):
    return ''.join(element.xpath('.//w:t/text()', namespaces=NS))
def canonical(element):
    return etree.tostring(element, method='c14n', exclusive=True)

shutil.copy2(DOCX, WORK / 'before.docx')
shutil.copy2(PDF, WORK / 'before.pdf')
with ZipFile(DOCX) as source:
    entries = [(entry, source.read(entry.filename)) for entry in source.infolist()]
parts = {entry.filename: data for entry, data in entries}
root = etree.fromstring(parts['word/document.xml'])
body = root.find('w:body', NS)
old_body = deepcopy(body)
students = [p for p in body if text(p) in OLD]
assert [text(p) for p in students] == OLD
assert all(len(p.xpath('.//w:t', namespaces=NS)) == 1 for p in students)
position = body.index(students[0])
assert position == 18
for paragraph, name in zip(students, NEW):
    paragraph.xpath('.//w:t', namespaces=NS)[0].text = name
assert [text(p) for p in list(body)[18:22]] == NEW
assert [canonical(p) for p in list(old_body)[22:]] == [canonical(p) for p in list(body)[22:]]
assert [canonical(p) for p in list(old_body)[:18]] == [canonical(p) for p in list(body)[:18]]
parts['word/document.xml'] = etree.tostring(root, encoding='UTF-8', xml_declaration=True, standalone=True)
updated_docx = WORK / DOCX.name
with ZipFile(updated_docx, 'w') as target:
    for entry, original in entries:
        target.writestr(entry, parts[entry.filename])
with ZipFile(updated_docx) as target:
    assert all(target.read(entry.filename) == original for entry, original in entries if entry.filename != 'word/document.xml')

# Replace the four student text-showing operators, retaining all other cover
# text and vector graphics. No old student names remain under an overlay.
original = PdfReader(WORK / 'before.pdf')
writer = PdfWriter()
writer.clone_document_from_reader(original)
cover = writer.pages[0]
stream = ContentStream(cover.get_contents(), writer)
operations = []
y = None
removed = []
for operands, operator in stream.operations:
    if operator == b'BT':
        y = None
    elif operator == b'Td':
        y = float(operands[1])
    elif operator == b'Tm':
        y = float(operands[5])
    if operator in (b'Tj', b'TJ') and y is not None and any(abs(y - value) < .001 for value in [328.039, 308.889, 289.739, 270.589]):
        removed.append(y)
        continue
    operations.append((operands, operator))
assert len(removed) == 4 and all(abs(a-b)<.001 for a,b in zip(removed,[328.039,308.889,289.739,270.589])), removed
stream.operations = operations
cover.replace_contents(stream)
pdfmetrics.registerFont(TTFont('KMAStudentBold', r'C:\Windows\Fonts\timesbd.ttf'))
overlay_bytes = BytesIO()
canvas = Canvas(overlay_bytes, pagesize=(float(cover.mediabox.width), float(cover.mediabox.height)))
canvas.setFont('KMAStudentBold', 13)
for index, name in enumerate(NEW):
    canvas.drawString(220.95, 328.039 - 19.15 * index, name)
canvas.save()
cover.merge_page(PdfReader(overlay_bytes).pages[0])
updated_pdf = WORK / PDF.name
with updated_pdf.open('wb') as output:
    writer.write(output)
saved = PdfReader(updated_pdf)
assert len(saved.pages) == len(original.pages) == 94
cover_text = saved.pages[0].extract_text()
for name in NEW:
    assert cover_text.count(name) == 1, name
assert 'Bùi Quốc Trung' not in cover_text
assert all(saved.pages[n].get_contents().get_data() == original.pages[n].get_contents().get_data() for n in range(1, 94))

old_raster = pdfium.PdfDocument(str(WORK / 'before.pdf'))
new_raster = pdfium.PdfDocument(str(updated_pdf))
old_image = old_raster[0].render(scale=1.35).to_pil().convert('RGB')
new_image = new_raster[0].render(scale=1.35).to_pil().convert('RGB')
new_image.save(WORK / 'updated-pdf-cover.png')
diff = ImageChops.difference(old_image, new_image)
cover_difference_bounds = diff.getbbox()
ImageDraw.Draw(diff).rectangle((int(217 * 1.35), int(500 * 1.35), int(425 * 1.35), int(578 * 1.35)), fill='black')
assert diff.getbbox() is None, diff.getbbox()

# Render the actual edited Word package using the established private Windows
# Writer profile. Body pages must remain pixel-identical to the reviewed report.
native_dir = WORK / 'native'
native_dir.mkdir()
command = [r'C:\Program Files\LibreOffice\program\soffice.com',
           '-env:UserInstallation=' + (WORK / 'lo-profile').as_uri(),
           '--headless', '--convert-to', 'pdf', '--outdir', str(native_dir), str(updated_docx)]
process = subprocess.run(command, capture_output=True, text=True, encoding='utf-8', errors='replace', timeout=180)
(WORK / 'native-export.log').write_text(process.stdout + '\n' + process.stderr, encoding='utf-8')
assert process.returncode == 0, process.stdout + process.stderr
native_pdf = native_dir / PDF.name
assert native_pdf.exists()
native = pdfium.PdfDocument(str(native_pdf))
assert len(native) == 94
native[0].render(scale=1.35).to_pil().save(WORK / 'updated-word-cover.png')
prior_native = pdfium.PdfDocument(str(PRIOR_NATIVE))
body_differences = []
for index in range(1, 94):
    raster = native[index].render(scale=1.35).to_pil().convert('RGB')
    expected = prior_native[index].render(scale=1.35).to_pil().convert('RGB')
    if ImageChops.difference(raster, expected).getbbox():
        body_differences.append(index + 1)
        raster.save(WORK / f'native-page-{index + 1:03}.png')
assert not body_differences, body_differences

result = {'work': str(WORK), 'staged_docx': str(updated_docx), 'staged_pdf': str(updated_pdf),
          'names': NEW, 'pages': 94, 'native_body_changed_pages': body_differences,
          'all_non_document_xml_package_parts_unchanged': True,
          'word_body_xml_unchanged': True, 'pdf_body_content_streams_unchanged': True,
          'pdf_cover_changed_only_in_student_name_area': True,
          'cover_pixel_difference_bounds': cover_difference_bounds,
          'removed_pdf_text_operators': len(removed)}
(WORK / 'qa.json').write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding='utf-8')
(HERE / 'student-names-latest.json').write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding='utf-8')
print(json.dumps(result, ensure_ascii=False, indent=2))
