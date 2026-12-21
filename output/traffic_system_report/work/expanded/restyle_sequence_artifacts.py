"""Replace only four sequence-diagram images in the approved report."""
from pathlib import Path
from zipfile import ZipFile
from io import BytesIO
import hashlib
import json
import shutil
import subprocess
import time
import zlib
from PIL import Image, ImageChops, ImageStat
from pypdf import PdfReader, PdfWriter
from pypdf.generic import NameObject, NumberObject
import pypdfium2 as pdfium

HERE = Path(__file__).resolve().parent
OUT = HERE.parents[1]
DOCX = OUT / 'Bao_cao_mo_phong_giao_thong_mo_rong_bia_KMA.docx'
PDF = DOCX.with_suffix('.pdf')
WORK = HERE / 'sequence-style' / str(time.time_ns())
WORK.mkdir(parents=True)
MEDIA = {'sequence_env.png': 'word/media/image6.png',
         'sequence_policy.png': 'word/media/image7.png',
         'sequence_import.png': 'word/media/image8.png',
         'sequence_config.png': 'word/media/image9.png'}
EXPECTED_PAGES = [42, 43, 44]
shutil.copy2(DOCX, WORK / 'before.docx')
shutil.copy2(PDF, WORK / 'before.pdf')
with ZipFile(DOCX) as source:
    entries = [(entry, source.read(entry.filename)) for entry in source.infolist()]
parts = {entry.filename: data for entry, data in entries}
old_images, new_images = {}, {}
for asset, media in MEDIA.items():
    old_images[asset] = Image.open(BytesIO(parts[media])).convert('RGB')
    new_images[asset] = Image.open(HERE / 'assets' / asset).convert('RGB')
    assert old_images[asset].size == new_images[asset].size
    parts[media] = (HERE / 'assets' / asset).read_bytes()
updated_docx = WORK / DOCX.name
with ZipFile(updated_docx, 'w') as target:
    for entry, original in entries:
        target.writestr(entry, parts[entry.filename])
with ZipFile(updated_docx) as target:
    assert all(target.read(entry.filename) == original for entry, original in entries if entry.filename not in MEDIA.values())

original = PdfReader(WORK / 'before.pdf')
candidate_images = [image for image in original.pages[41].images if image.image.width == 1650]
matched = {}
scores = {}
for asset, image in old_images.items():
    candidates = []
    for candidate in candidate_images:
        decoded = candidate.image.convert('RGB')
        if image.size == decoded.size:
            score = sum(ImageStat.Stat(ImageChops.difference(image, decoded)).mean)/3
            candidates.append((score, candidate.name.rsplit('.', 1)[0]))
    candidates.sort()
    assert candidates and candidates[0][0] < 4, (asset, candidates)
    if len(candidates) > 1:
        assert candidates[1][0] > max(1, candidates[0][0]*3), (asset, candidates)
    matched[asset] = '/' + candidates[0][1]
    scores[asset] = candidates[0][0]
assert len(set(matched.values())) == 4

writer = PdfWriter()
writer.clone_document_from_reader(original)
resources = writer.pages[41]['/Resources']['/XObject']
for asset, resource_name in matched.items():
    image = new_images[asset]
    obj = resources[resource_name].get_object()
    assert int(obj['/Width']) == image.width and int(obj['/Height']) == image.height
    for key in ['/DecodeParms', '/Decode', '/SMask', '/Mask', '/Matte']:
        obj.pop(key, None)
    obj[NameObject('/Filter')] = NameObject('/FlateDecode')
    obj[NameObject('/ColorSpace')] = NameObject('/DeviceRGB')
    obj[NameObject('/BitsPerComponent')] = NumberObject(8)
    obj._data = zlib.compress(image.tobytes())
    obj.decoded_self = None
updated_pdf = WORK / PDF.name
with updated_pdf.open('wb') as target:
    writer.write(target)
final = PdfReader(updated_pdf)
assert len(final.pages) == len(original.pages) == 94
for old, new in zip(original.pages, final.pages):
    assert old.get_contents().get_data() == new.get_contents().get_data()
    assert old.extract_text() == new.extract_text()
ids = {page.indirect_reference.idnum for page in final.pages}
links = 0
for page in final.pages:
    for reference in page.get('/Annots', []):
        destination = reference.get_object().get('/Dest')
        if destination and isinstance(destination, list):
            links += 1
            assert getattr(destination[0], 'idnum', None) in ids
assert links == 366

old_raster = pdfium.PdfDocument(str(WORK / 'before.pdf'))
new_raster = pdfium.PdfDocument(str(updated_pdf))
changed_pages = []
for index in range(94):
    old = old_raster[index].render(scale=1.35).to_pil().convert('RGB')
    new = new_raster[index].render(scale=1.35).to_pil().convert('RGB')
    if ImageChops.difference(old, new).getbbox():
        changed_pages.append(index+1)
        new.save(WORK / f'updated-pdf-page-{index+1:03}.png')
assert changed_pages == EXPECTED_PAGES, changed_pages

# Verify that the unchanged picture extents also preserve Word pagination.
native_dir = WORK / 'native'
native_dir.mkdir()
command = [r'C:\Program Files\LibreOffice\program\soffice.com',
           '-env:UserInstallation=' + (WORK / 'lo-profile').as_uri(),
           '--headless', '--convert-to', 'pdf', '--outdir', str(native_dir), str(updated_docx)]
process = subprocess.run(command, capture_output=True, text=True, encoding='utf-8', errors='replace', timeout=180)
(WORK / 'native-export.log').write_text(process.stdout+'\n'+process.stderr, encoding='utf-8')
assert process.returncode == 0, process.stdout+process.stderr
native_pdf = native_dir / PDF.name
native = pdfium.PdfDocument(str(native_pdf))
assert len(native) == 94
native_changes = []
for index in range(1, 94):
    before = old_raster[index].render(scale=1.35).to_pil().convert('RGB')
    after = native[index].render(scale=1.35).to_pil().convert('RGB')
    if ImageChops.difference(before, after).getbbox():
        native_changes.append(index+1)
        after.save(WORK / f'updated-word-page-{index+1:03}.png')
assert native_changes == EXPECTED_PAGES, native_changes

result = {'work': str(WORK), 'staged_docx': str(updated_docx), 'staged_pdf': str(updated_pdf),
          'pages': 94, 'diagrams': list(MEDIA), 'pdf_images': matched,
          'pdf_old_image_match_mean_errors': scores, 'changed_pdf_pages': changed_pages,
          'changed_native_word_body_pages': native_changes, 'links': links,
          'all_word_parts_except_four_images_unchanged': True,
          'all_pdf_page_content_streams_and_text_unchanged': True,
          'cover_and_four_student_names_unchanged': True}
(WORK / 'qa.json').write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding='utf-8')
(HERE / 'sequence-style-latest.json').write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding='utf-8')
print(json.dumps(result, ensure_ascii=False, indent=2))
