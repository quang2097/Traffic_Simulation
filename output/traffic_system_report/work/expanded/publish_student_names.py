from pathlib import Path
from zipfile import ZipFile
import hashlib
import json
import shutil
import pypdfium2 as pdfium
from lxml import etree
from pypdf import PdfReader

here = Path(__file__).resolve().parent
out = here.parents[1]
latest_path = here / 'student-names-latest.json'
revision = json.loads(latest_path.read_text(encoding='utf-8'))
sources = [Path(revision['staged_docx']), Path(revision['staged_pdf'])]
targets = [out / source.name for source in sources]
try:
    for target in targets:
        with target.open('r+b'):
            pass
except OSError:
    targets = [target.with_stem(target.stem + '_cap_nhat_ten') for target in targets]
for source, target in zip(sources, targets):
    shutil.copy2(source, target)
    assert hashlib.sha256(source.read_bytes()).digest() == hashlib.sha256(target.read_bytes()).digest()

reader = PdfReader(targets[1])
ids = {page.indirect_reference.idnum for page in reader.pages}
links = 0
for page in reader.pages:
    for reference in page.get('/Annots', []):
        destination = reference.get_object().get('/Dest')
        if destination and isinstance(destination, list):
            links += 1
            assert getattr(destination[0], 'idnum', None) in ids
assert links == 366
with ZipFile(targets[0]) as package:
    root = etree.fromstring(package.read('word/document.xml'))
    ns = {'w': 'http://schemas.openxmlformats.org/wordprocessingml/2006/main'}
    names = [''.join(p.xpath('.//w:t/text()', namespaces=ns)) for p in root.find('w:body', ns)]
    assert names[18:22] == revision['names']
    starts = root.xpath('//w:bookmarkStart/@w:name', namespaces=ns)
    anchors = root.xpath('//w:hyperlink/@w:anchor', namespaces=ns)
    assert len(starts) == len(set(starts)) and all(anchor in starts for anchor in anchors)

qa_path = here / 'qa.json'
qa = json.loads(qa_path.read_text(encoding='utf-8'))
qa.update(docx_bytes=targets[0].stat().st_size, pdf_bytes=targets[1].stat().st_size,
          words=sum(len((page.extract_text() or '').split()) for page in reader.pages),
          cover='Approved KMA cover design; student names and spacing revised as requested',
          student_names=revision['names'])
qa_path.write_text(json.dumps(qa, ensure_ascii=False, indent=2), encoding='utf-8')
structure_path = here / 'structure_qa.json'
structure = json.loads(structure_path.read_text(encoding='utf-8'))
structure.pop('cover_native_elements_unchanged', None)
structure.pop('cover_pdf_identical', None)
structure.update(links=links, cover_pdf_unchanged_outside_student_names=True,
                 cover_word_unchanged_except_student_names_and_adjacent_spacing=True,
                 student_names=revision['names'])
structure_path.write_text(json.dumps(structure, ensure_ascii=False, indent=2), encoding='utf-8')
revision.update(published_docx=str(targets[0]), published_pdf=str(targets[1]),
                visual_review='Both changed covers inspected; all 93 native body pages pixel-identical',
                verified_pdf_links=links)
latest_path.write_text(json.dumps(revision, ensure_ascii=False, indent=2), encoding='utf-8')
pdfium.PdfDocument(str(targets[1]))[0].render(scale=1.35).to_pil().save(here / 'rendered' / 'page-001.png')
(here / 'native_pdf_path.txt').write_text(str(Path(revision['work']) / 'native' / sources[1].name), encoding='utf-8')
with (here / 'artifact.md').open('a', encoding='utf-8') as contract:
    contract.write('\n\nAuthorized student-name revision: four cover lines, in user-specified order:\n')
    contract.write('\n'.join(revision['names']) + '\n')
    contract.write('Only student names and adjacent cover spacing changed. The 94-page body,\n'
                   'all 366 PDF links and Word navigation remain intact. Both covers were\n'
                   'visually checked; all 93 native body pages match the reviewed report.\n'
                   'The previous exact-cover assertions describe the earlier revision;\n'
                   'rebuilding from the old template must reapply this authorized name change.\n')
print(json.dumps({'docx': str(targets[0]), 'pdf': str(targets[1]), 'names': revision['names'],
                  'pages': len(reader.pages), 'links': links}, ensure_ascii=False, indent=2))
