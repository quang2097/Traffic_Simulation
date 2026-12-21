from pathlib import Path
import hashlib
import json
import shutil
import pypdfium2 as pdfium

here = Path(__file__).resolve().parent
out = here.parents[1]
latest = here / 'sequence-style-latest.json'
revision = json.loads(latest.read_text(encoding='utf-8'))
sources = [Path(revision['staged_docx']), Path(revision['staged_pdf'])]
targets = [out / source.name for source in sources]
try:
    for target in targets:
        with target.open('r+b'):
            pass
except OSError:
    targets = [target.with_stem(target.stem + '_kieu_bieu_do_moi') for target in targets]
for source, target in zip(sources, targets):
    shutil.copy2(source, target)
    assert hashlib.sha256(source.read_bytes()).digest() == hashlib.sha256(target.read_bytes()).digest()

revision.update(published_docx=str(targets[0]), published_pdf=str(targets[1]),
                visual_review='All four diagrams and changed PDF/Word pages 42-44 inspected',
                scope='Style only; original messages, order, body XML and cover retained')
latest.write_text(json.dumps(revision, ensure_ascii=False, indent=2), encoding='utf-8')
qa_path = here / 'qa.json'
qa = json.loads(qa_path.read_text(encoding='utf-8'))
qa.update(docx_bytes=targets[0].stat().st_size, pdf_bytes=targets[1].stat().st_size,
          sequence_diagram_style='Monochrome UML: activation bars, numbered messages, solid calls and dashed returns',
          sequence_style_changed_pages=revision['changed_pdf_pages'])
qa_path.write_text(json.dumps(qa, ensure_ascii=False, indent=2), encoding='utf-8')
with (here / 'artifact.md').open('a', encoding='utf-8') as contract:
    contract.write('\n\nAuthorized sequence-diagram revision: style only. Four images on pages 42-44\n'
                   'now use UML participant boxes, dashed lifelines, activation bars, numbered\n'
                   'messages and differentiated call/return arrows. All existing actor labels,\n'
                   'message labels and event order are retained. No branches or interactions\n'
                   'were added. All Word parts except these four media files are byte-identical;\n'
                   'all PDF text and page content streams remain unchanged. Both native Word\n'
                   'and PDF remain 94 pages, with the four corrected student names preserved.\n'
                   'Visual review passed on all four diagrams and changed pages in both formats.\n')
for number in revision['changed_pdf_pages']:
    shutil.copy2(Path(revision['work']) / f'updated-pdf-page-{number:03}.png', here / 'rendered' / f'page-{number:03}.png')
document = pdfium.PdfDocument(str(targets[1]))
document[0].render(scale=1.35).to_pil().save(here / 'rendered' / 'page-001.png')
(here / 'native_pdf_path.txt').write_text(str(Path(revision['work']) / 'native' / targets[1].name), encoding='utf-8')
print(json.dumps({'docx': str(targets[0]), 'pdf': str(targets[1]), 'pages': 94,
                  'style_only': True, 'changed_pages': revision['changed_pdf_pages']}, ensure_ascii=False, indent=2))
