"""Re-export cached Word fields and prepare every-page visual review."""
import json
from pathlib import Path
from PIL import Image, ImageChops, ImageDraw, ImageFont
import pypdfium2 as pdfium
from pypdf import PdfReader
import build_expanded as b

b.export_pdf()
pdf = pdfium.PdfDocument(str(b.PDF))
changed = []
for index in range(len(pdf)):
    target = b.RENDER / f'page-{index + 1:03}.png'
    current = pdf[index].render(scale=1.35).to_pil().convert('RGB')
    if not target.exists() or ImageChops.difference(current, Image.open(target).convert('RGB')).getbbox():
        changed.append(index + 1)
        current.save(target)

review = b.HERE / 'review-pairs'
review.mkdir(exist_ok=True)
for old in review.glob('pair-*.png'):
    old.unlink()
font = ImageFont.truetype('C:/Windows/Fonts/arial.ttf', 20)
for index in range(0, len(pdf), 2):
    pages = [Image.open(b.RENDER / f'page-{n + 1:03}.png').convert('RGB') for n in range(index, min(index + 2, len(pdf)))]
    width = sum(p.width for p in pages) + 20 * (len(pages) + 1)
    height = max(p.height for p in pages) + 60
    sheet = Image.new('RGB', (width, height), '#dddddd')
    draw = ImageDraw.Draw(sheet)
    left = 20
    for offset, page in enumerate(pages):
        draw.text((left, 10), f'Trang {index + offset + 1}', font=font, fill='black')
        sheet.paste(page, (left, 40))
        left += page.width + 20
    sheet.save(review / f'pair-{index + 1:03}.png')

qa = json.loads((b.HERE / 'qa.json').read_text(encoding='utf-8'))
reader = PdfReader(b.PDF)
qa.update(pages=len(pdf), words=sum(len((p.extract_text() or '').split()) for p in reader.pages),
          docx_bytes=b.DOCX.stat().st_size, pdf_bytes=b.PDF.stat().st_size)
(b.HERE / 'qa.json').write_text(json.dumps(qa, ensure_ascii=False, indent=2), encoding='utf-8')
result = {'pages': len(pdf), 'changed_rendered_pages_after_cached_field_export': changed,
          'review_pair_count': len(list(review.glob('pair-*.png')))}
(b.HERE / 'cached_native_render.json').write_text(json.dumps(result, indent=2), encoding='utf-8')
print(json.dumps(result))
