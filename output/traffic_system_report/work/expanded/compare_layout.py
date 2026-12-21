"""Check pagination repair against the already reviewed page images."""
from pathlib import Path
import json
from PIL import Image, ImageChops
from pypdf import PdfReader

here = Path(__file__).resolve().parent
pdf = here.parent.parent / 'Bao_cao_mo_phong_giao_thong_mo_rong_bia_KMA.pdf'
count = len(PdfReader(pdf).pages)
assert count == 94, count
changed = []
for number in range(1, count + 1):
    prior_number = number if number <= 44 else number + 1
    old = Image.open(here / 'before-layout-fix' / f'page-{prior_number:03}.png').convert('RGB')
    new = Image.open(here / 'rendered' / f'page-{number:03}.png').convert('RGB')
    bounds = (0, 0, new.width, new.height - 70)
    if ImageChops.difference(old.crop(bounds), new.crop(bounds)).getbbox():
        changed.append(number)
result = {'pages': count, 'previous_pages': 95, 'removed_orphan_page': 45,
          'body_pixel_differences_excluding_page_number_footer': changed,
          'previous_visual_review_pages': list(range(1, 96))}
(here / 'layout_comparison.json').write_text(json.dumps(result, indent=2), encoding='utf-8')
print(json.dumps(result))
