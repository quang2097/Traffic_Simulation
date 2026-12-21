"""Monochrome UML styling for the report's existing sequence messages."""
import re
from PIL import Image, ImageDraw, ImageFont

REGULAR = 'C:/Windows/Fonts/arial.ttf'
BOLD = 'C:/Windows/Fonts/arialbd.ttf'

def font(size, bold=False):
    return ImageFont.truetype(BOLD if bold else REGULAR, size)

def wrap(draw, text, face, width):
    lines, line = [], ''
    for word in text.split():
        pieces = re.findall(r'[^/]+/?', word) if '/' in word and draw.textlength(word, font=face) > width*.75 else [word]
        for index, piece in enumerate(pieces):
            candidate = (line + (' ' if index == 0 else '') + piece).strip()
            if line and draw.textlength(candidate, font=face) > width:
                lines.append(line)
                line = piece
            else:
                line = candidate
    return lines + ([line] if line else [])

def dash(draw, start, end, fill='black', width=3, dash_length=16, gap=11):
    x1, y1 = start
    x2, y2 = end
    distance = ((x2-x1)**2 + (y2-y1)**2)**.5
    if not distance:
        return
    dx, dy = (x2-x1)/distance, (y2-y1)/distance
    position = 0
    while position < distance:
        stop = min(position + dash_length, distance)
        draw.line((x1+dx*position, y1+dy*position, x1+dx*stop, y1+dy*stop), fill=fill, width=width)
        position += dash_length + gap

def draw_sequence(actors, messages, returns=()):
    # Retain the original pixel dimensions and aspect ratio, so only the
    # diagram artwork changes in Word and in the approved PDF pagination.
    width, height = 1650, 200 + 115 * len(messages)
    image = Image.new('RGB', (width, height), 'white')
    draw = ImageDraw.Draw(image)
    centres = [150 + i * (width-300)/(len(actors)-1) for i in range(len(actors))]
    user_actor = actors[0] == 'Người dùng'
    ys = [(245 if user_actor else 200) + 115*i for i in range(len(messages))]
    for i, (x, label) in enumerate(zip(centres, actors)):
        if i == 0 and user_actor:
            draw.ellipse((x-18, 12, x+18, 48), outline='black', width=3)
            draw.line((x, 48, x, 87), fill='black', width=3)
            draw.line((x-32, 64, x+32, 64), fill='black', width=3)
            draw.line((x, 87, x-27, 112), fill='black', width=3)
            draw.line((x, 87, x+27, 112), fill='black', width=3)
            face = font(29)
            draw.text((x, 119), label, font=face, fill='black', anchor='mt')
            line_start = 158
        else:
            draw.rectangle((x-140, 25, x+140, 111), fill='white', outline='black', width=3)
            face = font(29, True)
            lines = wrap(draw, label, face, 260)
            top = 68 - len(lines)*35/2
            for line in lines:
                draw.text((x, top), line, font=face, fill='black', anchor='mt')
                top += 35
            line_start = 112
        dash(draw, (x, line_start), (x, height-25), fill='#666666', width=2, dash_length=15, gap=11)

    # Execution specifications: use the same participating lifelines and the
    # existing event span; no extra interactions or branches are introduced.
    active = {}
    for actor in range(len(actors)):
        events = [ys[i] for i, (a, b, _) in enumerate(messages) if actor in (a, b)]
        if events and not (actor == 0 and user_actor):
            first, last = min(events)-12, max(events)+34
            active[actor] = (first, last)
            x = centres[actor]
            draw.rectangle((x-10, first, x+10, last), fill='white', outline='black', width=3)

    for number, (a, b, label) in enumerate(messages, 1):
        y = ys[number-1]
        direction = 1 if centres[b] > centres[a] else -1
        start = centres[a] + direction*(10 if a in active else 0)
        end = centres[b] - direction*(10 if b in active else 0)
        returned = number-1 in returns
        if returned:
            dash(draw, (start, y), (end, y), width=3)
            draw.line((end-direction*17, y-9, end, y, end-direction*17, y+9), fill='black', width=3)
        else:
            draw.line((start, y, end, y), fill='black', width=3)
            draw.polygon([(end, y), (end-direction*19, y-9), (end-direction*19, y+9)], fill='black')
        face = font(29)
        lines = wrap(draw, f'{number}. {label}', face, abs(end-start)-40)
        while len(lines) > 2 and face.size > 25:
            face = font(face.size-1)
            lines = wrap(draw, f'{number}. {label}', face, abs(end-start)-40)
        assert len(lines) <= 2, label
        line_height = face.size + 6
        top = y - len(lines)*line_height - 12
        middle = (start+end)/2
        for line in lines:
            bounds = draw.textbbox((middle, top), line, font=face, anchor='mt')
            draw.rectangle((bounds[0]-4, bounds[1]-2, bounds[2]+4, bounds[3]+2), fill='white')
            draw.text((middle, top), line, font=face, fill='black', anchor='mt')
            top += line_height
    return image

RETURN_MESSAGES = {
    'sequence_env.png': (3, 6, 7),
    'sequence_policy.png': (2,),
    'sequence_import.png': (3, 5),
    'sequence_config.png': (3, 7),
}
