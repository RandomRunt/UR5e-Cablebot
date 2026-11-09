"""Render the editable draw.io source and embed it in both PNG previews.

Ubuntu 22.04 / system Python 3.10, with python3-pil and fonts-dejavu-core.
Edit system_architecture.drawio, then run this script. --check validates the
existing previews without modifying them. No ROS nodes or hardware are started.
This renderer supports the plain-text rectangles, circles and routed connectors
used by this diagram; unsupported shapes fail rather than render incorrectly.
"""
import argparse
from functools import lru_cache
import math
from pathlib import Path
from urllib.parse import quote, unquote
import xml.etree.ElementTree as ET

from PIL import Image, ImageDraw, ImageFont, PngImagePlugin

ROOT = Path(__file__).resolve().parent
SOURCE = ROOT / 'system_architecture.drawio'
PREVIEWS = (ROOT / 'system_architecture.drawio.png', ROOT / 'system_architecture.png')
SCALE = 2


def style(cell):
    return dict(part.split('=', 1) for part in cell.get('style', '').split(';') if '=' in part)


@lru_cache(None)
def font(size, bold):
    name = 'DejaVuSans-Bold.ttf' if bold else 'DejaVuSans.ttf'
    return ImageFont.truetype('/usr/share/fonts/truetype/dejavu/' + name, size * SCALE)


def load():
    xml = SOURCE.read_text(encoding='utf-8')
    model = ET.fromstring(xml).find('.//mxGraphModel')
    cells = model.findall('./root/mxCell')
    ids = {c.get('id'): c for c in cells}
    assert len(ids) == len(cells), 'Duplicate cell IDs'
    page = (int(model.get('pageWidth')), int(model.get('pageHeight')))
    bounds = {}

    def rectangle(cell):
        key = cell.get('id')
        if key in bounds:
            return bounds[key]
        g = cell.find('mxGeometry')
        x, y = float(g.get('x', 0)), float(g.get('y', 0))
        w, h = float(g.get('width')), float(g.get('height'))
        parent = ids[cell.get('parent')]
        if parent.get('vertex') == '1':
            px, py, pw, ph = rectangle(parent)
            assert x >= 0 and y >= 0 and x + w <= pw and y + h <= ph, key + ': outside parent'
            x, y = x + px, y + py
        assert x >= 0 and y >= 0 and x + w <= page[0] and y + h <= page[1], key + ': outside page'
        bounds[key] = (x, y, w, h)
        return bounds[key]

    for cell in cells:
        if cell.get('parent'):
            assert cell.get('parent') in ids, 'Missing parent: ' + cell.get('id')
        if cell.get('vertex') == '1':
            _, _, w, h = rectangle(cell)
            shape = style(cell).get('shape', 'rectangle')
            assert shape in ('rectangle', 'ellipse'), shape
            if shape == 'ellipse':
                assert w == h, cell.get('id') + ': node must be circular'
        if cell.get('edge') == '1':
            for key in ('source', 'target'):
                assert cell.get(key) in ids, cell.get('id') + ': missing ' + key
    return xml, cells, ids, bounds, page


def render(cells, bounds, page):
    image = Image.new('RGB', tuple(v * SCALE for v in page), 'white')
    draw = ImageDraw.Draw(image)
    text_blocks = []
    for cell in cells:
        if cell.get('vertex') != '1':
            continue
        s = style(cell)
        x, y, w, h = bounds[cell.get('id')]
        box = tuple(v * SCALE for v in (x, y, x + w, y + h))
        fill = None if s.get('fillColor') == 'none' else s.get('fillColor', '#ffffff')
        stroke = None if s.get('strokeColor') == 'none' else s.get('strokeColor', '#52677d')
        width = max(1, round(float(s.get('strokeWidth', 2)) * SCALE))
        if fill is None and stroke is None:
            pass  # Plain text: Pillow otherwise outlines it with the default ink.
        elif s.get('shape') == 'ellipse':
            draw.ellipse(box, fill=fill, outline=stroke, width=width)
        else:
            draw.rounded_rectangle(box, radius=12 * SCALE, fill=fill, outline=stroke, width=width)
        text_blocks.append((cell, s, x, y, w, h))

    def arrow(end, previous, color):
        angle = math.atan2(end[1] - previous[1], end[0] - previous[0])
        points = [end] + [(end[0] - 13 * math.cos(angle + delta),
                          end[1] - 13 * math.sin(angle + delta)) for delta in (-0.42, 0.42)]
        draw.polygon([(x * SCALE, y * SCALE) for x, y in points], fill=color)

    for cell in cells:
        if cell.get('edge') != '1':
            continue
        s = style(cell)
        sx, sy, sw, sh = bounds[cell.get('source')]
        tx, ty, tw, th = bounds[cell.get('target')]
        start = (sx + sw * float(s.get('exitX', 1)), sy + sh * float(s.get('exitY', 0.5)))
        end = (tx + tw * float(s.get('entryX', 0)), ty + th * float(s.get('entryY', 0.5)))
        points = [start] + [(float(p.get('x')), float(p.get('y')))
                            for p in cell.findall('./mxGeometry/Array/mxPoint')] + [end]
        points = [p for i, p in enumerate(points) if i == 0 or p != points[i - 1]]
        color = s.get('strokeColor', '#52677d')
        draw.line([(x * SCALE, y * SCALE) for x, y in points], fill=color,
                  width=round(float(s.get('strokeWidth', 2)) * SCALE), joint='curve')
        arrow(points[-1], points[-2], color)
        if s.get('startArrow') == 'block':
            arrow(points[0], points[1], color)

    for cell, s, x, y, w, h in text_blocks:
        value = cell.get('value', '')
        if not value:
            continue
        size = int(s.get('fontSize', 20))
        face = font(size, s.get('fontStyle') == '1')
        padding = float(s.get('spacing', 12))
        available = (w - 2 * padding) * SCALE
        lines = []
        for paragraph in value.split('\n'):
            line = ''
            for word in paragraph.split():
                candidate = (line + ' ' + word).strip()
                if draw.textlength(candidate, font=face) <= available:
                    line = candidate
                    continue
                if line:
                    lines.append(line)
                line = word
                assert draw.textlength(word, font=face) <= available, cell.get('id') + ': word too wide: ' + word
            lines.append(line)
        gap = (size + 5) * SCALE
        height = len(lines) * gap
        assert height <= (h - 2 * padding) * SCALE, cell.get('id') + ': text too tall'
        if s.get('verticalAlign') == 'top':
            top = (y + float(s.get('spacingTop', padding))) * SCALE
        else:
            top = (y + h / 2) * SCALE - height / 2
        align = s.get('align', 'center')
        for index, line in enumerate(lines):
            px = (x + padding) * SCALE if align == 'left' else (x + w / 2) * SCALE
            draw.text((px, top + index * gap + gap / 2), line, font=face,
                      fill=s.get('fontColor', '#263648'), anchor='lm' if align == 'left' else 'mm')
    return image


def check_previews(xml, page):
    for path in PREVIEWS:
        with Image.open(path) as image:
            assert image.size == tuple(v * SCALE for v in page), str(path) + ': wrong dimensions'
            assert unquote(image.info.get('mxfile', '')) == xml, str(path) + ': stale editable XML'
            assert ET.fromstring(unquote(image.info['mxfile'])).tag == 'mxfile'
    assert PREVIEWS[0].read_bytes() == PREVIEWS[1].read_bytes(), 'Preview aliases differ'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--check', action='store_true', help='Validate geometry and existing PNG previews')
    args = parser.parse_args()
    xml, cells, ids, bounds, page = load()
    if not args.check:
        image = render(cells, bounds, page)
        metadata = PngImagePlugin.PngInfo()
        metadata.add_text('mxfile', quote(xml, safe=''))
        image.save(PREVIEWS[0], pnginfo=metadata)
        PREVIEWS[1].write_bytes(PREVIEWS[0].read_bytes())
    check_previews(xml, page)
    print('Validated %d editable cells; %d circular nodes; matching %d x %d previews.' % (
        len(cells), sum(style(c).get('shape') == 'ellipse' for c in cells),
        page[0] * SCALE, page[1] * SCALE))


if __name__ == '__main__':
    main()
