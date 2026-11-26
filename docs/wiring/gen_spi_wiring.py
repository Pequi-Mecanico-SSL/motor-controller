#!/usr/bin/env python3
"""Generates the AS5047P SPI wiring drawing (images from prep_images.py).
Writes spi_wiring.html (bare, theme-aware) and spi_wiring_page.html (titled), the source of
../as5047p_spi_wiring.jpg:
  chromium --headless --hide-scrollbars --window-size=1056,2225 --force-device-scale-factor=1.5 \
      --screenshot=wiring.png file://$PWD/spi_wiring_page.html"""
import os

HERE = os.path.dirname(os.path.abspath(__file__))
W, H = 1000, 1695
RED, BLK, YEL, BLU, GRN, NEU = '#d92626', '#111111', '#f5c400', '#1f6feb', '#16963a', '#1b2a41'

# ESC zoom: photo crop origin (418, 700), scale 2, placed at (200, 70)
def esc(x, y): return 200 + (x - 418) * 2, 70 + (y - 700) * 2
J3 = {n: esc(x, 987)[0] for n, x in zip(['5V', 'TX', 'RX', 'PWM', 'GND'], [522.3, 561.7, 601, 640.3, 679.3])}
J3Y = esc(0, 987)[1]
J4X = esc(451.7, 0)[0]
J4 = {n: esc(0, y)[1] for n, y in zip(['SWDIO', 'SWCLK', '3V3', 'GND'], [820, 848.3, 876, 905])}

# encoder: crop scale 2, placed at (188, 925)
EX0, EY0 = 188, 925
COL = [EX0 + 2 * x for x in (38.9, 72.1, 104.9, 137.2, 170.6, 203.2, 235.6, 268.8)]
TOP, INN, JPY = EY0 + 2 * 46.4, EY0 + 2 * 79.6, EY0 + 2 * 137.2
JP = [EX0 + 2 * x for x in (138, 170.8, 203.6)]

o = []
def chip(x, y, t, bg=NEU, fg='#fff', fs=15, anchor='middle'):
    w = len(t) * fs * 0.72 + 10
    x0 = x - w / 2 if anchor == 'middle' else x
    o.append(f'<rect x="{x0:.1f}" y="{y - fs * 0.72:.1f}" width="{w:.1f}" height="{fs * 1.44:.1f}" rx="4" fill="{bg}" stroke="#fff" stroke-width="1.5"/>'
             f'<text x="{x0 + w / 2:.1f}" y="{y + fs * 0.36:.1f}" font-size="{fs}" font-weight="700" fill="{fg}" text-anchor="middle">{t}</text>')
def wire(pts, color, w=6):
    d = 'M' + ' L'.join(f'{x:.1f},{y:.1f}' for x, y in pts)
    o.append(f'<path d="{d}" fill="none" stroke="#fff" stroke-width="{w + 5}" stroke-linejoin="round" stroke-linecap="round"/>'
             f'<path d="{d}" fill="none" stroke="{color}" stroke-width="{w}" stroke-linejoin="round" stroke-linecap="round"/>')
def curve(d, color, w=6):
    o.append(f'<path d="{d}" fill="none" stroke="#fff" stroke-width="{w + 5}" stroke-linecap="round"/>'
             f'<path d="{d}" fill="none" stroke="{color}" stroke-width="{w}" stroke-linecap="round"/>')
def dot(x, y, color):
    o.append(f'<circle cx="{x:.1f}" cy="{y:.1f}" r="9" fill="{color}" stroke="#fff" stroke-width="2.5"/>')
def num(x, y, n):
    o.append(f'<circle cx="{x:.1f}" cy="{y:.1f}" r="12" fill="#fff" stroke="#111" stroke-width="2.5"/>'
             f'<text x="{x:.1f}" y="{y + 5.5:.1f}" font-size="16" font-weight="700" fill="#111" text-anchor="middle">{n}</text>')
def text(x, y, t, fs=15, weight=400, fill='#111', anchor='start'):
    o.append(f'<text x="{x}" y="{y}" font-size="{fs}" font-weight="{weight}" fill="{fill}" text-anchor="{anchor}">{t}</text>')

# titles
text(200, 34, 'ESC (B-G431B-ESC1): power-pad end, component side', 22, 700)
text(200, 57, 'J3 = the five small pads on the edge, between the big V− and V+ pads', 15, 400, '#444')
text(92, 92, 'whole ESC', 14, 700, '#444', 'middle')
ty0, ty1 = 100 + (700 - 140) * 0.36, 100 + 880 * 0.36
o.append(f'<rect x="22" y="{ty0:.1f}" width="140" height="{ty1 - ty0:.1f}" fill="none" stroke="{RED}" stroke-width="3"/>')
text(92, ty1 + 20, 'shown enlarged →', 14, 400, '#444', 'middle')

# wires ESC -> encoder: (source x, lane y, target column, color, name)
pad_y = J3Y + 8
routes = [('GND', 750, 7, BLK, 'GND'), ('RX', 780, 6, GRN, 'MISO'), ('TX', 810, 4, BLU, 'CLK'), ('PWM', 840, 3, YEL, 'CSn')]
v33 = [(J4X, J4['3V3']), (184, J4['3V3']), (184, 870), (COL[5], 870), (COL[5], TOP)]
wire(v33, RED)
for pad, lane, col, color, name in routes:
    wire([(J3[pad], pad_y), (J3[pad], lane), (COL[col], lane), (COL[col], TOP)], color)

# header outline
o.append(f'<rect x="{COL[3] - 30:.1f}" y="{TOP - 27:.1f}" width="{COL[7] - COL[3] + 60:.1f}" height="54" rx="8" fill="none" stroke="#ff8c1a" stroke-width="4"/>')
o.append(f'<path d="M{COL[7] + 30:.1f},{TOP:.1f} L836,{TOP:.1f}" stroke="#ff8c1a" stroke-width="3"/>')
text(842, TOP - 4, '5-pin header', 16, 700)
text(842, TOP + 16, 'CSn … GND', 15, 400, '#444')
text(842, TOP + 60, 'MOSI pin is the', 15, 400, '#444')
text(842, TOP + 79, '3.3 V input', 15, 700, RED)
text(826, 1330, 'AS5047P', 19, 700)
text(826, 1353, 'encoder board', 19, 700)
text(826, 1376, 'chip side,', 15, 400, '#444')
text(826, 1395, 'header at the top', 15, 400, '#444')

# links on the encoder board
wire([(JP[0], JPY), (JP[2], JPY)], RED, 7)
curve(f'M{COL[5]:.1f},{TOP:.1f} C{COL[5] + 38:.1f},{TOP + 32:.1f} {COL[5] + 38:.1f},{JPY - 30:.1f} {JP[2]:.1f},{JPY:.1f}', RED)
MID = (TOP + INN) / 2
wire([(COL[3], INN), (COL[3] + 33, MID), (COL[7] - 33, MID), (COL[7], TOP)], BLK)

# solder points
for pad, lane, col, color, name in routes:
    dot(J3[pad], pad_y, color); dot(COL[col], TOP, color)
dot(J4X, J4['3V3'], RED); dot(COL[5], TOP, RED)
for x in JP: dot(x, JPY, RED)
dot(COL[3], INN, BLK)

# pad labels
for n, bg, fg in [('5V', NEU, '#fff'), ('TX', BLU, '#fff'), ('RX', GRN, '#fff'), ('PWM', YEL, '#111'), ('GND', BLK, '#fff')]:
    chip(J3[n], J3Y - 52, n, bg, fg)
for n in J4:
    chip(J4X + 52, J4[n], n, RED if n == '3V3' else NEU, anchor='start')
chip(esc(461.7, 0)[0], esc(0, 950)[1], 'V−', '#000', fs=18)
chip(esc(761.7, 0)[0], esc(0, 950)[1], 'V+', '#000', fs=18)
top = [('5V', NEU, '#fff'), ('3V3', NEU, '#fff'), ('NC', NEU, '#fff'), ('CSn', YEL, '#111'), ('CLK', BLU, '#fff'),
       ('MOSI', RED, '#fff'), ('MISO', GRN, '#fff'), ('GND', BLK, '#fff')]
for x, (n, bg, fg) in zip(COL, top): chip(x, TOP - 44, n, bg, fg)
for x, n in zip(COL, ['B', 'A', 'I/PWM', 'TEST', 'NC', 'W/PWM', 'V', 'U']):
    chip(x, INN + 53, n, BLK if n == 'TEST' else NEU, fs=13)
# wire name tags
for x, n, bg, fg in [(COL[3], 'CSn', YEL, '#111'), (COL[4], 'CLK', BLU, '#fff'), (COL[5], '3.3 V', RED, '#fff'),
                     (COL[6], 'MISO', GRN, '#fff'), (COL[7], 'GND', BLK, '#fff')]:
    chip(x, 904, n, bg, fg, fs=14)
num(JP[0] - 36, JPY, 1)
num(COL[5] + 29, (TOP + JPY) / 2, 2)
num((COL[4] + COL[5]) / 2, MID, 3)

def pct(v, total): return f'{100 * v / total:.3f}%'
def img(name, x, y, w):
    return f'<img src="{HERE}/{name}" alt="" style="left:{pct(x, W)};top:{pct(y, H)};width:{pct(w, W)}">'
sw = lambda c: f'<span class="sw" style="background:{c}"></span>'

body = f'''<div class="draw">
{img('esc_half.jpg', 22, 100, 140)}{img('esc_zoom.jpg', 200, 70, 780)}{img('enc.jpg', EX0, EY0, 624)}
<svg viewBox="0 0 {W} {H}" font-family="DejaVu Sans, Noto Sans, Arial, sans-serif">{''.join(o)}</svg>
</div>
<div class="cols">
<div><h3>5 wires between the boards</h3>
<table><tr><th>Wire</th><th>Encoder header pin</th><th>ESC pad</th></tr>
<tr><td>{sw(YEL)}CSn</td><td><b>CSn</b></td><td><b>J3 PWM</b>: 4th from V−</td></tr>
<tr><td>{sw(BLU)}CLK</td><td><b>CLK</b></td><td><b>J3 TX</b>: 2nd from V−</td></tr>
<tr><td>{sw(RED)}3.3 V</td><td><b>MOSI</b></td><td><b>J4 pad 3</b>: 3rd from the “J4” label</td></tr>
<tr><td>{sw(GRN)}MISO</td><td><b>MISO</b></td><td><b>J3 RX</b>: middle pad</td></tr>
<tr><td>{sw(BLK)}GND</td><td><b>GND</b> (last pin)</td><td><b>J3 GND</b>: next to V+</td></tr></table>
<ul><li>The cable is not 1:1: the pad order on the ESC differs from the header order. Follow the names.</li>
<li>Left unconnected on the ESC: J3 <b>5V</b>, J4 SWDIO / SWCLK / GND, the hall pads.</li></ul></div>
<div><h3>3 links on the encoder board</h3>
<table>
<tr><td class="n">1</td><td><b>JP1</b>: join all three pads together (3.3 V mode).</td></tr>
<tr><td class="n">2</td><td><b>MOSI → JP1 pad right below it.</b> Insulated wire, must not touch W/PWM. It carries the supply to the chip and holds MOSI high.</td></tr>
<tr><td class="n">3</td><td><b>TEST → GND</b>, the last pin of the header. Insulated wire between the two rows. The NC pins are not ground.</td></tr></table>
<ul><li>Left unconnected: <b>5V</b>, <b>3V3</b>, both <b>NC</b>, <b>B</b>, <b>A</b>, <b>I/PWM</b>, <b>W/PWM</b>, <b>V</b>, <b>U</b>.</li></ul>
<div class="box"><b>Multimeter checks, power off</b>
<ul><li>MOSI beeps to all three JP1 pads and to the 3V3 and 5V pins.</li>
<li>TEST beeps to the GND pin of the header.</li>
<li>MOSI does <b>not</b> beep to GND; CSn, CLK and MISO beep to nothing else.</li>
<li>Never feed 5 V into a board wired this way.</li></ul></div></div>
</div>'''

css = '''
body{margin:0;font-family:var(--font-sans,"DejaVu Sans","Noto Sans",Arial,sans-serif);color:var(--foreground,#111);font-size:14px;line-height:1.4}
.draw{position:relative;width:100%;aspect-ratio:1000/1695;background:#f3f4f6;border-radius:var(--radius,8px);overflow:hidden}
.draw img{position:absolute;display:block}
.draw svg{position:absolute;inset:0;width:100%;height:100%}
.cols{display:grid;grid-template-columns:repeat(auto-fit,minmax(320px,1fr));gap:8px 24px;margin-top:12px}
h3{margin:8px 0 6px;font-size:16px}
table{border-collapse:collapse;width:100%}
td,th{border:1px solid var(--border,#c9ced6);padding:6px 8px;text-align:left;vertical-align:top}
th{background:var(--secondary,#eceff3)}
td.n{font-weight:700;text-align:center;width:22px}
ul{margin:8px 0;padding-left:20px}
td:first-child{white-space:nowrap}
.sw{display:inline-block;width:12px;height:12px;border-radius:50%;border:1.5px solid var(--foreground,#111);margin-right:6px;vertical-align:-1px}
.box{border:1.5px solid var(--border,#111);border-radius:var(--radius,8px);padding:10px 12px;margin-top:8px}
.box ul{margin-bottom:0}
'''
head = '<!doctype html><html><head><meta charset="utf-8"><style>' + css
open(f'{HERE}/spi_wiring.html', 'w').write(head + '</style></head><body>' + body + '</body></html>')
open(f'{HERE}/spi_wiring_page.html', 'w').write(
    head + 'body{background:#fff;padding:24px 28px}h1{margin:0 0 2px;font-size:25px}.sub{margin:0 0 14px;color:#333;font-size:15px}</style></head><body>'
    '<h1>AS5047P encoder → B-G431B-ESC1 wiring (SPI, no hall sensors)</h1>'
    '<p class="sub">3.3 V supply through the MOSI pin. 5 wires between the boards + 3 links on the encoder board.</p>'
    + body + '</body></html>')
