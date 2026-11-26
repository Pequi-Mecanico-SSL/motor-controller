#!/usr/bin/env python3
"""Crops the two product photos used by gen_spi_wiring.py.
usage: prep_images.py <esc photo> <encoder photo>"""
import sys
from PIL import Image, ImageFilter

esc = Image.open(sys.argv[1]).convert('RGB')    # ST photo, 1000x1152, component side
enc = Image.open(sys.argv[2]).convert('RGB')    # listing photo, 800x800, upside down

def up(im, k):
    im = im.resize((im.width * k, im.height * k), Image.LANCZOS)
    return im.filter(ImageFilter.UnsharpMask(radius=2, percent=60, threshold=2))

esc.crop((418, 140, 808, 1020)).save('esc_half.jpg', quality=88)
up(esc.crop((418, 700, 808, 1020)), 4).save('esc_zoom.jpg', quality=88)
up(enc.rotate(180).crop((86, 230, 398, 606)), 4).save('enc.jpg', quality=88)
