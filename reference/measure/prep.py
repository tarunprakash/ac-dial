import sys
from PIL import Image, ImageOps, ExifTags
import numpy as np

S = sys.argv[1]  # scratchpad dir

def exif_summary(path):
    im = Image.open(path)
    ex = im.getexif()
    out = {}
    for k, v in ex.items():
        out[ExifTags.TAGS.get(k, k)] = v
    sub = ex.get_ifd(0x8769)
    for k, v in sub.items():
        out[ExifTags.TAGS.get(k, k)] = v
    keep = ["Model", "Orientation", "FocalLength", "FocalLengthIn35mmFilm", "LensModel",
            "FNumber", "DigitalZoomRatio", "SubjectDistance", "ExifImageWidth", "ExifImageHeight",
            "SubjectArea"]
    print(path.split("/")[-1], im.size, {k: out.get(k) for k in keep})
    return im

top = ImageOps.exif_transpose(exif_summary(f"{S}/export/IMG_0523.jpeg")).convert("RGB")
side = ImageOps.exif_transpose(exif_summary(f"{S}/side_full.jpg")).convert("RGB")
print("top upright size", top.size, "side upright size", side.size)
top.save(f"{S}/top.png")
side.save(f"{S}/side.png")
