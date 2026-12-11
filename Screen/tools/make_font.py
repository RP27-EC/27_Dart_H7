# -*- coding: utf-8 -*-
"""把 26 工程字库的字形换成宋体，字库 ID、字宽、行高、编码表都不变。

汉字用思源宋体(Noto Serif SC)，ASCII 用中易宋体加粗 1 px(半角等宽)。
只重画普通点阵(首字节 1)、宽度为整字或半字的字形，其余原样保留。

.zi 格式(由 26 工程字库反推，7800 余个字形解码后像素数全部吻合)：
  文件头 44 B：+7 行高，+0x0C 字数，+0x11 字库名长度，+0x14 头之后的字节数
  索引每字 10 B：编码 u16、宽 u8、左右字距各 u8、数据偏移 u24、数据长度 u16
  数据：首字节 1=普通、3=灰度；之后每字节一段，按行展开，行间可跨
    000n n 个空   001n n 个实   010n/011n/100n/101n n 个空后接 1/2/3/4 个实
    11xxxyyy x 个空后接 y 个实
"""
import os
import struct
from PIL import Image, ImageDraw, ImageFont

FONT_DIR = r'C:\Windows\Fonts'
HDR = 44


def parse(d):
    cnt = struct.unpack_from('<I', d, 12)[0]
    base = HDR + d[0x11]
    g = []
    for k in range(cnt):
        e = d[base + 10 * k:base + 10 * k + 10]
        g.append((e[0] | e[1] << 8, e[2], e[3], e[4], e[5] | e[6] << 8 | e[7] << 16, e[8] | e[9] << 8))
    return base, g


def decode(s):
    """普通点阵 -> 0/1 列表。"""
    px = []
    for v in s:
        t, n = v >> 5, v & 31
        if t == 0:
            px += [0] * n
        elif t == 1:
            px += [1] * n
        elif t < 6:
            px += [0] * n + [1] * (t - 1)
        else:
            px += [0] * ((v >> 3) & 7) + [1] * (v & 7)
    return px


def encode(px):
    out, i, n = bytearray([1]), 0, len(px)
    while i < n:
        j = i
        while j < n and not px[j]:
            j += 1
        k = j
        while k < n and px[k]:
            k += 1
        z, b, i = j - i, k - j, k
        while z > 31 or (z and not b):
            out.append(min(z, 31))
            z -= min(z, 31)
        if not b:
            continue
        if b <= 4:
            out.append(((b + 1) << 5) | z)
        elif b <= 7 and z <= 7:
            out.append(0xC0 | z << 3 | b)
        else:
            if z:
                out.append(z)
            while b:
                out.append(0x20 | min(b, 31))
                b -= min(b, 31)
    return bytes(out)


def _char(code):
    try:
        return (bytes([code]) if code < 0x80 else bytes([code & 255, code >> 8])).decode('gb2312')
    except UnicodeDecodeError:
        return None


def songti(d):
    """整个字库换成宋体，返回新的 .zi 内容。"""
    h = d[7]
    base, g = parse(d)
    cjk = ImageFont.truetype(os.path.join(FONT_DIR, 'NotoSerifSC-VF.ttf'), h)
    cjk.set_variation_by_axes([600])
    asc = ImageFont.truetype(os.path.join(FONT_DIR, 'simsun.ttc'), h)
    idx, data = bytearray(), bytearray()
    off0 = g[0][4]                              # 索引区长度(含对齐)
    for code, w, l, r, off, ln in g:
        raw = d[base + off:base + off + ln]
        ch = _char(code)
        half = code < 0x80
        if ch and raw[0] == 1 and not l and not r and w == (h // 2 if half else h) and ch > ' ':
            im = Image.new('1', (w, h), 0)
            dr = ImageDraw.Draw(im)
            dr.fontmode = '1'
            if half:
                dr.text((0, 0), ch, font=asc, fill=1)
                if h >= 16:                     # 加粗：再画一遍右移 1 px
                    dr.text((1, 0), ch, font=asc, fill=1)
            else:
                dr.text((0, round(h * 0.875)), ch, font=cjk, fill=1, anchor='ls')
            px = [1 if v else 0 for v in im.getdata()]
            if any(px):
                raw = encode(px)
                assert decode(raw[1:]) == px
        o = off0 + len(data)
        assert o < 1 << 24 and len(raw) < 1 << 16
        idx += struct.pack('<HBBB', code, w, l, r) + o.to_bytes(3, 'little') + struct.pack('<H', len(raw))
        data += raw
    out = bytearray(d[:base]) + idx + d[base + len(idx):base + off0] + data
    struct.pack_into('<I', out, 0x14, len(out) - HDR)
    return bytes(out)
