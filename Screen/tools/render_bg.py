# -*- coding: utf-8 -*-
"""渲染 RP27 镖架串口屏各页背景图(480x272)，输出到 ../images/。

每页两张：常态 <页>.png 和按下态 <页>_p.png(按钮高亮，供按钮 picc2 切图)。
静态中文、卡片、RP 队标都画在图里，控件只显示动态值。
输出已按 RGB565 量化(4x4 Bayer 抖动)，导入编辑器后不再二次失真。
用法：python render_bg.py
"""
import os
from PIL import Image, ImageDraw, ImageFont, ImageFilter
import numpy as np

import layout as L

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, '..', 'images')
FONT_DIR = r'C:\Windows\Fonts'
C = L.C

# 图片 ID 顺序(导入编辑器时必须按此顺序)
# 封面相关图片追加在末尾，前面已有的图片 ID 不变
PIC_ORDER = ['start', 'main', 'main_p', 'shot', 'shot_p', 'mech', 'mech_p',
             'feed', 'feed_p', 'force', 'force_p', 'sys', 'sys_p',
             'cover', 'cover_p'] + ['cd%d' % i for i in range(10)] + ['cdz']
PIC = {n: i for i, n in enumerate(PIC_ORDER)}
SYS_ROWS = L.SYS_ROWS


def font(name, size):
    files = {'yh': 'msyh.ttc', 'yhb': 'msyhbd.ttc', 'din': 'DINNextLTPro-Medium.ttf',
             'dinb': 'DINNextLTPro-Bold.ttf', 'dinl': 'DINNextLTPro-Light.ttf'}
    return ImageFont.truetype(os.path.join(FONT_DIR, files[name]), size)


LOGO_MASK = Image.open(os.path.join(HERE, 'rp_logo_mask.png')).convert('L')


def logo(img, x, y, h, color=C['blue']):
    """队标单色平涂(VI：深色底用标准色，蓝色底用白色)。"""
    w = round(LOGO_MASK.width * h / LOGO_MASK.height)
    m = LOGO_MASK.resize((w, h), Image.LANCZOS)
    img.paste(Image.new('RGB', (w, h), color), (x, y), m)
    return w


def hgrad(img, box, c1, c2):
    x0, y0, x1, y1 = box
    d = ImageDraw.Draw(img)
    for xx in range(x0, x1):
        t = (xx - x0) / max(1, x1 - x0 - 1)
        d.line([(xx, y0), (xx, y1 - 1)], fill=tuple(round(c1[k] * (1 - t) + c2[k] * t) for k in range(3)))


def vgrad(img, box, c1, c2):
    x0, y0, x1, y1 = box
    d = ImageDraw.Draw(img)
    for yy in range(y0, y1):
        t = (yy - y0) / max(1, y1 - y0 - 1)
        d.line([(x0, yy), (x1 - 1, yy)], fill=tuple(round(c1[k] * (1 - t) + c2[k] * t) for k in range(3)))


def hex_pattern(img, box, r=14, color=C['hex'], width=1):
    """背景六边形网格(呼应 RP 队标外形)。"""
    import math
    d = ImageDraw.Draw(img)
    x0, y0, x1, y1 = box
    dx, dy = r * math.sqrt(3), r * 1.5
    row = 0
    y = y0
    while y < y1 + r:
        x = x0 + (dx / 2 if row % 2 else 0)
        while x < x1 + r:
            pts = [(x + r * math.cos(math.radians(60 * k + 30)), y + r * math.sin(math.radians(60 * k + 30))) for k in range(7)]
            d.line(pts, fill=color, width=width)
            x += dx
        y += dy
        row += 1


def rrect(d, box, r, fill=None, outline=None, width=1):
    d.rounded_rectangle(box, r, fill=fill, outline=outline, width=width)


def has_cjk(s):
    return any(ord(ch) > 0x2e80 for ch in s)


def subfont(s, size):
    return font('yh', size) if has_cjk(s) else font('din', size)


def text(d, xy, s, f, fill, anchor='la'):
    d.text(xy, s, font=f, fill=fill, anchor=anchor)


def base(page):
    img = Image.new('RGB', (L.W, L.H), C['bg'])
    vgrad(img, (0, 0, L.W, L.H), C['bg2'], C['bg'])
    hex_pattern(img, (0, 34, L.W, L.H), r=16, color=C['hex'])
    return img


def topbar(img, page, back=True):
    d = ImageDraw.Draw(img)
    # VI 页眉：标准色到深蓝横向渐变，下沿辅助紫点缀线
    hgrad(img, (0, 0, L.W, 34), C['top1'], C['top2'])
    d.line([(0, 34), (L.W, 34)], fill=C['navy'], width=1)
    d.line([(0, 35), (140, 35)], fill=C['purple'], width=2)
    x = 8
    if back:
        # 返回箭头
        d.line([(22, 9), (14, 17), (22, 25)], fill=C['text'], width=3, joint='curve')
        d.line([(46, 7), (46, 27)], fill=C['top_sub'], width=1)
        x = 54
    # 蓝底上队标用白色(VI 禁止蓝标叠蓝底)
    w = logo(img, x, 6, 22, color=C['text'])
    en, zh = L.TITLE[page]
    text(d, (x + w + 8, 17), en, font('dinb', 17), C['text'], 'lm')
    ew = d.textlength(en, font=font('dinb', 17))
    text(d, (x + w + 16 + ew, 17), zh, font('yh', 14), C['top_sub'], 'lm')


def card(img, box, title=None, sub=None):
    d = ImageDraw.Draw(img)
    rrect(d, box, 8, fill=C['panel'], outline=C['line'])
    x0, y0, x1, y1 = box
    d.line([(x0 + 10, y0), (x0 + 40, y0)], fill=C['blue'], width=2)
    if title:
        text(d, (x0 + 10, y0 + 7), title, font('yh', 12), C['muted'])
    if sub:
        text(d, (x1 - 10, y0 + 8), sub, font('din', 10), C['dim'], 'ra')


def fieldbox(img, rect, unit=None):
    d = ImageDraw.Draw(img)
    x, y, w, h = rect
    rrect(d, (x, y, x + w - 1, y + h - 1), 5, fill=C['field'], outline=C['line'])
    d.line([(x + 6, y + h - 2), (x + w - 7, y + h - 2)], fill=C['navy'], width=1)
    if unit:
        text(d, (x + w - 6, y + h // 2), unit, font('din', 10), C['dim'], 'rm')


def icon(d, kind, cx, cy, col):
    if kind == 'shot':
        d.ellipse((cx - 9, cy - 9, cx + 9, cy + 9), outline=col, width=2)
        d.ellipse((cx - 3, cy - 3, cx + 3, cy + 3), fill=col)
        for a, b in [((cx - 13, cy), (cx - 6, cy)), ((cx + 6, cy), (cx + 13, cy)),
                     ((cx, cy - 13), (cx, cy - 6)), ((cx, cy + 6), (cx, cy + 13))]:
            d.line([a, b], fill=col, width=2)
    elif kind == 'mech':
        d.line([(cx - 5, cy + 10), (cx - 5, cy - 10)], fill=col, width=2)
        d.polygon([(cx - 10, cy - 5), (cx - 5, cy - 11), (cx, cy - 5)], fill=col)
        d.line([(cx + 5, cy - 10), (cx + 5, cy + 10)], fill=col, width=2)
        d.polygon([(cx, cy + 5), (cx + 5, cy + 11), (cx + 10, cy + 5)], fill=col)
    elif kind == 'feed':
        for k in range(3):
            d.rounded_rectangle((cx - 10, cy - 10 + k * 7, cx + 10, cy - 5 + k * 7), 2, outline=col, width=2)
    elif kind == 'force':
        d.arc((cx - 12, cy - 12, cx + 12, cy + 12), 180, 360, fill=col, width=2)
        d.line([(cx, cy + 2), (cx + 7, cy - 7)], fill=col, width=2)
        d.ellipse((cx - 3, cy - 1, cx + 3, cy + 5), fill=col)
        d.line([(cx - 12, cy + 6), (cx + 12, cy + 6)], fill=col, width=2)
    elif kind == 'sys':
        d.rounded_rectangle((cx - 8, cy - 8, cx + 8, cy + 8), 2, outline=col, width=2)
        d.rectangle((cx - 3, cy - 3, cx + 3, cy + 3), fill=col)
        for k in (-4, 0, 4):
            d.line([(cx + k, cy - 12), (cx + k, cy - 9)], fill=col, width=2)
            d.line([(cx + k, cy + 9), (cx + k, cy + 12)], fill=col, width=2)
            d.line([(cx - 12, cy + k), (cx - 9, cy + k)], fill=col, width=2)
            d.line([(cx + 9, cy + k), (cx + 12, cy + k)], fill=col, width=2)
    elif kind == 'ref':
        d.arc((cx - 10, cy - 10, cx + 10, cy + 10), 30, 330, fill=col, width=2)
        d.polygon([(cx + 6, cy - 12), (cx + 13, cy - 6), (cx + 5, cy - 4)], fill=col)


def button(img, wdg, pressed):
    d = ImageDraw.Draw(img)
    x, y, w, h = wdg['rect']
    box = (x, y, x + w - 1, y + h - 1)
    if wdg.get('back'):
        if pressed:
            d.rectangle((0, 0, 45, 33), fill=C['press'])
            d.line([(22, 9), (14, 17), (22, 25)], fill=C['text'], width=3, joint='curve')
        return
    prim = wdg.get('primary')
    if prim:
        fill = C['prim'] if not pressed else C['prim_p']
        out = C['blue']
        fg = C['text'] if not pressed else C['bg']
    else:
        fill = C['panel2'] if not pressed else C['press']
        out = C['line'] if not pressed else C['blue']
        fg = C['text']
    rrect(d, box, 7, fill=fill, outline=out, width=1 if not pressed else 2)
    if not prim and not pressed:
        d.line([(x + 8, y + 1), (x + 30, y + 1)], fill=C['navy'], width=1)
    lab = wdg.get('label')
    if lab is None:          # 文字由控件显示(切换按钮)
        if not pressed:
            cy = y + h // 2
            d.polygon([(x + w - 16, cy - 5), (x + w - 10, cy), (x + w - 16, cy + 5)], fill=C['navy'])
        return
    sub = wdg.get('sub')
    ic = wdg.get('icon')
    cx = x + w // 2
    if ic:
        icon(d, ic, x + 26, y + h // 2, C['blue'] if not pressed else C['text'])
        text(d, (x + 48, y + h // 2 - (7 if sub else 0)), lab, font('yhb', 15), fg, 'lm')
        if sub:
            text(d, (x + 48, y + h // 2 + 11), sub, subfont(sub, 10), C['muted'] if not pressed else C['text'], 'lm')
    elif wdg.get('small'):        # ± 微调键
        cy = y + h // 2
        col = C['blue'] if not pressed else C['text']
        d.line([(cx - 6, cy), (cx + 6, cy)], fill=col, width=2)
        if lab == '+':
            d.line([(cx, cy - 6), (cx, cy + 6)], fill=col, width=2)
    else:
        if sub and h >= 34:
            text(d, (cx, y + h // 2 - 7), lab, font('yhb', 15), fg, 'mm')
            text(d, (cx, y + h // 2 + 11), sub, subfont(sub, 9), fg if prim else C['muted'], 'mm')
        else:
            text(d, (cx, y + h // 2), lab, font('yhb', 15), fg, 'mm')


def draw_widgets(img, page, pressed):
    for w in L.PAGES[page]['widgets']:
        if w['kind'] == 'btn':
            button(img, w, pressed)
        elif w['kind'] in ('num', 'xf'):
            fieldbox(img, w['rect'], w.get('unit'))


def footer_note(d, s):
    text(d, (10, 219), s, font('yh', 10), C['dim'], 'lm')


# ---------------------------------------------------------------- 各页静态内容
def page_start():
    img = Image.new('RGB', (L.W, L.H), C['bg'])
    vgrad(img, (0, 0, L.W, L.H), C['start1'], C['start2'])
    hex_pattern(img, (0, 0, L.W, L.H), r=18, color=C['hex_start'])
    d = ImageDraw.Draw(img)
    # 左侧大队标
    logo(img, 34, 70, 120)
    x = 204
    text(d, (x, 66), 'ROBOTPILOTS', font('dinb', 34), C['text'])
    text(d, (x + 2, 108), '深圳大学 RobotPilots · 镖架电控', font('yh', 15), C['muted'])
    d.line([(x, 138), (x + 248, 138)], fill=C['line'], width=1)
    d.line([(x, 138), (x + 60, 138)], fill=C['purple'], width=2)
    text(d, (x, 148), 'RP27 DART CONSOLE', font('dinb', 18), C['blue'])
    text(d, (x, 176), '2027 赛季 · 妙板 DM-MC02 · 串口屏 V1.0', font('yh', 11), C['dim'])
    text(d, (x, 228), 'LOADING', font('din', 10), C['dim'])
    # 进度条底槽
    rrect(d, (203, 213, 452, 220), 3, fill=C['groove'])
    text(d, (L.W - 10, L.H - 8), 'SZU · RP', font('din', 9), C['sig'], 'rs')
    return img


def page_main(pressed):
    img = base('main')
    topbar(img, 'main')
    d = ImageDraw.Draw(img)
    card(img, (8, 42, 198, 132), '机构状态', 'STATE')
    text(d, (16, 115), '故障', font('yh', 12), C['muted'], 'lm')
    card(img, (204, 42, 296, 132), '已发射', 'SHOTS')
    text(d, (254, 86), '/ 4', font('din', 18), C['muted'], 'lm')
    text(d, (212, 120), '本局', font('yh', 10), C['dim'], 'lm')
    card(img, (302, 42, 472, 132), '拉力  N', 'LOAD')
    text(d, (312, 77), 'CH1', font('din', 13), C['muted'], 'lm')
    text(d, (312, 109), 'CH2', font('din', 13), C['muted'], 'lm')
    # 在线状态条
    rrect(d, (8, 138, 472, 164), 6, fill=C['panel'], outline=C['line'])
    for i, lab in enumerate(['裁判', '遥控', '电机', '测力']):
        x = 14 + i * 118
        text(d, (x, 151), lab, font('yh', 12), C['muted'], 'lm')
        if i:
            d.line([(x - 6, 143), (x - 6, 159)], fill=C['line'])
    draw_widgets(img, 'main', pressed)
    return img


def page_cover(pressed):
    """封面：标语 + 大号累计次数 + 进入控制台。次数各位由切图控件显示。"""
    img = Image.new('RGB', (L.W, L.H), C['bg'])
    vgrad(img, (0, 0, L.W, L.H), C['start1'], C['start2'])
    hex_pattern(img, (0, 0, L.W, L.H), r=18, color=C['hex_start'])
    d = ImageDraw.Draw(img)
    # 左上队标与队名
    w = logo(img, 16, 9, 20)
    text(d, (16 + w + 8, 19), 'ROBOTPILOTS', font('dinb', 15), C['text'], 'lm')
    tw = d.textlength('ROBOTPILOTS', font=font('dinb', 15))
    text(d, (16 + w + 16 + tw, 19), 'RP27 DART', font('din', 12), C['dim'], 'lm')
    # 第一行：7 分钟的飞驰，
    x = 50
    text(d, (x, 66), '7', font('dinb', 46), C['blue'], 'ls')
    x += d.textlength('7', font=font('dinb', 46)) + 8
    text(d, (x, 64), '分钟的飞驰，', font('yhb', 30), C['text'], 'ls')
    d.line([(50, 78), (110, 78)], fill=C['purple'], width=2)
    # 第二行：源于 [xxxx] / 7000 次的测试
    x0, y0, w0, h0 = L.COVER_DIG_RECTS[0]
    x1 = L.COVER_DIG_RECTS[-1][0] + L.COVER_DIG_RECTS[-1][2]
    cy = y0 + h0 // 2
    rrect(d, (x0 - 4, y0, x1 + 3, y0 + h0 - 1), 8, fill=C['field'], outline=C['line'])
    for r in L.COVER_DIG_RECTS[1:]:
        d.line([(r[0], y0 + 10), (r[0], y0 + h0 - 11)], fill=C['panel2'], width=1)
    d.line([(x0 + 6, y0 + h0 - 2), (x1 - 7, y0 + h0 - 2)], fill=C['navy'], width=1)
    text(d, (x0 - 12, cy + 4), '源于', font('yh', 20), C['muted'], 'rm')
    tx = x1 + 10
    text(d, (tx, cy + 4), '/ %d' % L.SHOT_TOTAL_TARGET, font('din', 28), C['muted'], 'lm')
    tx += d.textlength('/ %d' % L.SHOT_TOTAL_TARGET, font=font('din', 28)) + 8
    text(d, (tx, cy + 4), '次的测试', font('yh', 20), C['muted'], 'lm')
    # 进度条下方说明
    bx, by, bw, bh = W_('cover', 'j0')['rect']
    rrect(d, (bx - 1, by - 1, bx + bw, by + bh), 3, fill=C['groove'])
    text(d, (bx, by + bh + 10), 'TEST COUNT', font('din', 10), C['dim'], 'lm')
    text(d, (bx + bw, by + bh + 10), 'GOAL %d' % L.SHOT_TOTAL_TARGET, font('din', 10), C['dim'], 'rm')
    text(d, (L.W - 10, L.H - 8), 'SZU · RP', font('din', 9), C['sig'], 'rs')
    draw_widgets(img, 'cover', pressed)
    return img


def W_(page, name):
    return next(w for w in L.PAGES[page]['widgets'] if w['name'] == name)


def cover_digit(cover, ch, col):
    """切图源：封面底图上每个数字位都画同一个字符。位框外在量化后填黑(见 flat_outside)。"""
    img = cover.copy()
    d = ImageDraw.Draw(img)
    for x, y, w, h in L.COVER_DIG_RECTS:
        text(d, (x + w // 2, y + h // 2 + 2), ch, font('dinb', 56), col, 'mm')
    return img


def flat_outside(img):
    """位框外不会被切图用到，填纯黑使 RLE 压缩生效(抖动后的底色压不下来)。"""
    mask = Image.new('L', img.size, 0)
    md = ImageDraw.Draw(mask)
    for x, y, w, h in L.COVER_DIG_RECTS:
        md.rectangle((x, y, x + w - 1, y + h - 1), fill=255)
    out = Image.new('RGB', img.size, (0, 0, 0))
    out.paste(img, (0, 0), mask)
    return out


def page_shot(pressed):
    import math
    img = base('shot')
    topbar(img, 'shot')
    d = ImageDraw.Draw(img)
    # 顶栏右侧实测值标签与底框
    text(d, (232, 18), '实测', font('yh', 11), C['top_sub'], 'lm')
    rrect(d, (258, 7, 331, 28), 4, fill=C['field'], outline=C['line'])
    text(d, (336, 18), '°', font('din', 11), C['top_sub'], 'lm')
    rrect(d, (368, 7, 473, 28), 4, fill=C['field'], outline=C['line'])
    text(d, (366, 18), 'F', font('din', 11), C['top_sub'], 'rm')
    # 表头
    hy = 47
    text(d, (10, hy), '发序', font('yh', 12), C['muted'], 'lm')
    text(d, (156, hy), 'Yaw 角  °', font('yh', 12), C['muted'], 'mm')
    text(d, (368, hy), '变力位置  count', font('yh', 12), C['muted'], 'mm')
    d.line([(8, 55), (472, 55)], fill=C['line'])
    for i, lab in enumerate(L.SHOT_ROWS):
        y = L.SHOT_Y0 + i * L.SHOT_DY
        cy = y + L.SHOT_H // 2
        if i == 4:                      # ALL 行：整体偏置，琥珀色区分
            d.line([(8, y - 3), (472, y - 3)], fill=C['line'])
            rrect(d, (8, y - 1, 472, y + L.SHOT_H + 1), 6, fill=C['all_bg'])
            text(d, (30, cy - 1), 'ALL', font('dinb', 14), C['purple_l'], 'mm')
            text(d, (30, cy + 11), '偏置', font('yh', 8), C['purple_l'], 'mm')
            continue
        pts = [(26 + 12 * math.cos(math.radians(60 * k + 30)), cy + 12 * math.sin(math.radians(60 * k + 30)))
               for k in range(6)]
        d.polygon(pts, fill=C['panel2'], outline=C['navy'])
        text(d, (26, cy), lab, font('dinb', 14), C['blue'], 'mm')
        text(d, (44, cy), '发', font('yh', 10), C['dim'], 'lm')
    draw_widgets(img, 'shot', pressed)
    return img


def page_mech(pressed):
    img = base('mech')
    topbar(img, 'mech')
    d = ImageDraw.Draw(img)
    card(img, (8, 42, 236, 196), '上膛位置', 'LOADER · count')
    card(img, (244, 42, 472, 196), '变力 / 上膛速度', 'TENSION · SPEED')
    for i, (n, lab, unit) in enumerate(L.MECH_FIELDS):
        col, row = i // 3, i % 3
        x0 = 8 + col * 236
        y = 72 + row * 40
        text(d, (x0 + 12, y + L.FH // 2), lab, font('yh', 13), C['text'], 'lm')
        text(d, (x0 + 12, y + L.FH // 2 + 13), unit, font('din', 9), C['dim'], 'lm')
    footer_note(d, '位置以找零点为 0，速度为转子 rpm；仅 SAFE 状态由主控校验后生效')
    draw_widgets(img, 'mech', pressed)
    return img


def page_feed(pressed):
    img = base('feed')
    topbar(img, 'feed')
    d = ImageDraw.Draw(img)
    text(d, (12, 52), '舵机', font('yh', 12), C['muted'], 'lm')
    text(d, (112, 52), '档位 1', font('yh', 12), C['muted'], 'lm')
    text(d, (282, 52), '档位 2', font('yh', 12), C['muted'], 'lm')
    text(d, (468, 52), 'µs', font('din', 11), C['dim'], 'rm')
    d.line([(8, 62), (472, 62)], fill=C['line'])
    for i, (nm, a, b) in enumerate(L.SERVO_ROWS):
        y = 70 + i * 38
        cy = y + L.FH // 2
        if i % 2 == 0:
            rrect(d, (8, y - 2, 472, y + L.FH + 2), 6, fill=C['panel'])
        text(d, (16, cy), nm, font('yhb', 13), C['text'], 'lm')
        text(d, (152, cy), a, font('yh', 12), C['muted'], 'rm')
        text(d, (322, cy), b, font('yh', 12), C['muted'], 'rm')
        text(d, (270, cy), 'µs', font('din', 10), C['dim'], 'lm')
        text(d, (440, cy), 'µs', font('din', 10), C['dim'], 'lm')
    footer_note(d, '脉宽 500~2500 µs，主控限幅；应用只改参数，舵机不会立即动作')
    draw_widgets(img, 'feed', pressed)
    return img


def page_force(pressed):
    img = base('force')
    topbar(img, 'force')
    d = ImageDraw.Draw(img)
    card(img, (8, 42, 236, 222), '实时拉力', 'LOADCELL · N')
    for i, lab in enumerate(['CH1', 'CH2', '均值']):
        y = 64 + i * 36 + 14
        f = font('din', 14) if i < 2 else font('yh', 13)
        text(d, (20, y), lab, f, C['muted'] if i < 2 else C['blue'], 'lm')
        rrect(d, (94, y - 15, 226, y + 15), 5, fill=C['field'], outline=C['line'])
    text(d, (20, 183), '状态', font('yh', 12), C['muted'], 'lm')
    card(img, (244, 42, 472, 178), '力控设置', 'FORCE LOOP')
    for i, lab in enumerate(['力控模式', '反馈来源', '目标带 ±N']):
        text(d, (256, 78 + i * 41), lab, font('yh', 13), C['text'], 'lm')
    draw_widgets(img, 'force', pressed)
    return img


def page_sys(pressed):
    img = base('sys')
    topbar(img, 'sys')
    d = ImageDraw.Draw(img)
    card(img, (8, 42, 248, 214), '固件与参数', 'FIRMWARE')
    for i, (lab, y) in enumerate(zip(['固件版本', '参数版本', '上电载入', '最近保存', '保存次数'], SYS_ROWS)):
        text(d, (20, y), lab, font('yh', 13), C['muted'], 'lm')
    card(img, (256, 124, 472, 214), None)
    text(d, (268, 140), '保存说明', font('yh', 12), C['blue'], 'lm')
    for i, s in enumerate(['只在 SAFE、电机无输出时执行', '扇区满需擦除，主控停顿约 1~2 s',
                           '内容：测力标定与力闭环配置']):
        text(d, (268, 160 + i * 17), '· ' + s, font('yh', 10), C['muted'], 'lm')
    # 底部 RP 署名
    logo(img, 372, 236, 14, color=C['blue'])
    text(d, (472, 243), 'RobotPilots · SZU', font('din', 10), C['dim'], 'rm')
    draw_widgets(img, 'sys', pressed)
    return img


def to565(img):
    """Bayer 抖动后量化到 RGB565，避免渐变色带。"""
    a = np.asarray(img).astype(np.float32)
    bayer = np.array([[0, 8, 2, 10], [12, 4, 14, 6], [3, 11, 1, 9], [15, 7, 13, 5]], np.float32) / 16 - 0.5
    hh, ww = a.shape[:2]
    t = np.tile(bayer, (hh // 4 + 1, ww // 4 + 1))[:hh, :ww]
    out = np.empty_like(a)
    for ch, bits in ((0, 5), (1, 6), (2, 5)):
        step = 255 / ((1 << bits) - 1)
        q = np.clip(np.round(a[:, :, ch] / step + t), 0, (1 << bits) - 1)
        out[:, :, ch] = np.round(q * step)
    return Image.fromarray(out.astype(np.uint8))


def main():
    os.makedirs(OUT, exist_ok=True)
    imgs = {'start': page_start(), 'cover': page_cover(False), 'cover_p': page_cover(True)}
    for i in range(10):
        imgs['cd%d' % i] = cover_digit(imgs['cover'], str(i), C['blue'])
    imgs['cdz'] = cover_digit(imgs['cover'], '0', C['line'])
    for p, fn in [('main', page_main), ('shot', page_shot), ('mech', page_mech),
                  ('feed', page_feed), ('force', page_force), ('sys', page_sys)]:
        imgs[p] = fn(False)
        imgs[p + '_p'] = fn(True)
    for i, n in enumerate(PIC_ORDER):
        q = to565(imgs[n])
        if n.startswith('cd'):
            q = flat_outside(q)
        q.save(os.path.join(OUT, '%02d_%s.png' % (i, n)))
    print('rendered', len(PIC_ORDER), 'images ->', os.path.abspath(OUT))


if __name__ == '__main__':
    main()
