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
PIC_ORDER = ['start', 'main', 'main_p', 'shot', 'shot_p', 'diag', 'diag_p',
             'rec', 'rec_p', 'chk', 'chk_p', 'sys', 'sys_p',
             'cover', 'cover_p'] + ['cd%d' % i for i in range(10)] + ['cdz'] + L.HELP
PIC = {n: i for i, n in enumerate(PIC_ORDER)}
SYS_ROWS = L.SYS_ROWS


def font(name, size):
    """y/yhb/din/dinb 是沿用的旧名：前两个为正文/标题宋体，dinb 为数字和英文标题，
    wm 为队名字标(DIN，与队标一致)，din 为单位等小字。"""
    files = {'yh': 'NotoSerifSC-VF.ttf', 'yhb': 'NotoSerifSC-VF.ttf', 'dinb': 'NotoSerifSC-VF.ttf',
             'din': 'NotoSerifSC-VF.ttf', 'wm': 'DINNextLTPro-Bold.ttf'}
    if name == 'din' and size <= 10:        # 按钮下的英文小字用窄体
        return ImageFont.truetype(os.path.join(FONT_DIR, 'DINNextLTPro-Medium.ttf'), size)
    f = ImageFont.truetype(os.path.join(FONT_DIR, files[name]), size)
    if name != 'wm':
        # 小字笔画细，屏上发虚，用粗一档
        f.set_variation_by_axes([900 if name in ('yhb', 'dinb') else 700 if size <= 14 else 600])
    return f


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
    # VI 页眉：标准色到深蓝横向渐变
    hgrad(img, (0, 0, L.W, 34), C['top1'], C['top2'])
    d.line([(0, 34), (L.W, 34)], fill=C['navy'], width=1)
    x = 8
    if back:
        # 返回箭头
        d.line([(22, 9), (14, 17), (22, 25)], fill=C['text'], width=3, joint='curve')
        d.line([(46, 7), (46, 27)], fill=C['top_sub'], width=1)
        x = 54
    # 蓝底上队标用白色(VI 禁止蓝标叠蓝底)
    w = logo(img, x, 6, 22, color=C['text'])
    text(d, (x + w + 10, 17), L.TITLE[page], font('yhb', 18), C['text'], 'lm')


def card(img, box, title=None):
    d = ImageDraw.Draw(img)
    rrect(d, box, 8, fill=C['panel'], outline=C['line'])
    x0, y0, x1, y1 = box
    if title:
        text(d, (x0 + 10, y0 + 11), title, font('yh', 13), C['muted'], 'lm')


def fieldbox(img, rect, unit=None):
    d = ImageDraw.Draw(img)
    x, y, w, h = rect
    rrect(d, (x, y, x + w - 1, y + h - 1), 5, fill=C['field'], outline=C['line'])
    if unit:
        text(d, (x + w - 6, y + h // 2), unit, font('din', 10), C['dim'], 'rm')


def icon(d, kind, cx, cy, col):
    if kind == 'shot':
        d.ellipse((cx - 9, cy - 9, cx + 9, cy + 9), outline=col, width=2)
        d.ellipse((cx - 3, cy - 3, cx + 3, cy + 3), fill=col)
        for a, b in [((cx - 13, cy), (cx - 6, cy)), ((cx + 6, cy), (cx + 13, cy)),
                     ((cx, cy - 13), (cx, cy - 6)), ((cx, cy + 6), (cx, cy + 13))]:
            d.line([a, b], fill=col, width=2)
    elif kind == 'diag':          # 警告三角
        d.polygon([(cx, cy - 11), (cx + 12, cy + 10), (cx - 12, cy + 10)], outline=col, width=2)
        d.line([(cx, cy - 3), (cx, cy + 3)], fill=col, width=2)
        d.line([(cx, cy + 6), (cx, cy + 7)], fill=col, width=2)
    elif kind == 'chk':           # 对勾
        d.rounded_rectangle((cx - 10, cy - 10, cx + 10, cy + 10), 3, outline=col, width=2)
        d.line([(cx - 5, cy), (cx - 1, cy + 4), (cx + 6, cy - 5)], fill=col, width=2)
    elif kind == 'help1':         # 问号
        d.ellipse((cx - 11, cy - 11, cx + 11, cy + 11), outline=col, width=2)
        text(d, (cx, cy), '?', font('dinb', 16), col, 'mm')
    elif kind == 'mech':
        d.line([(cx - 5, cy + 10), (cx - 5, cy - 10)], fill=col, width=2)
        d.polygon([(cx - 10, cy - 5), (cx - 5, cy - 11), (cx, cy - 5)], fill=col)
        d.line([(cx + 5, cy - 10), (cx + 5, cy + 10)], fill=col, width=2)
        d.polygon([(cx, cy + 5), (cx + 5, cy + 11), (cx + 10, cy + 5)], fill=col)
    elif kind == 'rec':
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
        out = fill
        fg = C['text'] if not pressed else C['bg']
    else:
        fill = C['btn'] if not pressed else C['press']
        out = C['btn_line'] if not pressed else C['text']
        fg = C['text']
    rrect(d, box, 7, fill=fill, outline=out, width=1 if not pressed else 2)
    lab = wdg.get('label')
    if lab is None:          # 文字由控件显示(切换按钮)
        if not pressed:
            cy = y + h // 2
            d.polygon([(x + w - 16, cy - 5), (x + w - 10, cy), (x + w - 16, cy + 5)], fill=C['text'])
        return
    sub = wdg.get('sub')
    ic = wdg.get('icon')
    cx = x + w // 2
    if ic:
        icon(d, ic, x + 19, y + h // 2, C['text'])
        text(d, (x + 36, y + h // 2 - (7 if sub else 0)), lab, font('yhb', 16), fg, 'lm')
        if sub:
            text(d, (x + 36, y + h // 2 + 11), sub, subfont(sub, 10), C['top_sub'], 'lm')
    elif wdg.get('small'):        # ± 微调键
        cy = y + h // 2
        col = C['text']
        d.line([(cx - 6, cy), (cx + 6, cy)], fill=col, width=2)
        if lab == '+':
            d.line([(cx, cy - 6), (cx, cy + 6)], fill=col, width=2)
    else:
        if sub and h >= 34:
            text(d, (cx, y + h // 2 - 7), lab, font('yhb', 15), fg, 'mm')
            text(d, (cx, y + h // 2 + 11), sub, subfont(sub, 9), fg if prim else C['top_sub'], 'mm')
        else:
            text(d, (cx, y + h // 2), lab, font('yhb', 15), fg, 'mm')


def draw_widgets(img, page, pressed):
    for w in L.PAGES[page]['widgets']:
        if w['kind'] == 'btn':
            button(img, w, pressed)
        elif w['kind'] in ('num', 'xf'):
            fieldbox(img, w['rect'], w.get('unit'))


# ---------------------------------------------------------------- 各页静态内容
def page_start():
    img = Image.new('RGB', (L.W, L.H), C['bg'])
    vgrad(img, (0, 0, L.W, L.H), C['start1'], C['start2'])
    hex_pattern(img, (0, 0, L.W, L.H), r=18, color=C['hex_start'])
    d = ImageDraw.Draw(img)
    # 左侧大队标
    logo(img, 34, 70, 120)
    x = 204
    text(d, (x, 66), 'ROBOTPILOTS', font('wm', 34), C['text'])
    text(d, (x + 2, 108), '深圳大学 RobotPilots · 镖架电控', font('yh', 15), C['muted'])
    d.line([(x, 138), (x + 248, 138)], fill=C['line'], width=1)
    d.line([(x, 138), (x + 60, 138)], fill=C['purple'], width=2)
    text(d, (x, 148), 'RP27 DART CONSOLE', font('dinb', 18), C['blue'])
    text(d, (x, 176), '2027 赛季 · 妙板 DM-MC02 · 串口屏 V1.0', font('yh', 11), C['dim'])
    text(d, (x, 228), 'LOADING', font('din', 10), C['dim'])
    # 进度条底槽
    rrect(d, (203, 213, 452, 220), 3, fill=C['groove'])
    text(d, (L.W - 10, L.H - 8), 'SZU · RP', font('din', 9), C['dim'], 'rs')
    return img


def page_main(pressed):
    img = base('main')
    topbar(img, 'main')
    d = ImageDraw.Draw(img)
    card(img, (8, 42, 300, 104), '当前')
    card(img, (306, 42, 472, 104), '下一发 / 已发')
    # 下一发目标与拉力
    rrect(d, (8, 110, 472, 136), 6, fill=C['panel'], outline=C['line'])
    for tx, lab in ((18, '目标 Yaw'), (156, '变力 mm'), (310, '拉力 N')):
        text(d, (tx, 123), lab, font('yh', 13), C['muted'], 'lm')
    # 故障条与最近被拒
    rrect(d, (8, 142, 472, 178), 7, fill=C['field'], outline=C['line'])
    text(d, (16, 160), '故障', font('yhb', 15), C['text'], 'lm')
    rrect(d, (8, 182, 472, 211), 6, fill=C['panel'], outline=C['line'])
    text(d, (16, 197), '被拒', font('yh', 14), C['muted'], 'lm')
    draw_widgets(img, 'main', pressed)
    return img


def page_cover(pressed):
    """封面：标语 + 大号累计次数 + 进入控制台。次数各位由切图控件显示。"""
    img = Image.new('RGB', (L.W, L.H), C['bg'])
    vgrad(img, (0, 0, L.W, L.H), C['start1'], C['start2'])
    hex_pattern(img, (0, 0, L.W, L.H), r=18, color=C['hex_start'])
    d = ImageDraw.Draw(img)
    # 队标与队名：一组，水平居中
    lh = 66
    lw = round(LOGO_MASK.width * lh / LOGO_MASK.height)
    f1, f2 = font('yhb', 29), font('yh', 15)
    t1, t2 = 'RobotPilots 战队', '深圳大学 · RP27 镖架控制台'
    tw = max(d.textlength(t1, font=f1), d.textlength(t2, font=f2))
    x = round((L.W - (lw + 18 + tw)) / 2)
    logo(img, x, 12, lh)
    text(d, (x + lw + 18, 34), t1, f1, C['text'], 'lm')
    text(d, (x + lw + 18, 64), t2, f2, C['muted'], 'lm')
    d.line([(60, 88), (420, 88)], fill=C['line'], width=1)
    d.line([(210, 88), (270, 88)], fill=C['purple'], width=2)
    # 第一行：7 分钟的飞驰，源于
    fa, fb = font('dinb', 28), font('yh', 19)
    tail = '分钟的飞驰，源于'
    wa, wb = d.textlength('7', font=fa), d.textlength(tail, font=fb)
    x = (L.W - (wa + 8 + wb)) / 2
    text(d, (x, 115), '7', fa, C['blue'], 'ls')
    text(d, (x + wa + 8, 114), tail, fb, C['text'], 'ls')
    # 第二行：[xxxx] / 7000 次的测试
    x0, y0, w0, h0 = L.COVER_DIG_RECTS[0]
    x1 = L.COVER_DIG_RECTS[-1][0] + L.COVER_DIG_RECTS[-1][2]
    cy = y0 + h0 // 2
    rrect(d, (x0 - 4, y0, x1 + 3, y0 + h0 - 1), 8, fill=C['field'], outline=C['line'])
    for r in L.COVER_DIG_RECTS[1:]:
        d.line([(r[0], y0 + 9), (r[0], y0 + h0 - 10)], fill=C['panel2'], width=1)
    d.line([(x0 + 6, y0 + h0 - 2), (x1 - 7, y0 + h0 - 2)], fill=C['navy'], width=1)
    goal = '/ %d' % L.SHOT_TOTAL_TARGET
    tx = x1 + 16
    text(d, (tx, cy + 3), goal, font('dinb', 32), C['muted'], 'lm')
    tx += d.textlength(goal, font=font('dinb', 32)) + 10
    text(d, (tx, cy + 1), '次的测试', font('yh', 19), C['text'], 'lm')
    print('cover row2 right edge', tx + d.textlength('次的测试', font=font('yh', 19)), 'left', x0)
    bx, by, bw, bh = W_('cover', 'j0')['rect']
    rrect(d, (bx - 1, by - 1, bx + bw, by + bh), 3, fill=C['groove'])
    draw_widgets(img, 'cover', pressed)
    return img


def W_(page, name):
    return next(w for w in L.PAGES[page]['widgets'] if w['name'] == name)


def cover_digit(cover, ch, col):
    """切图源：封面底图上每个数字位都画同一个字符。位框外在量化后填黑(见 flat_outside)。"""
    img = cover.copy()
    d = ImageDraw.Draw(img)
    for x, y, w, h in L.COVER_DIG_RECTS:
        text(d, (x + w // 2, y + h // 2 - 1), ch, font('dinb', 42), col, 'mm')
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
    text(d, (148, 17), '当前', font('yh', 13), C['top_sub'], 'lm')
    for x, name, wn in ((182, 'Yaw', 'x_yr'), (332, '变力', 'x_tr')):
        bx, by, bw, bh = next(w for w in L.PAGES['shot']['widgets'] if w['name'] == wn)['rect']
        text(d, (x, 17), name, font('yhb', 14), C['text'], 'lm')
        rrect(d, (bx - 2, by - 1, bx + bw + 1, by + bh), 4, fill=C['field'], outline=C['line'])
        text(d, (bx + bw + 6, 18), 'mm', font('din', 11), C['top_sub'], 'lm')
    # 表头
    hy = 47
    text(d, (10, hy), '发序', font('yh', 12), C['muted'], 'lm')
    text(d, (156, hy), 'Yaw 位置  mm', font('yh', 12), C['muted'], 'mm')
    text(d, (368, hy), '变力位置  mm', font('yh', 12), C['muted'], 'mm')
    d.line([(8, 55), (472, 55)], fill=C['line'])
    for i, lab in enumerate(L.SHOT_ROWS):
        y, rh = L.shot_row(i)
        cy = y + rh // 2
        if i == 4:                      # 整体偏置行，紫底区分
            rrect(d, (8, y - 1, 472, y + rh + 1), 6, fill=C['all_bg'])
            text(d, (32, cy - 8), '整体', font('yhb', 14), C['text'], 'mm')
            text(d, (32, cy + 9), '偏置', font('yhb', 14), C['text'], 'mm')
            continue
        pts = [(32 + 12 * math.cos(math.radians(60 * k + 30)), cy + 12 * math.sin(math.radians(60 * k + 30)))
               for k in range(6)]
        d.polygon(pts, fill=C['panel2'], outline=C['navy'])
        text(d, (32, cy), lab, font('dinb', 14), C['text'], 'mm')
    draw_widgets(img, 'shot', pressed)
    return img


def page_diag(pressed):
    img = base('diag')
    topbar(img, 'diag')
    d = ImageDraw.Draw(img)
    for i in range(L.DIAG_N):
        y = L.DIAG_Y0 + i * L.DIAG_DY
        rrect(d, (8, y, 472, y + L.DIAG_DY - 4), 7, fill=C['panel'], outline=C['line'])
        d.line([(12, y + 8), (12, y + L.DIAG_DY - 12)], fill=C['blue'], width=3)
    draw_widgets(img, 'diag', pressed)
    return img


def page_rec(pressed):
    img = base('rec')
    topbar(img, 'rec')
    d = ImageDraw.Draw(img)
    y1 = L.REC_Y0 + L.REC_N * L.REC_DY
    rrect(d, (6, L.REC_Y0 - 1, 474, y1), 6, fill=C['panel'], outline=C['line'])
    for i in range(1, L.REC_N):
        y = L.REC_Y0 + i * L.REC_DY - 1
        d.line([(10, y), (470, y)], fill=C['panel2'])
    draw_widgets(img, 'rec', pressed)
    return img


def page_chk(pressed):
    img = base('chk')
    topbar(img, 'chk')
    d = ImageDraw.Draw(img)
    card(img, (8, 42, 234, 264), '设备')
    card(img, (242, 42, 472, 264), '机构')
    for col, labs in ((20, L.CHK_A), (254, L.CHK_B)):
        for i, lab in enumerate(labs):
            text(d, (col, L.CHK_Y0 + i * L.CHK_DY + 13), lab, font('yh', 14), C['text'], 'lm')
    draw_widgets(img, 'chk', pressed)
    return img


# 说明页表格：每行 (S1, S2, 怎么拨, 会怎样)，'-' 为不用管；
# 拨轮一律写明往上/往下、拨几下。内容须与 dart_fsm.c 一致。
HELP_OPS = {
    'help3': ([
        ('下', '-', '开遥控，再给镖架上电', '机构不动，屏上遥控在线'),
        ('上', '-', '看滑台没扣着，人离远', '自动找零，再去记忆点'),
        ('下', '-', '等停稳，装镖，人退开', '停机，装镖时必须在下'),
        ('中', '上', '拨轮往上 1 下', '上膛，约 5 秒后“待发”'),
        ('中', '上', '前方没人，往上 1 下', '发射，约 0.4 秒后出镖'),
        ('下', '-', '再装一支，重复第 4、5 步', '打下一发'),
    ], [('muted', '拨轮拨一下要回中，才能拨下一下；按着不放只算一下。'),
        ('amber', '中途不对劲：拨轮往下 1 下，马上停在原地。')]),
    'help4': ([
        ('中', '-', '停：拨轮往下 1 下', '停在原地，扣着的还扣着'),
        ('中', '上', '接着打：拨轮往上 1 下', '从停下的那一步继续'),
        ('上', '上', '卸力：3 秒内往上 2 下', '顶住滑台、开锁、慢慢送回'),
        ('下', '-', '卸力停在半路：S1 拨到下', '慢慢送回顶部，等它停稳'),
        ('上', '下', '收机：拨轮往上 1 下', '变力、Yaw 回起点，再断电'),
        ('上', '下', '去预设：拨轮往下 1 下', '变力、Yaw 去这一发的位置'),
    ], [('amber', '想接着打就别切手动：手动一动，就只能卸力重来。'),
        ('red', '滑台没扣着时别卸力，会把滑台推到锁上卡住。')]),
    'help6': ([
        ('下', '-', '看滑台没扣着，上电开遥控', '扣着的话，看下一页'),
        ('上', '-', '不赶时间：等它自己走完', '变力最慢，约 80～105 秒'),
        ('上', '上', '赶时间：上膛回顶后往下 1 下', '取消找零，三轴停住'),
        ('上', '中', '左摇杆往下推，看着变力', '往顶部走，每秒约 1 厘米'),
        ('上', '中', '离顶 1～2 厘米就松手', '没有限位，撞顶会卡死'),
        ('上', '上', '拨轮往下 1 下', '重新找零，再去记忆点'),
    ], [('muted', '设置不会丢。第 3 步要在变力还在走时拨；往上推是拉紧，别推反。'),
        ('amber', '撞顶报“变力轴故障”：S1 拨到下清掉，再做第 6 步。')]),
    'help7': ([
        ('下', '-', '人离开前方，上电开遥控', '锁保持不动，滑台还扣着'),
        ('上', '-', '等上膛自己回到顶部', '拨弹板、变力会动，滑台不动'),
        ('上', '上', '3 秒内拨轮往上 2 下', '卸力：顶住、开锁、送回'),
        ('-', '-', '看滑台回顶、拉力变小', '这之后人才能靠近'),
    ], [('red', '扣着时别去半自动拨轮！屏上问“请看滑台”，就是让你先看清。'),
        ('amber', '板载灯不闪＝主控死机：人先离开，断电重启，按这页做。'),
        ('muted', '断电不等于卸力，拉簧还拉着。卸完力再打下一发。')]),
    'help8': ([
        ('-', '-', '遥控断：先别靠近，等停稳', '下拉途中会自己慢慢送回'),
        ('下', '-', '重连后 S1 先拨到下', '不先拨到下，怎么拨都没用'),
        ('中', '上', '接着打：拨轮往上 1 下', '从停下的那一步继续'),
        ('上', '上', '不打了：3 秒内往上 2 下', '卸力（先看清是扣着的）'),
        ('-', '-', '屏黑或 NO LINK：查屏线', '遥控照样能打，数值别信'),
        ('上', '下', '换电池：卸力后往上 1 下', '收机停稳，S1 到下再断电'),
    ], [('amber', '扣着时遥控没电：换遥控的电池，别断镖架的电。'),
        ('muted', '接着打被拒“储能未确认”：说明断在锁的那一下，去卸力。')]),
    'help10': ([
        ('下', '-', '电机掉线：先拨到下，查线', '查电调供电、CAN 线'),
        ('上', '上', '红字没了，往下 1 下', '重新找零（掉线会丢零点）'),
        ('上', '上', '扣着的：3 秒内往上 2 下', '找完零先卸力，再重来'),
        ('下', '-', '上膛掉一边：马上拨到下', '另一边慢慢送回，别靠近'),
        ('下', '-', '轴故障：拨到下，查卡哪里', '故障清掉，上膛会先送回'),
        ('中', '上', '查好后往上 1 下', '从停下的那一步继续'),
    ], [('muted', '供弹卡住：中档往下 1 下，S1 到下，手动把镖挂好，人退开，'),
        ('muted', '再 S1 中、S2 下，往上 1 下。步骤超时：S1 到下，看记录页。')]),
}

# 说明页表格：每行 (情况, 怎么做)
HELP_QA = {
    'help5': ([
        ('四发都偏', '偏置页改最上面的“整体偏置”'),
        ('只有一发偏', '偏置页只改那一发'),
        ('打近、打远', '打近了变力加大，打远了变力减小'),
        ('左右偏', 'Yaw 先加 1.0 打一发，看往哪边动，再定加减'),
        ('存下来', 'S1 拨到下，点“应用保存”；不在下，断电就丢'),
        ('记当前位置', '“记Yaw”“记变力”按 2 次，四发都记成现在的'),
        ('用遥控微调', 'S1 上 S2 中：左杆上拉紧、下放松，右杆管 Yaw'),
    ], [('muted', '总览的故障条和“被拒”行，会轮流显示原因和怎么办。')]),
    'help9': ([
        ('完全没反应', 'S1 先拨到下，再拨回来；拨轮要先回中'),
        ('未找零', 'S1 上 S2 上，拨轮往下 1 下，等停稳'),
        ('已储能，真扣着', 'S1 上 S2 上，3 秒内往上 2 下，卸力'),
        ('已储能，没扣着', '变力太紧：S1 上 S2 中，左摇杆往下推一点'),
        ('储能未确认', 'S1 上 S2 上，往上 1 下；真扣着再补 1 下'),
        ('供弹未标定', 'S1 上 S2 中，拨轮往下，拨到显示第 1 发'),
        ('测力断请看滑台', '没扣着，等 1 秒再往上 1 下；扣着就去卸力'),
        ('没到位', '等变力、Yaw 停稳，再往上 1 下'),
        ('裁判不允许', '等舱门全开，再往上 1 下'),
    ], [('muted', '先看总览“被拒”那一行写的是哪种，再照着做。')]),
    'help11': ([
        ('显示待发，滑台却', '没扣住。清空前方，S1 中 S2 上，往上 1 下开锁，'),
        ('还在顶上', '再 S1 到下，把镖装好重来。不要去卸力'),
        ('拨了发射，滑台', '没放开，还扣着。等屏上回“空闲”，人别靠近：'),
        ('没动，拉力没降', 'S1 上 S2 上，右杆轻推一下，3 秒内往上 2 下'),
        ('滑台停在半路', '人别靠近。S1 上 S2 中，左摇杆往下推，'),
        ('', '变力松到顶，S1 到下，断电后从侧后方取'),
        ('滑台回顶，镖还在', 'S1 到下，从侧后方取镖，查挂钩再装'),
    ], [('red', '同一种情况连着出两次就停，查撒放器和绳子，别硬打。')]),
    'help12': ([
        ('要伤到人了', '直接断总电源。断电不等于卸力，人也别靠近'),
        ('机构要动之前', '找零、储能、卸力、发射前，人离开机构和射线'),
        ('每次开机', '先看滑台扣没扣着，再动拨轮'),
        ('测力', '绳子挂好后不要再去皮'),
        ('上场前', '看总览顶栏，必须显示“比赛”'),
        ('R50', '七分钟以外不能拉紧拉簧，准备阶段不能上膛'),
        ('闸门', '正在开、关时不能发射；自检开门不是许可'),
        ('R41', '不能往场外打，可直接红牌'),
    ], []),
}


def help_cell(d, x, y, s, f, fill, w):
    """写一格并检查宽度，超宽直接报错，避免字叠到下一列。"""
    assert d.textlength(s, font=f) <= w, '超宽 %d>%d：%s' % (d.textlength(s, font=f), w, s)
    text(d, (x, y), s, f, fill, 'lm')


def help_notes(d, notes):
    """页底提示，返回表格可用的下边界。"""
    y = 268 - 18 * len(notes)
    for i, (col, s) in enumerate(notes):
        help_cell(d, 12, y + i * 18 + 9, s, font('yh', 13), C[col], 460)
    return y - 2


def page_help(page):
    img = base(page)
    topbar(img, page)
    d = ImageDraw.Draw(img)
    if page == 'help1':
        text(d, (12, 49), '平时用', font('yhb', 14), C['prim_p'], 'lm')
        text(d, (248, 49), '出状况了，点这里', font('yhb', 14), C['amber'], 'lm')
        text(d, (12, 248), '左上角箭头回总览', font('yh', 12), C['muted'], 'lm')
    elif page == 'help2':
        # 模式行
        for i, (k, m, t) in enumerate([('S1 下', '安全', '停机、清故障'), ('S1 上', '手动', '单独动机构'),
                                       ('S1 中', '半自动', '上膛、发射')]):
            x = 8 + i * 157
            rrect(d, (x, 38, x + 150, 74), 6, fill=C['panel2'], outline=C['line'])
            text(d, (x + 10, 56), k, font('yhb', 16), C['prim_p'], 'lm')
            text(d, (x + 58, 48), m, font('yhb', 14), C['text'], 'lm')
            text(d, (x + 58, 65), t, font('yh', 12), C['muted'], 'lm')
        rows = [('手动', '上', '右杆上下：上膛', '1 下：开或锁撒放器 *', '1 下：三轴找零'),
                ('', '中', '左杆变力，右杆 Yaw', '1 下：测供弹，一次一动', '1 下：换镖号 1-4'),
                ('', '下', '', '1 下：收机', '1 下：去预设位置'),
                ('半自动', '上', '', '1 下上膛，再 1 下发射', '1 下：停住'),
                ('', '中', '', '1 下：打完自动备下一发', '1 下：停住'),
                ('', '下', '', '1 下：手动挂好镖，接着走', '1 下：停住')]
        xs = (14, 62, 86, 211, 372)
        ws = (46, 22, 123, 160, 100)
        for x, h in zip(xs, ('S1', 'S2', '摇杆', '拨轮往上', '拨轮往下')):
            text(d, (x, 85), h, font('yhb', 13), C['muted'], 'lm')
        for i, r in enumerate(rows):
            y = 94 + i * 23
            rrect(d, (8, y, 472, y + 21), 4, fill=C['panel'] if i < 3 else C['all_bg'])
            for k, (x, v, w) in enumerate(zip(xs, r, ws)):
                help_cell(d, x, y + 10, v, font('yhb' if k < 2 else 'yh', 13),
                          C['prim_p'] if k < 2 else C['text'], w)
        help_notes(d, [('amber', '* 扣着时 1 下不会开，3 秒内往上 2 下才执行卸力。'),
                       ('muted', '开机、重连后 S1 要先拨到下一次。手动找零中再往下 1 下＝取消。')])
    elif page in HELP_OPS:
        rows, notes = HELP_OPS[page]
        bottom = help_notes(d, notes)
        xs = (30, 58, 84, 284)
        for x, h in zip(xs, ('S1', 'S2', '怎么拨', '会怎样')):
            text(d, (x, 45), h, font('yhb', 13), C['muted'], 'lm')
        dy = min(31, (bottom - 54) // len(rows))
        for i, r in enumerate(rows):
            y = 54 + i * dy
            cy = y + (dy - 2) // 2
            rrect(d, (8, y, 472, y + dy - 3), 4, fill=C['panel'] if i % 2 == 0 else C['panel2'])
            text(d, (14, cy), '%d' % (i + 1), font('dinb', 13), C['prim_p'], 'lm')
            for k, (x, v, w) in enumerate(zip(xs, r, (24, 24, 198, 186))):
                v = '' if (v == '-') else v
                help_cell(d, x, cy, v, font('yhb' if k < 2 else 'yh', 14 if k < 3 else 13),
                          C['prim_p'] if k < 2 else C['text'] if k == 2 else C['teal'], w)
    else:
        rows, notes = HELP_QA[page]
        bottom = help_notes(d, notes)
        dy = min(30, (bottom - 40) // len(rows))
        for i, (q, t) in enumerate(rows):
            y = 40 + i * dy
            cy = y + (dy - 2) // 2
            rrect(d, (8, y, 472, y + dy - 3), 4, fill=C['panel'] if i % 2 == 0 else C['panel2'])
            help_cell(d, 14, cy, q, font('yhb', 14), C['prim_p'], 116)
            help_cell(d, 136, cy, t, font('yh', 14), C['text'], 334)
    draw_widgets(img, page, False)
    return img


def page_sys(pressed):
    img = base('sys')
    topbar(img, 'sys')
    d = ImageDraw.Draw(img)
    card(img, (8, 42, 248, 214), '固件与参数')
    for i, (lab, y) in enumerate(zip(['固件版本', '参数版本', '上电载入', '最近保存', '保存次数'], SYS_ROWS)):
        text(d, (20, y), lab, font('yh', 13), C['muted'], 'lm')
    card(img, (256, 124, 472, 214), None)
    text(d, (268, 140), '保存说明', font('yh', 12), C['blue'], 'lm')
    for i, s in enumerate(['S1 拨到下才能存，要按两次', '存的时候主控会停 1 到 2 秒',
                           '内容：偏置、测力标定、力闭环']):
        text(d, (268, 160 + i * 18), s, font('yh', 12), C['muted'], 'lm')
    draw_widgets(img, 'sys', pressed)
    return img


def watermark(img, page):
    """背景隐约的队标和队名。只提亮暗处，文字、按钮等亮处不受影响。"""
    m = Image.new('L', img.size, 0)
    # 说明页字多，水印再淡一些；封面和开机页已有大队标，水印放右下出血
    h, cx, cy, k = {'cover': (250, 400, 190, 20), 'start': (300, 400, 170, 20)}.get(
        page, (190, 240, 146, 18 if page.startswith('help') else 26))
    w = round(LOGO_MASK.width * h / LOGO_MASK.height)
    m.paste(LOGO_MASK.resize((w, h), Image.LANCZOS), (cx - w // 2, cy - h // 2))
    a = np.asarray(img).astype(np.float32)
    wm = np.asarray(m).astype(np.float32) / 255
    if page not in ('cover', 'start'):
        wm[:36] = 0                         # 不进顶栏
    dark = np.clip((95 - a.max(axis=2)) / 45, 0, 1)
    a += (wm * dark)[:, :, None] * np.array([0.36, 0.5, 1.0]) * k * 1.5
    return Image.fromarray(np.clip(a, 0, 255).astype(np.uint8))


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
    imgs = {'start': watermark(page_start(), 'start'), 'cover': watermark(page_cover(False), 'cover'),
            'cover_p': watermark(page_cover(True), 'cover')}
    for i in range(10):
        imgs['cd%d' % i] = cover_digit(imgs['cover'], str(i), C['blue'])
    imgs['cdz'] = cover_digit(imgs['cover'], '0', C['line'])
    for p, fn in [('main', page_main), ('shot', page_shot), ('diag', page_diag),
                  ('rec', page_rec), ('chk', page_chk), ('sys', page_sys)]:
        imgs[p] = watermark(fn(False), p)
        imgs[p + '_p'] = watermark(fn(True), p)
    for p in L.HELP:
        imgs[p] = watermark(page_help(p), p)
    for i, n in enumerate(PIC_ORDER):
        q = to565(imgs[n])
        if n.startswith('cd'):
            q = flat_outside(q)
        q.save(os.path.join(OUT, '%02d_%s.png' % (i, n)))
    print('rendered', len(PIC_ORDER), 'images ->', os.path.abspath(OUT))


if __name__ == '__main__':
    main()
