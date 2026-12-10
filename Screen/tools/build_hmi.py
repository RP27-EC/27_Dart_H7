# -*- coding: utf-8 -*-
"""不经 USART HMI 编辑器，直接生成 RP27 镖架串口屏工程 RP27_Dart_Screen.HMI。

输入：
  ../images/NN_*.png      render_bg.py 渲染的 13 张背景(常态/按下态)
  26 国赛工程 HMI          提供字库、控件模板和系统键盘页 keybdB
输出：
  ../RP27_Dart_Screen.HMI

用法：python build_hmi.py [26工程.HMI路径] [输出路径]

NOTE: 文件格式由样本逆向得到，不是官方文档。页面校验只在已知的(长度, 控件数)上可算，
所以每页先用空变量控件补齐控件数，再用注释行补齐长度，落到 PAGE_D 表里的某一项；
main.HMI 与容器表校验可直接计算。
生成后须用 USART HMI 打开并编译一次确认无报错，再下载到屏。
"""
import io
import os
import struct
import sys

from PIL import Image
import numpy as np

import layout as L

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.normpath(os.path.join(HERE, '..'))
IMG_DIR = os.path.join(ROOT, 'images')
OUT = os.path.join(ROOT, 'RP27_Dart_Screen.HMI')
SRC26 = r'G:\STM32_ALL\RM\code\26_code\uart_cotrol.HMI'

# 与 render_bg.PIC_ORDER 一致；封面相关图片追加在末尾
PIC_ORDER = ['start', 'main', 'main_p', 'shot', 'shot_p', 'mech', 'mech_p',
             'feed', 'feed_p', 'force', 'force_p', 'sys', 'sys_p',
             'cover', 'cover_p'] + ['cd%d' % i for i in range(10)] + ['cdz']
PIC = {n: i for i, n in enumerate(PIC_ORDER)}
PID = L.PID
C565 = L.C565

# ============================================================================
# CRC32(多项式 0x04C11DB7，非反射，MSB 先行)
# ============================================================================
POLY = 0x04C11DB7
_T = []
for _i in range(256):
    _c = _i << 24
    for _ in range(8):
        _c = ((_c << 1) ^ POLY) & 0xffffffff if _c & 0x80000000 else (_c << 1) & 0xffffffff
    _T.append(_c)


def _feed(c, bb):
    return _T[((c >> 24) ^ bb) & 0xff] ^ ((c << 8) & 0xffffffff)


def mulmod(a, b):
    """GF(2)[x]/(x^32+POLY) 乘法。"""
    r = 0
    for i in range(31, -1, -1):
        r = ((r << 1) ^ POLY) & 0xffffffff if r & 0x80000000 else r << 1
        if (b >> i) & 1:
            r ^= a
    return r


def xpow(n):
    r, base = 1, 2
    while n:
        if n & 1:
            r = mulmod(r, base)
        base = mulmod(base, base)
        n >>= 1
    return r


X320 = xpow(320)


def crc_byte_words(data, init=0):
    """每个字节扩成一个 32 位字(高 3 字节为 0)送入。"""
    c = init
    for x in data:
        c = _feed(_feed(_feed(_feed(c, 0), 0), 0), x)
    return c


def crc_le_words(data, init=0):
    """按小端 u32 字送入(STM32 硬件 CRC 方式)。"""
    c = init
    for i in range(0, len(data) // 4 * 4, 4):
        w = struct.unpack_from('<I', data, i)[0]
        for k in (24, 16, 8, 0):
            c = _feed(c, (w >> k) & 0xff)
    return c


# 页面校验 = PAGE_D[(长度, 控件数)] ^ crc_byte_words(内容[4:]) * x^320。
# PAGE_D 由编辑器保存的有效页面反推。只按长度取常数会被编辑器拒收(控件数不同时)，
# 所以键同时包含控件数；表外的组合无法计算。
PAGE_D = {
    (1684, 2): 0xd2672f1e, (2059, 3): 0xc80e1ef0, (2094, 3): 0x19a48efd, (2222, 4): 0xf995c827,
    (2641, 3): 0xf5856ee3, (2643, 3): 0x485f75d1, (2647, 3): 0x96fa0bf1, (2732, 3): 0x87342a71,
    (3557, 4): 0xb3019921, (3588, 4): 0x24df5420, (3870, 5): 0xcb70d0a2, (3897, 5): 0xe6d146f2,
    (5313, 7): 0x0725bc75, (5436, 6): 0xbe55a9e6, (5795, 7): 0xc1b1d1af, (6061, 3): 0xaafa9502,
    (8266, 9): 0x47763b57, (8519, 10): 0xf6281c77, (9085, 11): 0x6fdbf308, (10320, 13): 0x337f00e0,
    (12321, 14): 0x9e0a833a, (13072, 13): 0xf280a4b5, (13343, 16): 0x4d97097e, (13677, 15): 0x6c289e3a,
    (14627, 8): 0x0c367b84, (16941, 17): 0x826872ff, (17722, 17): 0xfebd068d, (22535, 23): 0xa8d7ac1d,
    (22950, 25): 0xebbc3ec9, (25443, 28): 0xdb53737d, (25474, 28): 0xbe57d641, (40201, 42): 0x14d4f64a,
}
MAIN_TAIL = 0xdd3b9c20      # main.HMI 校验尾常数
TABLE_XOR = 0xf5d03d45      # 容器文件表校验异或常数


def page_checksum(b):
    return PAGE_D[(len(b), struct.unpack_from('<I', b, 12)[0])] ^ mulmod(crc_byte_words(b[4:]), X320)


def main_checksum(b):
    return mulmod(crc_byte_words(b[4:], 0xffffffff), X320) ^ MAIN_TAIL


# ============================================================================
# HMI 容器
# ============================================================================
def read_hmi(path):
    b = open(path, 'rb').read()
    off, fs, order = 4, {}, []
    while True:
        name = b[off:off + 16]
        st, sz = struct.unpack_from('<II', b, off + 16)
        if st == 0 and sz == 0:
            break
        if name[0] != 0 and b[off + 24] == 0:
            n = name.split(b'\0')[0].decode('latin1')
            fs[n] = b[st:st + sz]
            order.append(n)
        off += 28
    return fs, order


def write_hmi(path, flist):
    n = len(flist)
    tbl = bytearray(4 + 28 * n)
    struct.pack_into('<I', tbl, 0, n)
    off = 0x700000
    for i, (nm, d) in enumerate(flist):
        e = 4 + 28 * i
        nb = nm.encode('latin1')
        tbl[e:e + 16] = nb + b'\0' * (16 - len(nb))
        struct.pack_into('<II', tbl, e + 16, off, len(d))
        off += len(d)
    tbl += struct.pack('<I', crc_le_words(bytes(tbl) + b'\0' * 4, 0xffffffff) ^ TABLE_XOR)
    hdr = bytearray(0x700000)
    hdr[0:len(tbl)] = tbl
    hdr[0x80000:0x80000 + len(tbl)] = tbl
    hdr[0x380000:0x380004] = b'\xff\xff\xff\xff'
    hdr[0x6ffff8:0x700000] = b'ver21234'
    with open(path, 'wb') as f:
        f.write(hdr)
        for _, d in flist:
            f.write(d)


# ============================================================================
# 图片资源：.i 为 RGB565 游程编码(设备用)，.is 为 PNG 原图(编辑器显示用)
# ============================================================================
def _enc_row(row):
    groups, runs, px, i, n = [], [], [], 0, len(row)
    while i < n:
        cap = 14 if not runs else 15      # 每组首段最多 14，与编辑器一致
        c, j = row[i], i
        while j < n and row[j] == c and j - i < cap:
            j += 1
        runs.append(j - i)
        px.append(c)
        i = j
        if len(runs) == 8:
            groups.append((runs, px))
            runs, px = [], []
    if runs:
        groups.append((runs + [0] * (8 - len(runs)), px + [px[-1]] * (8 - len(px))))
    return groups


def _ctl(runs):
    if runs == [1] * 8:                   # 编辑器对 8 个单像素组固定写 1F 11 11 11
        return bytes([0x1f, 0x11, 0x11, 0x11])
    return bytes(runs[2 * k] | (runs[2 * k + 1] << 4) for k in range(4))


def encode_i(rgb):
    a = np.asarray(rgb.convert('RGB')).astype(np.uint32)
    h, w = a.shape[:2]
    v = ((a[..., 0] >> 3) << 11) | ((a[..., 1] >> 2) << 5) | (a[..., 2] >> 3)
    stream, rowinfo = bytearray(), []
    for y in range(h):
        so = 20 + len(stream)
        cnts = []
        for runs, px in _enc_row(v[y].tolist()):
            stream += _ctl(runs) + struct.pack('<8H', *px)
            cnts.append(sum(runs) if runs != [1] * 8 else 8)
        rowinfo.append((so, cnts))
    X = 20 + len(stream)
    io_ = X + 8 * h
    tab, info = bytearray(), bytearray()
    for so, cnts in rowinfo:
        tab += struct.pack('<II', so, io_)
        info += bytes(cnts)
        io_ += len(cnts)
    body = struct.pack('<II', 1, X) + b'\0' * 12 + stream + tab + info
    return bytes.fromhex('0a600103') + b'\0' * 4 + struct.pack('<IHHI', 24, w, h, len(body)) + b'\0' * 4 + body


def encode_is(png_bytes, w, h):
    return (bytes.fromhex('0a640101') + b'\0' * 4 + struct.pack('<IHHI', 27, w, h, len(png_bytes))
            + b'\0' * 4 + b'png' + png_bytes)


# ============================================================================
# 页面(.pa)序列化
# ============================================================================
def parse_obj(o):
    vl = struct.unpack_from('<I', o, 0)[0]
    ver, p, items = o[4:4 + vl], 4 + vl, []
    while p < len(o):
        n = struct.unpack_from('<I', o, p)[0]
        if n == 0:
            items.append(('end',))
            p += 4
            break
        raw = o[p + 4:p + 4 + n]
        if raw.startswith(b'codes'):
            hdr = raw.decode('latin1')
            cnt = int(hdr.rsplit('-', 1)[1])
            p += 4 + n
            lines = []
            for _ in range(cnt):
                n2 = struct.unpack_from('<I', o, p)[0]
                lines.append(o[p + 4:p + 4 + n2])
                p += 4 + n2
            items.append(['code', hdr.rsplit('-', 1)[0], lines])
        else:
            items.append(['attr', raw[:16], raw[16:]])
            p += 4 + n
    assert p == len(o)
    return {'ver': ver, 'items': items}


def ser_obj(ob):
    out = bytearray(struct.pack('<I', len(ob['ver'])) + ob['ver'])
    for it in ob['items']:
        if it[0] == 'attr':
            out += struct.pack('<I', 16 + len(it[2])) + it[1] + it[2]
        elif it[0] == 'code':
            h = ('%s-%d' % (it[1], len(it[2]))).encode('latin1')
            out += struct.pack('<I', len(h)) + h
            for ln in it[2]:
                out += struct.pack('<I', len(ln)) + ln
        else:
            out += b'\0\0\0\0'
    return bytes(out)


def parse_page(d):
    hsz, cnt = struct.unpack_from('<II', d, 8)
    objs = []
    for i in range(cnt):
        st, sz, _ = struct.unpack_from('<III', d, hsz + 12 * i)
        objs.append(parse_obj(d[hsz + st:hsz + st + sz]))
    return {'hdr': bytearray(d[:hsz]), 'objs': objs}


def ser_page(pg):
    hdr = bytearray(pg['hdr'])
    blobs = [ser_obj(o) for o in pg['objs']]
    tbl, off = bytearray(), 12 * len(blobs)
    for b in blobs:
        tbl += struct.pack('<III', off, len(b), 0)
        off += len(b)
    total = len(hdr) + len(tbl) + sum(len(b) for b in blobs)
    struct.pack_into('<IIII', hdr, 0, 0, total, len(hdr), len(blobs))
    return bytes(hdr) + bytes(tbl) + b''.join(blobs)


def _attr(ob, name):
    for it in ob['items']:
        if it[0] == 'attr' and it[1].rstrip(b'\0') == name.encode():
            return it
    raise KeyError(name)


def seta(ob, name, val):
    it = _attr(ob, name)
    if isinstance(val, int):
        val = (val & ((1 << (8 * len(it[2]))) - 1)).to_bytes(len(it[2]), 'little')
    elif isinstance(val, str):
        val = val.encode('gb2312')
    it[2] = val


def geta(ob, name):
    v = _attr(ob, name)[2]
    return int.from_bytes(v, 'little')


def setcode(ob, sec, lines):
    for it in ob['items']:
        if it[0] == 'code' and it[1] == sec:
            it[2] = [ln.encode('gb2312') for ln in lines]
            return
    raise KeyError(sec)


def clear_code(ob):
    for it in ob['items']:
        if it[0] == 'code':
            it[2] = []


def clone(ob):
    return {'ver': ob['ver'], 'items': [list(it) if it[0] != 'code' else ['code', it[1], list(it[2])]
                                        for it in ob['items']]}


def _pad_lines(sec, orig, pg, target):
    """在 sec 末尾追加注释行，使页面长度恰为 target；做不到返回 False。"""
    need = target - len(ser_page(pg))
    lines = []
    while need > 0:
        c = min(need - 4, 72)
        if 0 < need - 4 - c < 6:           # 剩余不足一行最小长度
            c = need - 4 - 6
        lines.append(b'//' + b'-' * (c - 2))
        need -= 4 + c
    sec[2] = orig + lines
    for _ in range(4):                     # 行数位数变化时微调最后一行
        diff = target - len(ser_page(pg))
        if diff == 0 or not lines:
            break
        sec[2][-1] = sec[2][-1] + b'-' * diff if diff > 0 else sec[2][-1][:diff]
    return len(ser_page(pg)) == target and all(len(x) >= 2 for x in sec[2][len(orig):])


def pad_and_sign(pg, make_dummy, pad_obj=0, pad_sec='codesload'):
    """补空变量控件到参考控件数、补注释行到参考长度，再写校验。"""
    n0 = len(pg['objs'])
    sec = next(it for it in pg['objs'][pad_obj]['items'] if it[0] == 'code' and it[1] == pad_sec)
    orig = list(sec[2])
    for target, cnt in sorted(k for k in PAGE_D if k[1] >= n0):
        pg['objs'] = pg['objs'][:n0] + [make_dummy(i, n0 + i) for i in range(cnt - n0)]
        sec[2] = list(orig)
        if len(ser_page(pg)) + 8 > target:
            continue
        if _pad_lines(sec, orig, pg, target):
            b = bytearray(ser_page(pg))
            struct.pack_into('<I', b, 0, page_checksum(b))
            return bytes(b)
    raise RuntimeError('页面过大(%d 个控件)，PAGE_D 中没有可用组合' % n0)


# ============================================================================
# 串口屏 -> 主控 帧：A6 | CMD | LEN | 载荷(int32 小端) | CRC16-Modbus(低字节在前)
# ============================================================================
CMD_PAGE, CMD_HB, CMD_SHOT, CMD_MECH, CMD_FEED, CMD_FORCE, CMD_ACT = 0x01, 0x02, 0x10, 0x11, 0x12, 0x13, 0x20
ACT_SAVE, ACT_TARE = 1, 2
ACT_TEACH_ALL = 15          # 记变力当前位置为四发基准(主控 screen_protocol V1.2)


def frame_const(cmd, payload):
    hx = ' '.join('%02X' % v for v in [0xA6, cmd, len(payload)] + list(payload))
    return ['crcrest 1,0xffff', 'printh ' + hx, 'crcputh ' + hx, 'prints crcval,2']


def frame_vals(cmd, vals):
    hx = 'A6 %02X %02X' % (cmd, 4 * len(vals))
    out = ['crcrest 1,0xffff', 'printh ' + hx, 'crcputh ' + hx]
    for v in vals:
        out += ['prints %s,4' % v, 'crcputs %s,4' % v]
    return out + ['prints crcval,2']


def page_frame(name):
    return frame_const(CMD_PAGE, [PID[name]])


def link_update():
    return ['if(lk>0)', '{', '  t_link.txt="LINK"', '  t_link.pco=%d' % C565['teal'], '}else', '{',
            '  t_link.txt="NO LINK"', '  t_link.pco=%d' % C565['dim'], '}']


def heartbeat(name):
    return ['if(lk>0)', '{', '  lk--', '}'] + frame_const(CMD_HB, [PID[name]])


# ============================================================================
# 页面构建
# ============================================================================
class Tpl:
    def __init__(self, fs):
        p0 = parse_page(fs['0.pa'])     # 26 main
        p7 = parse_page(fs['7.pa'])     # 26 start
        p1 = parse_page(fs['1.pa'])
        self.page_hdr = p0['hdr']
        self.page = p0['objs'][0]
        self.by_type = {}
        for pg in (p0, p7, p1, parse_page(fs['3.pa']), parse_page(fs['6.pa'])):
            for ob in pg['objs']:
                t = geta(ob, 'type')
                self.by_type.setdefault(t, ob)

    def new(self, t):
        ob = clone(self.by_type[t])
        clear_code(ob)
        return ob


T_PAGE, T_BTN, T_TXT, T_NUM, T_XF, T_TMR, T_VAR, T_BAR = 121, 98, 116, 54, 59, 51, 52, 106


def set_rect(ob, rect):
    x, y, w, h = rect
    for k, v in (('x', x), ('y', y), ('w', w), ('h', h), ('endx', x + w - 1), ('endy', y + h - 1)):
        seta(ob, k, v)


class PageBuilder:
    def __init__(self, tpl, name):
        self.tpl, self.name, self.objs = tpl, name, []
        pg = tpl.new(T_PAGE)
        seta(pg, 'objname', name)
        seta(pg, 'sta', 2)                       # 背景用图片
        seta(pg, 'pic', PIC[name])
        seta(pg, 'bco', C565['bg'])
        self.objs.append(pg)
        self.pic = PIC[name]
        self.pic_p = PIC.get(name + '_p', PIC[name])

    def add(self, t, name, rect=None, vscope=0):
        ob = self.tpl.new(t)
        seta(ob, 'id', len(self.objs))
        seta(ob, 'objname', name)
        seta(ob, 'vscope', vscope)
        if rect:
            set_rect(ob, rect)
        self.objs.append(ob)
        return ob

    def _crop(self, ob):
        seta(ob, 'sta', 0)                       # 切图：显示背景图对应区域
        seta(ob, 'picc', self.pic)
        seta(ob, 'style', 0)
        seta(ob, 'borderw', 0)

    def text(self, w, txt='', vscope=1):
        ob = self.add(T_TXT, w['name'], w['rect'], vscope)
        self._crop(ob)
        seta(ob, 'font', w.get('font', 1))
        seta(ob, 'pco', C565[w.get('pco', 'text')])
        seta(ob, 'bco', C565['field'])
        seta(ob, 'xcen', w.get('xcen', 0))
        seta(ob, 'ycen', 1)
        seta(ob, 'isbr', 0)
        seta(ob, 'txt', w.get('txt', txt))
        seta(ob, 'txt_maxl', w.get('maxl', 10))
        return ob

    def number(self, w, editable):
        t = T_XF if w['kind'] in ('xf', 'showxf') else T_NUM
        ob = self.add(t, w['name'], w['rect'], 1)
        self._crop(ob)
        seta(ob, 'font', w.get('font', 1))
        seta(ob, 'pco', C565[w.get('pco', 'text')])
        seta(ob, 'bco', C565['field'])
        seta(ob, 'xcen', w.get('xcen', 1))
        seta(ob, 'ycen', 1)
        seta(ob, 'isbr', 0)
        seta(ob, 'val', w.get('val', 0))
        seta(ob, 'key', 2 if editable else 0xff)  # 2 = 系统数字键盘 keybdB
        if t == T_XF:
            seta(ob, 'vvs0', 0)
            seta(ob, 'vvs1', w.get('vvs1', 1))
        else:
            seta(ob, 'lenth', 0)
        return ob

    def button(self, w, up_code, vscope=0):
        ob = self.add(T_BTN, w['name'], w['rect'], vscope)
        seta(ob, 'sta', 0)
        seta(ob, 'picc', self.pic)
        seta(ob, 'picc2', self.pic_p)
        seta(ob, 'style', 0)
        seta(ob, 'borderw', 0)
        seta(ob, 'font', w.get('font', 0))
        seta(ob, 'pco', C565['text'])
        seta(ob, 'pco2', C565['bg'])
        seta(ob, 'xcen', 1)
        seta(ob, 'ycen', 1)
        txt = w.get('txt', '') if w.get('label') is None else ''
        seta(ob, 'txt', txt)
        seta(ob, 'txt_maxl', max(8, len(txt.encode('gb2312'))))
        setcode(ob, 'codesup', up_code)
        return ob

    def timer(self, w, code, en=None):
        ob = self.add(T_TMR, w['name'])
        seta(ob, 'tim', w['tim'])
        seta(ob, 'en', w.get('en', 1) if en is None else en)
        setcode(ob, 'codestimer', code)
        return ob

    def var(self, w, vscope=0):
        ob = self.add(T_VAR, w['name'], None, vscope)
        seta(ob, 'sta', 0)                       # 0 = 数值变量
        seta(ob, 'val', w.get('val', 0))
        return ob

    def build(self):
        hdr = bytearray(self.tpl.page_hdr)
        nb = self.name.encode('latin1')
        hdr[0x18:0x28] = nb + b'\0' * (16 - len(nb))
        return pad_and_sign({'hdr': hdr, 'objs': self.objs}, self._dummy)

    def _dummy(self, k, oid):
        """补位用的空变量控件，不参与任何逻辑。"""
        ob = self.tpl.new(T_VAR)
        seta(ob, 'id', oid)
        seta(ob, 'objname', 'pad%d' % k)
        seta(ob, 'vscope', 0)
        seta(ob, 'sta', 0)
        seta(ob, 'val', 0)
        return ob


def W(page, name):
    return next(w for w in L.PAGES[page]['widgets'] if w['name'] == name)


def fields(page, kinds):
    return [w for w in L.PAGES[page]['widgets'] if w['kind'] in kinds]


def common_tail(pb, page, apply_cmd=None, apply_vals=None):
    pb.text(L.MSG)
    pb.button(L.B_READ, page_frame(page) + ['t_msg.txt="已请求回读"'])
    if apply_cmd is not None:
        pb.button(L.B_APPLY, frame_vals(apply_cmd, apply_vals) + ['t_msg.txt="已发送，等待主控回读"'])


def build_start(tpl):
    pb = PageBuilder(tpl, 'start')
    bar = pb.add(T_BAR, 'j0', W('start', 'j0')['rect'])
    seta(bar, 'sta', 0)
    seta(bar, 'bco', C565['line'])
    seta(bar, 'pco', C565['blue'])
    seta(bar, 'val', 0)
    # 先判断后累加：j0.val 只能 0~100，越界赋值会失败并卡在开机页
    pb.timer(W('start', 'tm0'), ['if(j0.val>=96)', '{', '  page cover', '}else', '{', '  j0.val+=4', '}'])
    return pb.build()


def build_main(tpl):
    pb = PageBuilder(tpl, 'main')
    setcode(pb.objs[0], 'codesload', page_frame('main') + link_update())
    for w in L.PAGES['main']['widgets']:
        k = w['kind']
        if k == 'txt':
            if w['name'] in ('t_link',):
                pb.text(dict(w, xcen=2))
            else:
                pb.text(w)
        elif k in ('shownum', 'showxf'):
            pb.number(w, editable=False)
        elif k == 'btn':
            if w.get('back'):
                pb.button(w, ['page cover'])     # 封面加载时自己发页面帧
            elif w['target']:
                pb.button(w, page_frame(w['target']) + ['page %s' % w['target']])
            else:
                pb.button(w, page_frame('main'))
    pb.timer(W('main', 'tm0'), link_update())
    pb.timer(W('main', 'tm1'), heartbeat('main'))
    return pb.build()


def cover_digits_code():
    """tm2：v_tot 变化时拆位，改各位切图 picc；同时更新进度条。
    每条语句只用一个运算符；前导 0 用暗色图 cdz，个位始终用亮色。"""
    n = L.COVER_DIGITS
    vmax = 10 ** n - 1
    z, d0 = PIC['cdz'], PIC['cd0']
    code = ['if(v_tot.val!=v_last.val)', '{',
            '  v_last.val=v_tot.val',
            '  v_r.val=v_tot.val',
            '  if(v_r.val<0)', '  {', '    v_r.val=0', '  }',
            '  if(v_r.val>%d)' % vmax, '  {', '    v_r.val=%d' % vmax, '  }',
            '  v_t.val=v_r.val*100',
            '  v_t.val=v_t.val/%d' % L.SHOT_TOTAL_TARGET,
            '  if(v_t.val>100)', '  {', '    v_t.val=100', '  }',
            '  j0.val=v_t.val',
            '  v_l.val=1']
    for i in range(n - 1):
        div = 10 ** (n - 1 - i)
        code += ['  v_d.val=v_r.val/%d' % div,
                 '  v_t.val=v_d.val*%d' % div,
                 '  v_r.val=v_r.val-v_t.val',
                 '  if(v_d.val==0)', '  {',
                 '    if(v_l.val==1)', '    {', '      t_d%d.picc=%d' % (i, z), '    }else', '    {',
                 '      t_d%d.picc=%d' % (i, d0), '    }',
                 '  }else', '  {',
                 '    v_l.val=0',
                 '    t_d%d.picc=v_d.val+%d' % (i, d0),
                 '  }']
    code += ['  t_d%d.picc=v_r.val+%d' % (n - 1, d0), '}']
    return code


def build_cover(tpl):
    pb = PageBuilder(tpl, 'cover')
    setcode(pb.objs[0], 'codesload', page_frame('cover') + link_update())
    n = L.COVER_DIGITS
    for w in L.PAGES['cover']['widgets']:
        k = w['kind']
        if k == 'txt':
            pb.text(dict(w, xcen=2))
        elif k == 'dig':
            ob = pb.text(dict(w, txt='', maxl=1), vscope=0)
            last = (w['name'] == 't_d%d' % (n - 1))
            seta(ob, 'picc', PIC['cd0'] if last else PIC['cdz'])
        elif k == 'bar':
            bar = pb.add(T_BAR, w['name'], w['rect'])
            seta(bar, 'sta', 0)
            seta(bar, 'bco', C565['groove'])
            seta(bar, 'pco', C565['blue'])
            seta(bar, 'val', 0)
        elif k == 'btn':
            pb.button(w, page_frame('main') + ['page main'])
        elif k == 'var':
            # v_tot 全局，主控写 cover.v_tot.val；v_last 初值取不可能的次数，进页必刷新
            val = 10000000 if w['name'] == 'v_last' else w.get('val', 0)
            pb.var(dict(w, val=val), vscope=1 if w['name'] == 'v_tot' else 0)
    pb.timer(W('cover', 'tm0'), link_update())
    pb.timer(W('cover', 'tm1'), heartbeat('cover'))
    pb.timer(W('cover', 'tm2'), cover_digits_code())
    return pb.build()


def build_param_page(tpl, page, cmd, order):
    pb = PageBuilder(tpl, page)
    pb.button(L.BACK, ['page main'])
    for w in fields(page, ('xf', 'num')):
        pb.number(w, editable=True)
    common_tail(pb, page, cmd, ['%s.val' % n for n in order])
    return pb.build()


def shot_apply_order():
    """0x10 载荷顺序：Yaw1~4、变力1~4、Yaw ALL、变力 ALL。"""
    rows = [L.shot_names(i) for i in range(5)]
    return ([r['y'] + '.val' for r in rows[:4]] + [r['t'] + '.val' for r in rows[:4]]
            + [rows[4]['y'] + '.val', rows[4]['t'] + '.val'])


def build_shot(tpl):
    pb = PageBuilder(tpl, 'shot')
    pb.button(L.BACK, ['page main'])
    dirty = 't_msg.txt="改动未应用"'
    for i in range(5):
        n = L.shot_names(i)
        pb.button(W('shot', n['ym']), ['%s.val-=va_ys.val' % n['y'], dirty])
        pb.number(W('shot', n['y']), editable=True)
        pb.button(W('shot', n['yp']), ['%s.val+=va_ys.val' % n['y'], dirty])
        pb.button(W('shot', n['tm']), ['%s.val-=va_ts.val' % n['t'], dirty])
        pb.number(W('shot', n['t']), editable=True)
        pb.button(W('shot', n['tp']), ['%s.val+=va_ts.val' % n['t'], dirty])
    pb.number(W('shot', 'x_yr'), editable=False)
    pb.number(W('shot', 'n_tr'), editable=False)
    pb.text(W('shot', 't_msg'))
    pb.button(W('shot', 'b_step'), [
        'if(va_ys.val==%d)' % L.YAW_STEP_FINE, '{',
        '  va_ys.val=%d' % L.YAW_STEP_COARSE, '  va_ts.val=%d' % L.TEN_STEP_COARSE, '  b_step.txt="步长 粗"',
        '}else', '{',
        '  va_ys.val=%d' % L.YAW_STEP_FINE, '  va_ts.val=%d' % L.TEN_STEP_FINE, '  b_step.txt="步长 细"',
        '}'], vscope=1)
    pb.var(W('shot', 'va_ys'), vscope=1)
    pb.var(W('shot', 'va_ts'), vscope=1)
    pb.button(W('shot', 'b_teach'), [
        'if(va_cf.val==0)', '{', '  va_cf.val=1', '  t_msg.txt="再按确认"', '}else', '{',
        '  va_cf.val=0'] + ['  ' + s for s in frame_const(CMD_ACT, [ACT_TEACH_ALL, 0, 0, 0])] + [
        '  t_msg.txt="已发送记位"', '}'])
    pb.var(W('shot', 'va_cf'))
    pb.button(W('shot', 'b_read'), ['va_cf.val=0'] + page_frame('shot') + ['t_msg.txt="已请求回读"'])
    pb.button(W('shot', 'b_apply'), ['va_cf.val=0'] + frame_vals(CMD_SHOT, shot_apply_order())
              + ['t_msg.txt="已发送"'])
    return pb.build()


def force_btn_text():
    """按 va_mode/va_fb 刷新两个选择按钮的文字。"""
    return ['if(va_mode.val==0)', '{', '  b_mode.txt="位置"', '}else', '{', '  b_mode.txt="力闭环"', '}',
            'if(va_fb.val==0)', '{', '  b_fb.txt="均值"', '}else if(va_fb.val==1)', '{', '  b_fb.txt="测力1"',
            '}else', '{', '  b_fb.txt="测力2"', '}']


def build_force(tpl):
    pb = PageBuilder(tpl, 'force')
    pb.button(L.BACK, ['page main'])
    pb.text(dict(W('force', 't_link'), xcen=2))
    for n in ('x_c1', 'x_c2', 'x_avg'):
        pb.number(W('force', n), editable=False)
    pb.text(W('force', 't_lcs'))
    pb.button(W('force', 'b_mode'), ['if(va_mode.val==0)', '{', '  va_mode.val=1', '}else', '{',
                                    '  va_mode.val=0', '}'] + force_btn_text(), vscope=1)
    pb.button(W('force', 'b_fb'), ['va_fb.val++', 'if(va_fb.val>2)', '{', '  va_fb.val=0', '}']
              + force_btn_text(), vscope=1)
    pb.number(W('force', 'x_tol'), editable=True)
    pb.var(W('force', 'va_mode'), vscope=1)
    pb.var(W('force', 'va_fb'), vscope=1)
    pb.button(W('force', 'b_tare'), frame_const(CMD_ACT, [ACT_TARE, 0, 0, 0]) + ['t_msg.txt="已发送去皮请求"'])
    common_tail(pb, 'force', CMD_FORCE, ['va_mode.val', 'va_fb.val', 'x_tol.val'])
    # 按钮文字由变量刷新，主控只需写 va_mode/va_fb
    pb.timer(W('force', 'tm0'), link_update() + force_btn_text())
    pb.timer(W('force', 'tm1'), heartbeat('force'))
    return pb.build()


def build_sys(tpl):
    pb = PageBuilder(tpl, 'sys')
    pb.button(L.BACK, ['page main'])
    for n in ('t_fw', 't_load', 't_save'):
        pb.text(W('sys', n))
    for n in ('n_pv', 'n_sc'):
        pb.number(dict(W('sys', n), xcen=0), editable=False)
    pb.button(W('sys', 'b_save'), [
        'if(va_cf.val==0)', '{', '  va_cf.val=1', '  t_msg.txt="再按一次确认保存"', '  tm0.en=1', '}else', '{',
        '  va_cf.val=0', '  tm0.en=0'] + ['  ' + s for s in frame_const(CMD_ACT, [ACT_SAVE, 0, 0, 0])] + [
        '  t_msg.txt="已发送保存请求"', '}'])
    pb.var(W('sys', 'va_cf'))
    pb.text(L.MSG)
    pb.button(L.B_READ, page_frame('sys') + ['t_msg.txt="已请求回读"'])
    pb.timer(W('sys', 'tm0'), ['va_cf.val=0', 't_msg.txt=""', 'tm0.en=0'])
    return pb.build()


def restyle_keyboard(d):
    """只改 26 系统键盘的配色，逻辑与长度不变。"""
    pg = parse_page(d)
    for ob in pg['objs']:
        t, nm = geta(ob, 'type'), _attr(ob, 'objname')[2].rstrip(b'\0').decode()
        if t == T_TXT and nm == 't0':                      # 面板
            seta(ob, 'bco', C565['panel'])
            seta(ob, 'borderc', C565['navy'])
        elif t == T_TXT and nm == 'show':                  # 输入回显
            seta(ob, 'bco', C565['field'])
            seta(ob, 'pco', C565['text'])
            seta(ob, 'borderc', C565['blue'])
        elif t == T_TXT and nm == 't2':                    # 分隔线
            seta(ob, 'bco', C565['blue'])
        elif t == T_BTN:
            seta(ob, 'bco', C565['panel2'])
            seta(ob, 'borderc', C565['line'])
            seta(ob, 'pco', C565['text'])
            seta(ob, 'bco2', C565['red'] if nm == 'b251' else C565['navy'])
            seta(ob, 'pco2', C565['text'])
            if nm == 'b210':                               # OK 键
                seta(ob, 'bco', C565['navy'])
    b = bytearray(ser_page(pg))
    assert len(b) == len(d)
    # 同长度差分校验：原页校验 ^ 改动部分的 CRC 贡献
    diff = bytes(x ^ y for x, y in zip(b[4:], d[4:]))
    struct.pack_into('<I', b, 0, struct.unpack_from('<I', d, 0)[0] ^ mulmod(crc_byte_words(diff), X320))
    return bytes(b)


PROGRAM_S = '\r\n'.join([
    '//RP27 镖架串口屏：上电执行一次。全局变量声明须在指令之前',
    'int sys0=0,sys1=0,sys2=0     //系统键盘使用',
    'int lk=0                     //通信计数，主控每次推送写 lk=3',
    'baud=115200',
    'dim=100',
    'recmod=0',
    'bkcmd=0                      //关闭指令执行应答',
    'page 0',
    '',
]).encode('gb2312')


def build_main_hmi(m26, n_pic, fonts, pages):
    hdr = bytearray(m26[:0x60])
    ents = []
    for i in range(n_pic):
        ents.append(b'i'.ljust(8, b'\0') + ('%d.i' % i).encode().ljust(8, b'\0'))
    old = {m26[o + 8:o + 16].rstrip(b'\0').decode(): m26[o:o + 16] for o in range(0x60, len(m26), 16)}
    for f in fonts:
        ents.append(old[f])
    for i in range(len(pages)):
        ents.append(b'pa'.ljust(8, b'\0') + ('%d.pa' % i).encode().ljust(8, b'\0'))
    struct.pack_into('<I', hdr, 28, len(ents))
    b = bytearray(hdr + b''.join(ents))
    struct.pack_into('<I', b, 0, main_checksum(b))
    return bytes(b)


def main():
    src = sys.argv[1] if len(sys.argv) > 1 else SRC26
    out = sys.argv[2] if len(sys.argv) > 2 else OUT
    fs, _ = read_hmi(src)
    tpl = Tpl(fs)
    m26 = fs['main.HMI']
    # 26 的字库按 main.HMI 中顺序即字库 ID
    fonts = [m26[o + 8:o + 16].rstrip(b'\0').decode() for o in range(0x60, len(m26), 16)
             if m26[o:o + 2] == b'zi']

    files = []
    pics = []
    for i, n in enumerate(PIC_ORDER):
        path = os.path.join(IMG_DIR, '%02d_%s.png' % (i, n))
        im = Image.open(path).convert('RGB')
        assert im.size == (L.W, L.H), path
        buf = io.BytesIO()
        im.save(buf, 'PNG', optimize=True)
        pics.append(('%d.i' % i, encode_i(im)))
        pics.append(('%d.is' % i, encode_is(buf.getvalue(), *im.size)))

    pages = [None] * len(L.PAGE_ORDER)
    pages[PID['start']] = build_start(tpl)
    pages[PID['main']] = build_main(tpl)
    pages[PID['shot']] = build_shot(tpl)
    pages[PID['mech']] = build_param_page(tpl, 'mech', CMD_MECH, [n for n, _, _ in L.MECH_FIELDS])
    pages[PID['feed']] = build_param_page(tpl, 'feed', CMD_FEED,
                                          sum([['n_s%da' % i, 'n_s%db' % i] for i in range(1, 5)], []))
    pages[PID['force']] = build_force(tpl)
    pages[PID['keybdB']] = restyle_keyboard(fs['6.pa'])
    pages[PID['sys']] = build_sys(tpl)
    pages[PID['cover']] = build_cover(tpl)

    main_hmi = build_main_hmi(m26, len(PIC_ORDER), fonts, pages)
    files.append(('main.HMI', main_hmi))
    files.append(('Program.s', PROGRAM_S))
    files += [(f, fs[f]) for f in fonts]
    files += pics
    files += [('%d.pa' % i, p) for i, p in enumerate(pages)]
    write_hmi(out, files)
    print('写出', out, os.path.getsize(out), 'B')
    for i, p in enumerate(pages):
        print('  %d.pa %-7s %6d B  %2d 个控件' % (i, L.PAGE_ORDER[i], len(p), struct.unpack_from('<I', p, 12)[0]))


if __name__ == '__main__':
    main()
