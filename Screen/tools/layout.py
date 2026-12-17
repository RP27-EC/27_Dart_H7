# -*- coding: utf-8 -*-
"""RP27 镖架串口屏版面定义：背景渲染(render_bg.py)和页面生成(build_hmi.py)共用。

坐标单位像素，屏幕 480x272(TJC4827T143_011)。
控件 kind：
  btn   按钮(切图，背景图里画好样式，按下用 *_p 图)
  num   数字(整数，绑定系统键盘)
  xf    虚拟浮点数(vvs1 小数位，.val=显示值*10^vvs1，绑定系统键盘)
  txt   文本(主控写入或页面脚本写入)
  shownum / showxf  只显示的数字/浮点(不绑定键盘)
  var   变量控件
  tmr   定时器
  bar   进度条
字库 ID(沿用 26 工程，字形由 make_font.py 换成宋体)：0=24px 宋体 GB2312 全字库，1=24px ASCII，
  2=16px 子集(勿用)，3=16px ASCII，4=12px ASCII。
"""

W, H = 480, 272

# ---- 配色(RGB) -------------------------------------------------------------
# V3 起按 RobotPilots 视觉规范(VI)：深色底 + 标准色蓝，辅助色只作点缀。
#   标准色 #5678EF(R86 G120 B239)；辅助色 紫 #75287B、深蓝、青 #6EDEC9。
#   深蓝：VI 页面文字写 #5678EF(与标准色重复，疑为笔误)，色块实取约 #202A89，
#   这里按色块取值，待宣传组确认。
#   红色只用于故障/删除等功能提示，不属于 VI 配色。
C = {
    # VI 色(不要改值)
    'blue':      (86, 120, 239),    # 标准色 #5678EF
    'navy':      (32, 42, 137),     # 辅助深蓝(色块取值)
    'purple':    (117, 40, 123),    # 辅助紫 #75287B
    'teal':      (110, 222, 201),    # 辅助青 #6EDEC9，用作 LINK/正常
    # 中性色：VI 页面底色 #191919
    'bg':        (25, 25, 25),
    'bg2':       (31, 31, 35),
    'panel':     (34, 35, 42),
    'panel2':    (44, 46, 58),
    'line':      (56, 62, 88),
    'field':     (12, 12, 16),      # 输入框底，最深便于读数
    'red':       (255, 96, 110),    # 仅功能提示
    'amber':     (255, 190, 80),    # 仅功能提示：提醒
    'text':      (240, 242, 248),
    'muted':     (170, 176, 192),
    'dim':       (150, 156, 174),
    # 渲染专用
    'top1':      (86, 120, 239),    # 顶栏横向渐变左=标准色
    'top2':      (28, 43, 138),     # 顶栏横向渐变右=深蓝
    'top_sub':   (222, 230, 252),   # 顶栏上的中文副标题
    'btn':       (56, 74, 160),     # 普通按钮底，和近黑背景拉开
    'btn_line':  (96, 116, 206),   # 普通按钮描边
    'hex':       (32, 32, 38),      # 背景六边形网格
    'hex_start': (36, 36, 44),      # 开机页网格
    'press':     (110, 140, 246),   # 普通按钮按下
    'prim':      (86, 120, 239),    # 主按钮=标准色
    'prim_p':    (154, 174, 245),   # 主按钮按下=标准色 60% 色阶
    'all_bg':    (36, 44, 92),      # 整体偏置行底=暗蓝
    'groove':    (40, 40, 48),      # 进度条底槽
    'sig':       (90, 96, 110),     # 角落署名
    'start1':    (30, 30, 34),      # 开机页渐变上
    'start2':    (18, 18, 20),      # 开机页渐变下
}


def rgb565(c):
    r, g, b = c
    return ((r >> 3) << 11) | ((g >> 2) << 5) | (b >> 3)


C565 = {k: rgb565(v) for k, v in C.items()}

# ---- 页面 -------------------------------------------------------------------
# 页面 ID 顺序即文件顺序；keybdB 沿用 26 工程系统键盘页
PAGE_ORDER = ['start', 'main', 'shot', 'diag', 'rec', 'chk', 'keybdB', 'sys', 'cover',
              'help1', 'help2', 'help3', 'help4', 'help5', 'help6', 'help7', 'help8',
              'help9', 'help10', 'help11', 'help12']
PID = {n: i for i, n in enumerate(PAGE_ORDER)}

TITLE = {
    'main':  '镖架总览',
    'shot':  '偏置',
    'diag':  '故障',
    'rec':   '最近记录',
    'chk':   '赛前检查',
    'sys':   '系统',
    'help1': '使用说明 · 目录',
    'help2': '遥控器 2/12',
    'help3': '打一发 3/12',
    'help4': '停、卸力 4/12',
    'help5': '调准和看屏 5/12',
    'help6': '没收机就断电 6/12',
    'help7': '扣着断电 7/12',
    'help8': '遥控断、屏断 8/12',
    'help9': '拨了没反应 9/12',
    'help10': '电机故障 10/12',
    'help11': '镖没出去 11/12',
    'help12': '安全和规则 12/12',
}

# 输入框统一高度
FH = 28


def field(kind, name, x, y, w, **kw):
    d = dict(kind=kind, name=name, rect=(x, y, w, FH), font=1)
    d.update(kw)
    return d


def wd(kind, name, rect, **kw):
    d = dict(kind=kind, name=name, rect=rect)
    d.update(kw)
    return d


BACK = wd('btn', 'b_back', (0, 0, 46, 34), label='', back=True)
MSG = wd('txt', 't_msg', (8, 232, 250, 30), font=0, pco='muted', txt='', maxl=40)


PAGES = {}

# start：开机页
PAGES['start'] = dict(widgets=[
    wd('bar', 'j0', (204, 214, 248, 6)),
    wd('tmr', 'tm0', None, tim=50),   # TJC 定时器最小 50 ms
])

# cover：封面(开机页之后进入)。标语“7 分钟的飞驰，源于 xxxx / 7000 次的测试”
# 屏字库最大 24px，大号次数用切图：每位一个文本控件(sta=切图)，
# 页面脚本按 v_tot 拆位后改各位的 picc，指向 cd0~cd9(亮)/cdz(前导 0，暗)。
SHOT_TOTAL_TARGET = 7000                     # 标语中的目标次数，只画在背景
COVER_DIGITS = 4                             # 显示位数，超过 9999 显示 9999
COVER_DIG_W, COVER_DIG_H = 34, 50            # 每位切图框
COVER_DIG_X, COVER_DIG_Y = 70, 126           # 第 1 位左上角
COVER_DIG_RECTS = [(COVER_DIG_X + i * COVER_DIG_W, COVER_DIG_Y, COVER_DIG_W, COVER_DIG_H)
                   for i in range(COVER_DIGITS)]
PAGES['cover'] = dict(widgets=[
    wd('txt', 't_link', (378, 250, 94, 18), font=3, pco='dim', txt='NO LINK', maxl=10, xcen=2),
] + [wd('dig', 't_d%d' % i, r) for i, r in enumerate(COVER_DIG_RECTS)] + [
    wd('bar', 'j0', (66, 188, 348, 5)),      # 进度 = 次数 / 7000
    wd('btn', 'b_enter', (140, 212, 200, 46), label=None, font=0, txt='进入控制台', maxl=16, primary=True),
    wd('var', 'v_tot', None, val=0),         # 主控写入的累计次数(全局)
    wd('var', 'v_last', None, val=0),        # 上次已显示的值
    wd('var', 'v_r', None, val=0),           # 拆位余数
    wd('var', 'v_d', None, val=0),           # 当前位
    wd('var', 'v_t', None, val=0),           # 中间量
    wd('var', 'v_l', None, val=0),           # 1 = 仍在前导 0
    wd('tmr', 'tm0', None, tim=500),         # LINK 显示
    wd('tmr', 'tm1', None, tim=1000),        # 心跳
    wd('tmr', 'tm2', None, tim=200),         # 次数刷新
    wd('var', 'va_cf', None, val=0),         # 1 = 已按一次，等再按
    wd('tmr', 'tm3', None, tim=3000, en=0),  # 3 s 内没再按则取消
])

# main：总览(比赛首页)。导航一排六个
LINK = wd('txt', 't_link', (378, 7, 94, 20), font=3, pco='dim', txt='NO LINK', maxl=10, xcen=2)
NAV = [('b_shot', '偏置', 'shot'), ('b_chk', '检查', 'chk'), ('b_diag', '故障', 'diag'),
       ('b_rec', '记录', 'rec'), ('b_sys', '系统', 'sys'), ('b_help', '说明', 'help1')]
_nav = [wd('btn', n, (8 + i * 78, 216, 74, 50), label=lab, target=tgt, icon=tgt,
           primary=(tgt == 'shot')) for i, (n, lab, tgt) in enumerate(NAV)]
PAGES['main'] = dict(widgets=[
    BACK,                                    # 返回封面
    LINK,
    wd('txt', 't_run', (296, 5, 72, 24), font=0, pco='text', txt='--', maxl=8, xcen=1),  # 运行档位
    wd('txt', 't_state', (16, 66, 276, 32), font=0, pco='text', txt='--', maxl=24),
    wd('txt', 't_shot', (314, 66, 152, 32), font=0, pco='blue', txt='--', maxl=16),
    wd('showxf', 'x_ty', (86, 112, 62, 22), font=3, pco='text', vvs1=2),   # 下一发 Yaw 目标
    wd('showxf', 'x_tt', (222, 112, 68, 22), font=3, pco='text', vvs1=2),  # 下一发变力目标
    wd('showxf', 'x_f1', (364, 112, 48, 22), font=3, pco='text', vvs1=1),
    wd('showxf', 'x_f2', (416, 112, 52, 22), font=3, pco='text', vvs1=1),
    wd('txt', 't_fault', (56, 146, 408, 30), font=0, pco='dim', txt='--', maxl=40),
    wd('txt', 't_deny', (56, 182, 408, 28), font=0, pco='muted', txt='--', maxl=40),
] + _nav + [
    wd('tmr', 'tm0', None, tim=500),
    wd('tmr', 'tm1', None, tim=1000),
])

# shot：变力 / Yaw 调参(主力页)。第 1~4 发 + ALL 整体偏置，最终值 = 单发 + ALL
SHOT_ROWS = ['1', '2', '3', '4', 'ALL']


def shot_row(i):
    """第 i 行(0~3 单发，4=整体偏置)的 (y, 高)。整体偏置最常改，放最上面且最高。"""
    return (58, 38) if i == 4 else (103 + i * 30, 27)


# 微调步长：Yaw 和变力共用，单位 0.01 mm。NOTE: 初值，按实测手感改
STEP_FINE, STEP_COARSE = 10, 100             # 0.10 mm / 1.00 mm
STEP_TXT = {STEP_FINE: '0.1', STEP_COARSE: '1.0'}


def shot_names(i):
    """第 i 行(0~4)的控件名：Yaw 输入、变力输入、四个微调按钮。"""
    k = 'a' if i == 4 else str(i + 1)
    return dict(y='x_y' + k, t='x_t' + k, ym='b_ym' + k, yp='b_yp' + k, tm='b_tm' + k, tp='b_tp' + k)


_shot = [BACK]
for i in range(5):
    y, SHOT_H = shot_row(i)
    n = shot_names(i)
    _shot += [
        wd('btn', n['ym'], (56, y, 32, SHOT_H), label='−', small=True),
        wd('xf', n['y'], (90, y, 132, SHOT_H), font=1, vvs1=2),
        wd('btn', n['yp'], (224, y, 32, SHOT_H), label='+', small=True),
        wd('btn', n['tm'], (264, y, 32, SHOT_H), label='−', small=True),
        wd('xf', n['t'], (298, y, 140, SHOT_H), font=1, vvs1=2),
        wd('btn', n['tp'], (440, y, 32, SHOT_H), label='+', small=True),
    ]
PAGES['shot'] = dict(widgets=_shot + [
    # 顶栏右侧实测值(主控推送)
    wd('showxf', 'x_yr', (222, 8, 70, 20), font=3, pco='text', vvs1=2, xcen=2),
    wd('showxf', 'x_tr', (368, 8, 70, 20), font=3, pco='text', vvs1=2, xcen=2),
    wd('txt', 't_msg', (2, 232, 146, 30), font=0, pco='muted', txt='', maxl=24),
    # 记位：把当前位置记为四发基准并请求保存(二次确认)。NOTE: 本页控件已到
    # PAGE_D 上限 42 个，不再加定时器；按另一个记位/撤销/应用即取消待确认
    wd('btn', 'b_teach_y', (150, 228, 58, 38), label='记Yaw'),
    wd('btn', 'b_teach_t', (211, 228, 60, 38), label='记变力'),
    wd('btn', 'b_step', (274, 228, 52, 38), label=None, font=1, txt=STEP_TXT[STEP_FINE]),
    wd('var', 'va_st', None, val=STEP_FINE),
    wd('var', 'va_cf', None, val=0),         # 待确认：0 无，1 Yaw，2 变力
    wd('btn', 'b_read', (329, 228, 46, 38), label='撤销'),
    wd('btn', 'b_apply', (378, 228, 96, 38), label='应用保存', primary=True),
])

# diag：当前故障，每页 3 条，每条两行(名称 + 怎么查)
DIAG_N, DIAG_Y0, DIAG_DY = 3, 40, 62
_pg = [wd('btn', 'b_prev', (286, 232, 90, 34), label='上页'), wd('btn', 'b_next', (382, 232, 90, 34), label='下页')]
_diag = [BACK, LINK]
for i in range(DIAG_N):
    y = DIAG_Y0 + i * DIAG_DY
    _diag += [wd('txt', 't_n%d' % i, (22, y + 2, 444, 27), font=0, pco='red', txt='', maxl=40),
              wd('txt', 't_h%d' % i, (22, y + 30, 444, 27), font=0, pco='muted', txt='', maxl=40)]
_tmr = [wd('tmr', 'tm0', None, tim=500), wd('tmr', 'tm1', None, tim=1000)]
PAGES['diag'] = dict(widgets=_diag + [
    wd('txt', 't_sum', (8, 236, 270, 28), font=0, pco='muted', txt='', maxl=24)] + _pg + _tmr)

# rec：最近记录，新的在上
REC_N, REC_Y0, REC_DY = 7, 40, 27
PAGES['rec'] = dict(widgets=[BACK, LINK] + [
    wd('txt', 't_l%d' % i, (12, REC_Y0 + i * REC_DY, 456, 26), font=0, pco='text', txt='', maxl=44)
    for i in range(REC_N)] + [
    wd('txt', 't_sum', (8, 236, 270, 28), font=0, pco='muted', txt='', maxl=24)] + _pg + _tmr)

# chk：赛前检查，左列设备在线，右列机构状态
CHK_Y0, CHK_DY = 62, 28
CHK_A = ['遥控', '上膛左电机', '上膛右电机', '变力电机', 'Yaw 电机', '测力', '裁判']
CHK_B = ['上膛零点', '变力零点', 'Yaw 零点', '撒放器', '储能', '变力位置 mm', 'Yaw 位置 mm']
PAGES['chk'] = dict(widgets=[BACK, LINK] + [
    wd('txt', 'a%d' % i, (128, CHK_Y0 + i * CHK_DY, 98, 26), font=0, pco='dim', txt='--', maxl=10)
    for i in range(7)] + [
    wd('txt', 'b%d' % i, (368, CHK_Y0 + i * CHK_DY, 100, 26), font=0, pco='dim', txt='--', maxl=10)
    for i in range(5)] + [
    wd('showxf', 'x_tr', (368, CHK_Y0 + 5 * CHK_DY, 100, 26), font=1, pco='text', vvs1=2, xcen=0),
    wd('showxf', 'x_yr', (368, CHK_Y0 + 6 * CHK_DY, 100, 26), font=1, pco='text', vvs1=2, xcen=0),
] + _tmr)

# sys：版本、参数保存
SYS_ROWS = [80, 107, 134, 162, 190]   # 各行中心 y
PAGES['sys'] = dict(widgets=[
    BACK,
    wd('txt', 't_fw', (100, SYS_ROWS[0] - 11, 140, 22), font=3, pco='text', txt='--', maxl=16),
    wd('shownum', 'n_pv', (100, SYS_ROWS[1] - 11, 80, 22), font=3, pco='text', val=0),
    wd('txt', 't_load', (100, SYS_ROWS[2] - 13, 140, 26), font=0, pco='text', txt='--', maxl=12),
    wd('txt', 't_save', (100, SYS_ROWS[3] - 13, 140, 26), font=0, pco='text', txt='--', maxl=12),
    wd('shownum', 'n_sc', (100, SYS_ROWS[4] - 11, 80, 22), font=3, pco='text', val=0),
    wd('btn', 'b_save', (256, 60, 216, 56), label='保存到 Flash', primary=True),
    wd('var', 'va_cf', None, val=0),
    MSG,
    wd('tmr', 'tm0', None, tim=3000, en=0),
    wd('tmr', 'tm1', None, tim=1000),
])

# help1~help12：使用说明，内容全画在背景里。help1 为目录，点条目直达；
# 主控只认识 0~12 页，help5 起进页时按 help1 上报(见 build_hmi.build_help)
HELP = ['help%d' % i for i in range(1, 13)]
HELP_TOC = [  # (列, 行, 目标页, 文字)；左列平时用，右列应急
    (0, 0, 'help2', '遥控器怎么拨'), (0, 1, 'help3', '打一发'), (0, 2, 'help4', '停下、卸力、收机'),
    (0, 3, 'help5', '调准和看屏'), (0, 4, 'help12', '安全和规则'),
    (1, 0, 'help6', '没收机就断电了'), (1, 1, 'help7', '扣着时断电、死机'), (1, 2, 'help8', '遥控断、屏断'),
    (1, 3, 'help9', '拨了没反应'), (1, 4, 'help10', '电机掉线、卡住'), (1, 5, 'help11', '镖没出去'),
]
for i, p in enumerate(HELP):
    _w = [BACK]
    if i == 0:
        for k, (col, row, to, lab) in enumerate(HELP_TOC):
            _w.append(wd('btn', 'b_t%d' % k, (8 + col * 236, 62 + row * 34, 228, 30), label=lab, to=to))
    else:
        _w.append(wd('btn', 'b_toc', (262, 2, 62, 30), label='目录', to='help1'))
        _w.append(wd('btn', 'b_prev', (330, 2, 70, 30), label='上一页', to=HELP[i - 1]))
    if 0 < i < len(HELP) - 1:
        _w.append(wd('btn', 'b_next', (406, 2, 70, 30), label='下一页', to=HELP[i + 1]))
    PAGES[p] = dict(widgets=_w)
