#!/usr/bin/env python3
"""
読み取りの仕組みを説明する画像を作る（ブログ・GitHub 用）

使い方:
    cd G:\\TesterHUD\\tools
    python explain_images.py 画像.bmp [画像2.bmp ...]   # 1枚ごとに「判定の全体」画像
    python explain_images.py --pipeline 画像.bmp        # 処理の流れ（4コマ）
    python explain_images.py --segments 画像.bmp        # 7セグ判定の拡大図
    出力先: ..\\docs\\images\\

判定ロジックは decode7seg.py をそのまま使う（同じフォルダに置くこと）。
必要: numpy, Pillow、日本語フォント（Windows はメイリオ / 游ゴシックを自動で探す）
"""
import argparse
import pathlib
import sys

import numpy as np
from PIL import Image, ImageDraw, ImageFont

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import decode7seg as d  # noqa: E402

FONT_CANDIDATES = [
    ("/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc", 0),
    ("C:/Windows/Fonts/meiryob.ttc", 0),
    ("C:/Windows/Fonts/YuGothB.ttc", 0),
    ("C:/Windows/Fonts/meiryo.ttc", 0),
    ("C:/Windows/Fonts/msgothic.ttc", 0),
]


def font(size):
    for path, idx in FONT_CANDIDATES:
        try:
            return ImageFont.truetype(path, size, index=idx)
        except OSError:
            continue
    return ImageFont.load_default()


S = 2  # 描画倍率
COL = {
    "on": (255, 60, 60),
    "off": (150, 150, 150),
    "hole": (80, 160, 255),
    "cell": (255, 255, 255),
    "band": (0, 230, 230),
    "dp": (60, 220, 90),
    "sign": (255, 80, 220),
    "dc": (255, 220, 0),
    "ac": (255, 150, 30),
    "m": (120, 200, 255),
}
SEG_NAMES = "abcefg"


def analyze(path):
    img = Image.open(path)
    r = d.decode_image(img)
    work = r["img"].convert("L")
    g = np.asarray(work).astype(np.float32)
    D = d.darkness(g)
    M = D > d.MASK_T
    I = d.Integral(M)
    x0, yt, H = r["geom"]
    segv = []
    for k in range(4):
        cx = x0 + k * d.KP * H
        segv.append({s: I.mean(*d.seg_rect(cx, yt, H, rr)) for s, rr in d.SEG.items()})
    return dict(r=r, work=work, D=D, M=M, segv=segv, x0=x0, yt=yt, H=H, yb=yt + H)


def sc(box):
    return [v * S for v in box]


def overlay(draw, a, labels=True, f=None):
    """判定位置を描く（座標は S 倍）"""
    r, x0, yt, H = a["r"], a["x0"], a["yt"], a["H"]
    P, wc = d.KP * H, d.KW * H
    f = f or font(14)
    # 液晶下端の帯（桁下端の基準）
    draw.line([(0, a["yb"] * S), (480 * S, a["yb"] * S)], fill=COL["band"], width=3)
    if labels:
        draw.text((6, a["yb"] * S + 4), "桁の下端（桁の枠と一緒に探した位置）", font=f, fill=COL["band"])
    for k in range(4):
        cx = x0 + k * P
        sh_top = -d.SLANT * (0 - 0.5) * H
        sh_bot = -d.SLANT * (1 - 0.5) * H
        poly = [(cx + sh_top, yt), (cx + wc + sh_top, yt), (cx + wc + sh_bot, yt + H), (cx + sh_bot, yt + H)]
        draw.polygon([(px * S, py * S) for px, py in poly], outline=COL["cell"], width=1)
        if labels:
            draw.text(((cx + sh_top) * S, yt * S - 22), f"{k + 1}桁目", font=f, fill=COL["cell"])
        for s, rr in d.SEG.items():
            box = sc(d.seg_rect(cx, yt, H, rr))
            v = a["segv"][k][s]
            if v >= d.TH["on"]:
                draw.rectangle(box, fill=COL["on"] + (110,), outline=COL["on"], width=2)
            else:
                draw.rectangle(box, outline=COL["off"], width=1)
            if labels:
                draw.text((box[0] + 2, box[1] - 1), s, font=font(11), fill=(255, 255, 255))
        for rr in d.HOLES:
            draw.rectangle(sc(d.seg_rect(cx, yt, H, rr)), outline=COL["hole"], width=1)
    # 小数点
    hw, v0, v1 = d.DP_RECT
    dps = r["feat"]["dp"]
    best = int(np.argmax(dps)) if r["status"] == "OK" and "." in r["text"] else -1
    for k in range(3):
        xc = x0 + k * P + wc + (P - wc) / 2 - 0.03 * H
        box = sc((xc - hw * H, yt + v0 * H, xc + hw * H, yt + v1 * H))
        if k == best:
            draw.rectangle(box, fill=COL["dp"] + (130,), outline=COL["dp"], width=3)
            if labels:
                draw.text((box[0] - 10, box[3] + 2), "小数点", font=f, fill=COL["dp"])
        else:
            draw.rectangle(box, outline=COL["dp"], width=1)

    fl = font(13)

    def ind(name, rect, on, text, slot=None):
        u0, u1, vv0, vv1 = rect
        box = sc((x0 + u0 * H, yt + vv0 * H, x0 + u1 * H, yt + vv1 * H))
        if on:
            draw.rectangle(box, fill=COL[name] + (90,), outline=COL[name], width=3)
        else:
            draw.rectangle(box, outline=COL[name], width=1)
        if not labels:
            return
        if slot is None:   # 枠の上に表示
            draw.text((box[0], box[1] - 18), text, font=fl, fill=COL[name])
            return
        # 液晶の上（暗い部分）に名前を並べ、引き出し線で枠とつなぐ
        lx, ly = 6, yt * S - 110 + slot * 24
        tw = draw.textlength(text, font=fl)
        draw.rectangle((lx - 3, ly - 1, lx + tw + 3, ly + 18), fill=(0, 0, 0, 170))
        draw.text((lx, ly), text, font=fl, fill=COL[name])
        draw.line([(lx + tw + 4, ly + 9), (box[0] + 4, (box[1] + box[3]) / 2)], fill=COL[name], width=2)

    feat = r["feat"]
    ind("dc", d.IND["dc"], feat["dc"] >= d.TH["dc"], "DC記号", 0)
    ind("ac", d.AC_RECT, "AC" in r["text"], "AC記号", 1)
    ind("sign", d.IND["sign"], feat["sign"] >= d.TH["sign"], "マイナス", 2)
    ind("m", d.M_RECT, "mV" in r["text"], "mVのm")


def legend(draw, y, f):
    items = [
        ("on", "点灯と判定したセグメント（暗い画素が50%以上）"),
        ("off", "消灯と判定したセグメント"),
        ("hole", "数字の内側（暗ければ位置ずれとして減点）"),
        ("dp", "小数点の候補3か所（濃い1か所を採用）"),
        ("sign", "マイナス符号"),
        ("dc", "DC記号（==）※ AC記号が無ければ DC"),
        ("ac", "AC記号（~）"),
        ("m", "mV の m（無ければ V）"),
        ("band", "桁の下端（桁の枠と一緒に探した位置）"),
    ]
    col_w = 480
    for i, (key, text) in enumerate(items):
        cx = 20 + (i % 2) * col_w
        cy = y + (i // 2) * 30
        draw.rectangle((cx, cy + 4, cx + 22, cy + 22), fill=COL[key] + (180,), outline=COL[key], width=2)
        draw.text((cx + 32, cy), text, font=f, fill=(230, 230, 230))


def make_overview(path, out):
    a = analyze(path)
    r = a["r"]
    W, Hh = 480 * S, 320 * S
    top, bottom = 70, 170
    canvas = Image.new("RGB", (W, Hh + top + bottom), (24, 24, 28))
    base = a["work"].convert("RGB").resize((W, Hh), Image.NEAREST)
    layer = Image.new("RGBA", (W, Hh), (0, 0, 0, 0))
    overlay(ImageDraw.Draw(layer), a)
    base = Image.alpha_composite(base.convert("RGBA"), layer).convert("RGB")
    canvas.paste(base, (0, top))
    dr = ImageDraw.Draw(canvas)
    dr.text((20, 8), "HIOKI 3244-60 表示読み取り：判定に使っている位置", font=font(24), fill=(255, 255, 255))
    res = r["text"] if r["status"] == "OK" else f"{r['status']} {r['text']}"
    dr.text((20, 40), f"読み取り結果  {res}", font=font(20), fill=(255, 230, 80))
    legend(dr, top + Hh + 12, font(16))
    canvas.save(out)
    print("saved", out, "|", res)


def make_pipeline(path, out):
    a = analyze(path)
    W, Hh = 480, 320
    pad, cap = 10, 34
    canvas = Image.new("RGB", (2 * W + 3 * pad, 2 * (Hh + cap) + 3 * pad + 50), (24, 24, 28))
    dr = ImageDraw.Draw(canvas)
    dr.text((pad, 10), "処理の流れ（1フレームあたり）", font=font(24), fill=(255, 255, 255))
    p1 = a["work"].convert("RGB")
    p2 = Image.fromarray((255 - np.clip(a["D"] * 255 / 0.6, 0, 255)).astype(np.uint8)).convert("RGB")
    m = np.where(a["M"], 0, 255).astype(np.uint8)
    p3 = Image.fromarray(m).convert("RGB")
    d3 = ImageDraw.Draw(p3)
    d3.line([(0, a["yb"]), (480, a["yb"])], fill=COL["band"], width=3)
    p4 = a["work"].convert("RGBA")
    lay = Image.new("RGBA", p4.size, (0, 0, 0, 0))
    global S
    s_old, S = S, 1
    overlay(ImageDraw.Draw(lay), a, labels=False)
    S = s_old
    p4 = Image.alpha_composite(p4, lay).convert("RGB")
    caps = [
        "① カメラ画像をグレーに変換（480×320）",
        "② 濃さ＝局所背景との明るさの比（照明ムラを除去）",
        "③ 濃さ30%超を暗画素に（黒）。水色は桁の下端",
        f"④ 桁モデルを当てはめ判定 → {a['r']['text']}",
    ]
    for i, (p, c) in enumerate(zip([p1, p2, p3, p4], caps)):
        x = pad + (i % 2) * (W + pad)
        y = 50 + pad + (i // 2) * (Hh + cap + pad)
        dr.text((x, y), c, font=font(17), fill=(230, 230, 230))
        canvas.paste(p, (x, y + cap))
    canvas.save(out)
    print("saved", out)


def make_segments(path, out):
    a = analyze(path)
    x0, yt, H = a["x0"], a["yt"], a["H"]
    P, wc = d.KP * H, d.KW * H
    # 4桁目（右端）を拡大
    k = 3
    cx = x0 + k * P
    m = 0.18 * H
    box = (int(cx - m), int(yt - m), int(cx + wc + m), int(yt + H + 0.08 * H))
    Z = 5
    crop = a["work"].convert("RGB").crop(box)
    crop = crop.resize((crop.width * Z, crop.height * Z), Image.NEAREST).convert("RGBA")
    lay = Image.new("RGBA", crop.size, (0, 0, 0, 0))
    dl = ImageDraw.Draw(lay)
    fz = font(22)
    for s, rr in d.SEG.items():
        bx = d.seg_rect(cx, yt, H, rr)
        b = [(bx[0] - box[0]) * Z, (bx[1] - box[1]) * Z, (bx[2] - box[0]) * Z, (bx[3] - box[1]) * Z]
        v = a["segv"][k][s]
        on = v >= d.TH["on"]
        dl.rectangle(b, fill=(COL["on"] + (110,)) if on else None, outline=COL["on"] if on else COL["off"], width=3)
        dl.text((b[0] + 4, b[1] + 2), s, font=fz, fill=(255, 255, 255))
        dl.text((b[0] + 4, b[3] + 2), f"{v * 100:.0f}%", font=font(16), fill=(255, 255, 160))
    for rr in d.HOLES:
        bx = d.seg_rect(cx, yt, H, rr)
        b = [(bx[0] - box[0]) * Z, (bx[1] - box[1]) * Z, (bx[2] - box[0]) * Z, (bx[3] - box[1]) * Z]
        dl.rectangle(b, outline=COL["hole"], width=2)
    crop = Image.alpha_composite(crop, lay).convert("RGB")

    tw = 520
    canvas = Image.new("RGB", (crop.width + tw + 30, max(crop.height, 560) + 70), (24, 24, 28))
    dr = ImageDraw.Draw(canvas)
    dr.text((15, 10), "7セグメントの判定（右端の桁を拡大）", font=font(24), fill=(255, 255, 255))
    canvas.paste(crop, (15, 60))
    x = crop.width + 35
    y = 60
    f = font(17)
    lines = [
        "各セグメントの位置（赤枠）で暗い画素の割合を測る",
        "  50% 以上 → 点灯",
        "  30〜62% → 表示切替中の残像として NG（値を出さない）",
        "  数字の内側（青枠）が暗い → 位置ずれとして減点",
        "",
        "下の横棒 d はベゼルの影に隠れるため使わない。",
        "残り6本 a b c e f g の組合せで 0〜9 は全て区別できる。",
        "",
        "  数字  点灯セグメント",
    ]
    for ln in lines:
        dr.text((x, y), ln, font=f, fill=(230, 230, 230))
        y += 27
    pat = d.PAT
    for digit in "0123456789":
        on = set(pat[digit])
        dr.text((x + 20, y), digit, font=font(18), fill=(255, 230, 80))
        for i, s in enumerate(SEG_NAMES):
            c = COL["on"] if s in on else (70, 70, 70)
            dr.rectangle((x + 70 + i * 34, y + 4, x + 96 + i * 34, y + 22), fill=c)
            dr.text((x + 77 + i * 34, y + 1), s, font=font(15), fill=(255, 255, 255))
        y += 26
    digit = d.LUT.get(frozenset(s for s in SEG_NAMES if a["segv"][k][s] >= d.TH["on"]), "?")
    dr.text((x, y + 10), f"この桁の判定：{digit}", font=font(22), fill=(255, 230, 80))
    # セグメント配置図
    gx, gy, L, T = x + 330, y - 230, 60, 12
    segs = {
        "a": (gx + T, gy, gx + T + L, gy + T),
        "f": (gx, gy + T, gx + T, gy + T + L),
        "b": (gx + T + L, gy + T, gx + 2 * T + L, gy + T + L),
        "g": (gx + T, gy + T + L, gx + T + L, gy + 2 * T + L),
        "e": (gx, gy + 2 * T + L, gx + T, gy + 2 * T + 2 * L),
        "c": (gx + T + L, gy + 2 * T + L, gx + 2 * T + L, gy + 2 * T + 2 * L),
        "d": (gx + T, gy + 2 * T + 2 * L, gx + T + L, gy + 3 * T + 2 * L),
    }
    for nm, bb in segs.items():
        if nm == "d":
            dr.rectangle(bb, outline=(110, 110, 110), width=1)
        else:
            dr.rectangle(bb, fill=(200, 200, 200))
        dr.text((bb[0] + (bb[2] - bb[0]) / 2 - 5, bb[1] + (bb[3] - bb[1]) / 2 - 10), nm, font=font(16),
                fill=(255, 60, 60) if nm != "d" else (140, 140, 140))
    dr.text((gx - 6, gy + 3 * T + 2 * L + 6), "d は不使用", font=font(14), fill=(160, 160, 160))
    canvas.save(out)
    print("saved", out)


def main():
    ap = argparse.ArgumentParser(description="読み取りの説明画像を作る")
    ap.add_argument("files", nargs="+")
    ap.add_argument("--pipeline", action="store_true", help="処理の流れ（4コマ）")
    ap.add_argument("--segments", action="store_true", help="7セグ判定の拡大図")
    ap.add_argument("--out", default=None, help="出力フォルダ（既定 ..\\docs\\images）")
    args = ap.parse_args()
    out = pathlib.Path(args.out) if args.out else pathlib.Path(__file__).resolve().parent.parent / "docs" / "images"
    out.mkdir(parents=True, exist_ok=True)
    for p in args.files:
        stem = pathlib.Path(p).stem
        if args.pipeline:
            make_pipeline(p, out / f"pipeline_{stem}.png")
        elif args.segments:
            make_segments(p, out / f"segments_{stem}.png")
        else:
            make_overview(p, out / f"overview_{stem}.png")


if __name__ == "__main__":
    main()
