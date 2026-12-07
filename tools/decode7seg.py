#!/usr/bin/env python3
"""
HIOKI 3244-60 LCD 読み取りツール（PC 検証用）

AtomS3R-CAM で撮った画像から表示値（符号・4桁・小数点・単位・AC/DC）を読み取る。
ESP32 へ移植する前に、判定ロジックを PC 上で検証するためのもの。

使い方:
    cd G:\\TesterHUD\\tools
    python decode7seg.py                       # ..\\captures の全画像を判定
    python decode7seg.py --debug               # 判定位置を描いた画像を ..\\captures\\debug に出力
    python decode7seg.py 画像1.bmp 画像2.bmp    # 個別ファイル
    python decode7seg.py --live --cam 192.168.11.6   # カメラから連続取得して判定（Ctrl+C で終了）
    python decode7seg.py --live --cam 192.168.11.6 --save-ng   # 読めなかったフレームを captures\\live_ng に保存

正解との照合:
    ..\\captures\\labels.csv（ファイル名,正解）があれば照合して正解率を出す。
    viewer.py のメモ（例 20261107_091344_849_dcv_-09.18V.bmp）からも正解を読む。
    正解の書式: "-09.18 V DC" / "185.0 mV DC" / "101.6 V AC" / "BLANK" / "SKIP"(照合対象外)

必要: Python 3.8+, numpy, Pillow   (pip install numpy pillow)

判定の流れ:
  1. 局所背景（モルフォロジー closing）で割って「濃さ」マップを作る → 照明ムラに強い
  2. 液晶下端の暗い帯を検出し、桁の下端とする
  3. 桁モデル（ピッチ・幅・斜体を桁高さ比で固定）を位置・高さで全探索して当てはめ → 筐体のずれを吸収
  4. 各桁の6セグメント(a,b,c,e,f,g)を判定。d セグメントは現状ベゼルの影に隠れるため使わない
  5. 符号・小数点・mV/V・AC/DC を桁位置からの相対位置で判定
  6. 先頭桁 0-4 などの妥当性チェック
"""
import argparse
import csv
import glob
import io
import os
import pathlib
import re
import sys
import time
import urllib.error
import urllib.request

import numpy as np
from PIL import Image, ImageDraw

# ------------------------------------------------------------------ 定数（480x320 基準）
BASE_W = 480
MASK_T = 0.30        # 濃さマップ → 暗画素 判定
CLOSE_K = 33         # 背景推定 closing の窓（セグメント太さ約15pxより十分大きく）

KP = 0.66            # 桁ピッチ / 桁高さ
KW = 0.50            # 桁セル幅 / 桁高さ
SLANT = 0.06         # 斜体（下ほど左へ）
H_MIN, H_MAX = 85, 165

# 桁セル内のサンプリング矩形 (u0,u1,v0,v1): u=セル幅基準, v=桁高さ基準(上端0, 下の帯の上端1)
SEG = {
    "a": (0.30, 0.70, 0.02, 0.10),
    "b": (0.78, 0.96, 0.18, 0.38),
    "c": (0.76, 0.94, 0.60, 0.80),
    "e": (0.04, 0.22, 0.60, 0.80),
    "f": (0.04, 0.22, 0.18, 0.38),
    "g": (0.30, 0.70, 0.44, 0.53),
}
HOLES = [(0.34, 0.66, 0.18, 0.38), (0.34, 0.66, 0.60, 0.80)]

# 桁以外の表示（x0=1桁目セル左端, 単位は桁高さ H）
IND = {
    "sign": (-0.36, -0.12, 0.42, 0.54),   # マイナス
    "dc":   (-0.36, -0.12, 0.02, 0.11),   # DC 記号（==）
}
AC_RECT = (-0.36, -0.15, 0.20, 0.35)     # AC 記号（~）。細い線なので濃さマップの上位5%値で判定
M_RECT = (2.62, 2.86, 0.78, 0.92)         # mV の m（上部のみ見えている）。暗画素を含む列の割合で判定
TH = {"on": 0.50, "sign": 0.40, "dc": 0.40, "ac": 0.22, "m": 0.12, "dp": 0.15}
DP_RECT = (0.05, 0.84, 0.965)   # 小数点窓: 半幅(H比), v0, v1（帯に触れない高さまで）
UNC = (0.30, 0.62)   # セグメント塗り率がこの範囲なら不確定（表示切替中の残像）
MIN_SEGS = 6   # 4桁合計の点灯セグメントがこれ未満なら全消灯扱い（実表示は常に4桁表示）

PAT = {"0": "abcef", "1": "bc", "2": "abeg", "3": "abcg", "4": "bcfg", "5": "acfg",
       "6": "acefg", "7": "abc", "8": "abcefg", "9": "abcfg", " ": ""}
LUT = {frozenset(v): k for k, v in PAT.items()}
LUT[frozenset("abcf")] = "7"


# ------------------------------------------------------------------ 画像処理
def _filt(a, k, axis, fn):
    pad = k // 2
    w = [(pad, pad) if ax == axis else (0, 0) for ax in range(2)]
    v = np.lib.stride_tricks.sliding_window_view(np.pad(a, w, mode="edge"), k, axis=axis)
    return fn(v, axis=-1)


def darkness(g):
    """局所背景に対する暗さ 0..1"""
    b = _filt(_filt(g, CLOSE_K, 0, np.max), CLOSE_K, 1, np.max)
    b = _filt(_filt(b, CLOSE_K, 0, np.min), CLOSE_K, 1, np.min)
    b = _filt(_filt(b, 9, 0, np.mean), 9, 1, np.mean)
    return np.clip(1 - g / np.maximum(b, 1), 0, 1)


class Integral:
    def __init__(self, m):
        self.I = np.pad(m.astype(np.float64), ((1, 0), (1, 0))).cumsum(0).cumsum(1)
        self.H, self.W = m.shape

    def mean(self, x0, y0, x1, y1):
        x0 = int(round(min(max(x0, 0), self.W))); x1 = int(round(min(max(x1, 0), self.W)))
        y0 = int(round(min(max(y0, 0), self.H))); y1 = int(round(min(max(y1, 0), self.H)))
        if x1 <= x0 or y1 <= y0:
            return 0.0
        I = self.I
        return float((I[y1, x1] - I[y0, x1] - I[y1, x0] + I[y0, x0]) / ((x1 - x0) * (y1 - y0)))


def seg_rect(cx, yt, H, r):
    u0, u1, v0, v1 = r
    wc = KW * H
    sh = -SLANT * ((v0 + v1) / 2 - 0.5) * H
    return (cx + u0 * wc + sh, yt + v0 * H, cx + u1 * wc + sh, yt + v1 * H)


def band_top(M):
    """液晶下端の暗い帯（ほぼ全幅が暗い行が8行以上）の上端。
    桁の下端はこの帯より上のどこか（帯に接する旧筐体、液晶窓の下枠や影を挟むミラー筐体）にあり、
    locate() で桁の位置と一緒に探す"""
    h, w = M.shape
    r = M[:, w // 8: 7 * w // 8].mean(1)
    s = None
    for y in range(h + 1):
        on = y < h and r[y] > 0.85
        if on and s is None:
            s = y
        if not on and s is not None:
            if s > h * 0.4 and (y - s >= 8 or (y == h and y - s >= 4)):  # 画像下端で切れた帯も可
                return s
            s = None
    return None


def band_angle(M, max_deg=8.0, step=0.25):
    """傾き[度]。暗画素の行方向投影が最も鋭く（分散最大に）なる角度を探す。
    液晶下端の帯・セグメント a/g など水平構造が揃う角度が正解になる"""
    h, w = M.shape
    ys, xs = np.nonzero(M[:, w // 10: 9 * w // 10])
    if len(ys) < 100:
        return 0.0
    xs = xs + w // 10 - w / 2
    best = (-1.0, 0.0)
    for deg in np.arange(-max_deg, max_deg + 1e-6, step):
        yy = np.round(ys - np.tan(np.radians(deg)) * xs).astype(int) + h
        prof = np.bincount(yy, minlength=3 * h)
        v = float((prof.astype(np.float64) ** 2).sum())
        if v > best[0]:
            best = (v, deg)
    return float(best[1])


def _cell_score(I, cx, yt, H):
    sc = 0.0
    for r in SEG.values():
        v = I.mean(*seg_rect(cx, yt, H, r))
        sc += 0.25 * (v > 0.5) - min(v, 1 - v)
    for r in HOLES:
        sc -= 1.5 * I.mean(*seg_rect(cx, yt, H, r))
    return sc


def _grid_score(I, x0, yt, H):
    P, wc = KP * H, KW * H
    sc = 0.0
    for d in range(4):
        cx = x0 + d * P
        sc += _cell_score(I, cx, yt, H)
        if d < 3:
            sc -= 2 * I.mean(cx + wc + 3, yt + 0.1 * H, cx + P - 3, yt + 0.85 * H)
    return sc


YB_SPAN = 80   # 桁の下端を、帯の上端からこの行数上までの範囲で探す
N_TOP = 8      # 粗い探索の上位何か所を詰めるか（1か所だけだと、ぼけた画像で正しい位置を取り逃がす）


def _refine(I, best):
    """(score, x0, yt, yb) の周り ±3 を2回詰める"""
    for _ in range(2):
        _, bx, by, bb = best
        for yb in range(bb - 3, bb + 4):
            for yt in range(by - 3, by + 4):
                H = yb - yt
                if H < H_MIN or H > H_MAX:
                    continue
                for x0 in range(bx - 3, bx + 4):
                    s = _grid_score(I, x0, yt, H)
                    if s > best[0]:
                        best = (s, x0, yt, yb)
    return best


def locate(I, yband, W):
    """桁の下端 yb・高さ H・1桁目の左端 x0 を、4おきに粗く探し、
    点数の上位 N_TOP か所をそれぞれ ±3 で詰めて、最も点数の高い位置を返す。
    戻り値 (score, x0, yt, yb)"""
    top = []   # 点数の高い順。同点は先に見つけた方を前に
    for yb in range(yband - YB_SPAN, yband + 1, 4):
        for H in range(H_MIN, H_MAX + 1, 4):
            yt = yb - H
            if yt < 0:
                continue
            for x0 in range(-10, int(W - 3 * KP * H - KW * H) + 1, 4):
                s = _grid_score(I, x0, yt, H)
                if len(top) < N_TOP or s > top[-1][0]:
                    i = len(top)
                    while i > 0 and top[i - 1][0] < s:
                        i -= 1
                    top.insert(i, (s, x0, yt, yb))
                    del top[N_TOP:]
    best = (-1e9, 0, 0, 0)
    for c in top:
        r = _refine(I, c)
        if r[0] > best[0]:
            best = r
    return best


# ------------------------------------------------------------------ 判定本体
def decode_image(img):
    """PIL.Image -> 結果 dict"""
    if img.width != BASE_W:
        img = img.resize((BASE_W, round(img.height * BASE_W / img.width)), Image.BILINEAR)
    g = np.asarray(img.convert("L")).astype(np.float32)
    D = darkness(g)
    M = D > MASK_T
    ang = band_angle(M)
    if abs(ang) > 0.3:          # 傾き補正
        img = img.rotate(ang, resample=Image.BILINEAR, fillcolor=tuple([int(np.median(g))] * 3)
                         if img.mode == "RGB" else int(np.median(g)))
        g = np.asarray(img.convert("L")).astype(np.float32)
        D = darkness(g)
        M = D > MASK_T
    I = Integral(M)
    res = {"status": "NG", "text": "", "value": None, "geom": None, "img": img, "angle": round(ang, 2)}

    yband = band_top(M)
    if yband is None:
        res["reason"] = "液晶下端の帯が見つからない"
        return res
    _, x0, yt, yb = locate(I, yband, M.shape[1])
    H = yb - yt
    P, wc = KP * H, KW * H
    res["geom"] = (x0, yt, H)

    def ind(name):
        u0, u1, v0, v1 = IND[name]
        return I.mean(x0 + u0 * H, yt + v0 * H, x0 + u1 * H, yt + v1 * H)

    f = {k: round(ind(k), 2) for k in IND}
    u0, u1, v0, v1 = AC_RECT
    w = D[int(yt + v0 * H):int(yt + v1 * H), int(max(0, x0 + u0 * H)):int(max(0, x0 + u1 * H))]
    f["ac"] = round(float(np.percentile(w, 95)), 2) if w.size else 0.0
    u0, u1, v0, v1 = M_RECT
    ya, yb2 = int(yt + v0 * H), int(yt + v1 * H)
    xa, xb = int(max(0, x0 + u0 * H)), int(min(M.shape[1], x0 + u1 * H))
    f["m"] = round(float(M[ya:yb2, xa:xb].any(0).mean()), 2) if xb > xa and yb2 > ya else 0.0
    dps = []
    for k in range(3):
        xc = x0 + k * P + wc + (P - wc) / 2 - 0.03 * H
        hw, v0, v1 = DP_RECT
        win = D[int(yt + v0 * H):int(yt + v1 * H), int(max(0, xc - hw * H)):int(xc + hw * H)]
        dps.append(round(float(np.percentile(win, 97)), 2) if win.size else 0.0)
    f["dp"] = dps

    digits, segs, unc = [], [], []
    for k in range(4):
        cx = x0 + k * P
        on = set()
        for sname, r in SEG.items():
            v = I.mean(*seg_rect(cx, yt, H, r))
            if v >= TH["on"]:
                on.add(sname)
            if UNC[0] < v < UNC[1]:
                unc.append(f"{k + 1}桁目{sname}={v:.2f}")
        segs.append("".join(sorted(on)))
        digits.append(LUT.get(frozenset(on), "?"))
    res["feat"] = f
    res["segs"] = segs

    # AC: ~ 記号があり DC 記号(==)がはっきりしない場合。それ以外は DC。
    # （DC 記号は液晶の左端にかかり画角によって薄くなるため、DC の判定には使わない）
    is_ac = f["ac"] >= TH["ac"] and f["dc"] < TH["dc"]
    is_dc = not is_ac
    if sum(len(x) for x in segs) < MIN_SEGS:
        res.update(status="BLANK", text="BLANK", reason="数字・DC/AC 表示なし（レンジ切替中など）")
        return res

    ds = "".join(digits)
    reasons = []
    # 符号・記号（左側）や mV の m（右側）を調べる位置が画像からはみ出していると、
    # マイナスや単位を見落とす（例 -09.18 を 09.18 と読む）。その場合は値を出さない
    if x0 + IND["sign"][0] * H < 0 or x0 + M_RECT[1] * H > M.shape[1]:
        reasons.append("符号・単位の領域が画像外（液晶を画面の中央に）")
    if unc:
        reasons.append("セグメント中間値（表示切替中）: " + ", ".join(unc))
    if "?" in ds:
        reasons.append(f"不明なセグメント {segs}")
    if ds[0] not in "01234":
        reasons.append(f"先頭桁 {ds[0]!r} は 0-4 以外")
    if " " in ds:
        reasons.append("空白桁")
    order = sorted(range(3), key=lambda i: -dps[i])
    ndp = []
    if dps[order[0]] >= TH["dp"]:
        if dps[order[1]] <= 0.6 * dps[order[0]]:
            ndp = [order[0]]
        else:
            reasons.append(f"小数点が判別できない {dps}")
    if is_dc and is_ac:
        reasons.append("DC と AC が同時")

    sign = "-" if f["sign"] >= TH["sign"] else ""
    num = ds if not ndp else ds[: ndp[0] + 1] + "." + ds[ndp[0] + 1:]
    unit = "mV" if f["m"] >= TH["m"] else "V"
    mode = "AC" if is_ac else "DC"
    # 3244-60 は 500V レンジ(420V 以上)以外は必ず小数点が付く。見落としは値が10〜1000倍ずれるので棄却
    if not ndp and not reasons and (unit == "mV" or not ds.isdigit() or int(ds) < 420):
        reasons.append(f"小数点なし（見落としの可能性） dp={dps}")
    text = f"{sign}{num} {unit} {mode}"
    res["text"] = text
    if reasons:
        res["reason"] = " / ".join(reasons)
        return res
    v = float(sign + num)
    res.update(status="OK", value=v / 1000 if unit == "mV" else v)
    return res


def draw_debug(res, path):
    img = res["img"].convert("RGB")
    d = ImageDraw.Draw(img)
    if res["geom"]:
        x0, yt, H = res["geom"]
        P = KP * H
        for k in range(4):
            for r in SEG.values():
                d.rectangle(seg_rect(x0 + k * P, yt, H, r), outline=(255, 0, 0))
        for (u0, u1, v0, v1) in list(IND.values()) + [M_RECT, AC_RECT]:
            d.rectangle((x0 + u0 * H, yt + v0 * H, x0 + u1 * H, yt + v1 * H), outline=(0, 160, 255))
        wc = KW * H
        for k in range(3):
            xc = x0 + k * P + wc + (P - wc) / 2 - 0.03 * H
            hw, v0, v1 = DP_RECT
            d.rectangle((xc - hw * H, yt + v0 * H, xc + hw * H, yt + v1 * H), outline=(0, 255, 0))
    d.rectangle((0, 0, img.width, 16), fill=(0, 0, 0))
    d.text((3, 2), f"{res['status']} {res['text']}  {res.get('reason', '')}", fill=(255, 255, 0))
    img.save(path)


# ------------------------------------------------------------------ 正解データ
def norm_label(s):
    s = s.strip().upper().replace("MV", "mV")
    return re.sub(r"\s+", " ", s)


def load_labels(folder):
    labels = {}
    p = folder / "labels.csv"
    if p.exists():
        with open(p, encoding="utf-8-sig", newline="") as fh:
            for row in csv.reader(fh):
                if len(row) >= 2 and not row[0].startswith("#"):
                    labels[row[0].strip()] = norm_label(row[1])
    return labels


def label_from_name(name):
    """viewer.py のメモ: ..._dcv_-09.18V / ..._acv_101.6V / ..._dcv_185.0mV"""
    m = re.search(r"_(dc|ac)v?_(-?[0-9.]+)(mv|v)", name, re.I)
    if not m:
        return None
    unit = "mV" if m.group(3).lower() == "mv" else "V"
    return norm_label(f"{m.group(2)} {unit} {m.group(1).upper()}")


# ------------------------------------------------------------------ 実行
def run_files(paths, folder, debug):
    labels = load_labels(folder)
    dbg_dir = folder / "debug"
    if debug:
        dbg_dir.mkdir(exist_ok=True)
    n_eval = n_ok = n_rej = 0
    errors = []
    for p in paths:
        p = pathlib.Path(p)
        t = time.time()
        res = decode_image(Image.open(p))
        ms = (time.time() - t) * 1000
        exp = labels.get(p.name) or label_from_name(p.stem)
        got = res["text"] if res["status"] != "NG" else "NG"
        mark = ""
        if exp and exp != "SKIP":
            n_eval += 1
            if norm_label(got) == exp:
                n_ok += 1
                mark = "OK "
            elif res["status"] == "NG":
                n_rej += 1
                mark = "REJ"          # 読めないと判定（誤った値は出していない）
            else:
                mark = "ERR"          # 誤った値を出した（危険）
                errors.append((p.name, exp, got))
        elif exp == "SKIP":
            mark = "skp"
        print(f"{mark:3} {p.name:40} {res['status']:5} {res['text']:18} {ms:5.0f}ms"
              + (f"  正解={exp}" if exp and mark in ("ERR", "REJ") else "")
              + (f"  ({res['reason']})" if res.get("reason") and res["status"] == "NG" else ""))
        if debug:
            draw_debug(res, dbg_dir / (p.stem + ".png"))
    if n_eval:
        n_err = n_eval - n_ok - n_rej
        print(f"\n照合 {n_eval} 枚: 正解 {n_ok} / 棄却(NG) {n_rej} / 誤読 {n_err}")
        for e in errors:
            print("  誤読:", e)
    if debug:
        print(f"デバッグ画像: {dbg_dir}")


def run_live(cam, need, interval, save_dir=None, save_max=300):
    print(f"live: http://{cam}/capture.bmp  確定条件: 同じ値 {need} 回連続  (Ctrl+C で終了)")
    log = None
    n_saved = 0
    if save_dir:
        save_dir.mkdir(parents=True, exist_ok=True)
        log = open(save_dir / "live_log.csv", "a", encoding="utf-8", newline="")
        print(f"NG フレームを保存: {save_dir}（最大 {save_max} 枚）")
    last, count, shown = None, 0, None
    while True:
        try:
            with urllib.request.urlopen(f"http://{cam}/capture.bmp?fresh=0", timeout=10) as r:
                data = r.read()
            res = decode_image(Image.open(io.BytesIO(data)))
        except (urllib.error.URLError, OSError) as e:
            print("取得失敗:", e)
            time.sleep(1)
            continue
        key = res["text"] if res["status"] in ("OK", "BLANK") else None
        count = count + 1 if key is not None and key == last else (1 if key else 0)
        last = key
        ts = time.strftime("%H:%M:%S")
        if save_dir and res["status"] == "NG" and n_saved < save_max:
            name = time.strftime("%Y%m%d_%H%M%S") + f"_{int(time.time() * 1000) % 1000:03d}_ng.bmp"
            (save_dir / name).write_bytes(data)
            csv.writer(log).writerow([name, res["status"], res["text"], res.get("reason", ""),
                                      res.get("feat", ""), res.get("geom", "")])
            log.flush()
            n_saved += 1
        if key and count >= need and key != shown:
            shown = key
            print(f"{ts}  確定 >>> {key}" + " " * 30)
        elif res["status"] == "NG":
            print(f"{ts}  NG    {res['text']:18} {res.get('reason', '')}" + " " * 10)
        else:
            print(f"{ts}  {res['status']:5} {res['text']:18} ({min(count, need)}/{need})", end="\r")
        time.sleep(interval)


def main():
    ap = argparse.ArgumentParser(description="HIOKI 3244-60 LCD 読み取り（PC 検証用）")
    ap.add_argument("files", nargs="*", help="画像ファイル（省略時は captures フォルダ全体）")
    ap.add_argument("--folder", default=None, help="画像フォルダ（既定: ..\\captures）")
    ap.add_argument("--debug", action="store_true", help="判定位置を描いた画像を出力")
    ap.add_argument("--live", action="store_true", help="カメラから連続取得して判定")
    ap.add_argument("--cam", default="testercam.local")
    ap.add_argument("--need", type=int, default=3, help="live: 確定に必要な連続一致回数")
    ap.add_argument("--interval", type=float, default=0.0, help="live: 取得間隔[秒]")
    ap.add_argument("--save-ng", action="store_true",
                    help="live: NG フレームを ..\\captures\\live_ng に保存（原因調査用）")
    args = ap.parse_args()

    if args.live:
        try:
            save_dir = (pathlib.Path(__file__).resolve().parent.parent / "captures" / "live_ng") if args.save_ng else None
            run_live(args.cam, args.need, args.interval, save_dir)
        except KeyboardInterrupt:
            print()
        return 0

    folder = pathlib.Path(args.folder) if args.folder else pathlib.Path(__file__).resolve().parent.parent / "captures"
    if args.files:
        paths = args.files
    else:
        paths = sorted(p for p in glob.glob(str(folder / "*"))
                       if p.lower().endswith((".bmp", ".png", ".jpg"))
                       and not os.path.basename(p).startswith("latest"))
    if not paths:
        print("画像がありません:", folder)
        return 1
    run_files(paths, folder, args.debug)
    return 0


if __name__ == "__main__":
    sys.exit(main())
