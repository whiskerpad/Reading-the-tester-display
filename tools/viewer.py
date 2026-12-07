#!/usr/bin/env python3
"""
TesterCam ビューア（PC 側）
ブラウザで AtomS3R-CAM の映像を見ながら、ボタンで静止画を captures フォルダに保存する。

起動:
    cd G:\\TesterHUD\\tools
    python viewer.py --cam 192.168.x.x          # カメラの IP（シリアルに表示されたもの）
    python viewer.py --cam testercam.local
ブラウザで http://localhost:8000/ を開く。終了は Ctrl+C。

保存先: ..\\captures\\
  YYYYmmdd_HHMMSS_mmm[_メモ].bmp / latest.bmp / latest.png / latest_status.json
  （PNG は Pillow がある場合のみ: pip install pillow）

標準ライブラリのみで動作。
"""
import argparse
import datetime
import html
import json
import pathlib
import re
import shutil
import sys
import threading
import time
import urllib.error
import urllib.parse
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

CAM = ""
OUT = pathlib.Path()
TIMEOUT = 10.0
LOCK = threading.Lock()   # カメラへの同時取得を避ける


def cam_get(path: str) -> bytes:
    with urllib.request.urlopen(f"http://{CAM}{path}", timeout=TIMEOUT) as r:
        return r.read()


def to_png(src: pathlib.Path, dst: pathlib.Path) -> bool:
    try:
        from PIL import Image  # type: ignore
    except ImportError:
        return False
    with Image.open(src) as im:
        im.save(dst)
    return True


def save_one(memo: str) -> dict:
    """カメラから BMP を1枚取得して保存。結果を dict で返す。"""
    with LOCK:
        data = None
        err = ""
        for _ in range(3):
            try:
                data = cam_get("/capture.bmp")
                if data[:2] != b"BM":
                    raise ValueError(f"BMP ではないデータ: {data[:16]!r}")
                break
            except (urllib.error.URLError, OSError, ValueError) as e:
                err = str(e)
                data = None
                time.sleep(0.5)
        if data is None:
            return {"ok": False, "error": err}

        ts = datetime.datetime.now().strftime("%Y%m%d_%H%M%S_%f")[:-3]
        memo = re.sub(r"[^0-9A-Za-z._-]", "", memo)[:40]
        name = f"{ts}_{memo}.bmp" if memo else f"{ts}.bmp"
        path = OUT / name
        path.write_bytes(data)
        shutil.copyfile(path, OUT / "latest.bmp")
        png = to_png(path, OUT / "latest.png")
        try:
            st = json.loads(cam_get("/status"))
            (OUT / "latest_status.json").write_text(json.dumps(st, indent=1), encoding="utf-8")
        except (urllib.error.URLError, OSError, ValueError):
            pass
        print(f"[SAVE] {name} {len(data)} bytes" + (" +png" if png else ""))
        return {"ok": True, "name": name, "bytes": len(data)}


PAGE = """<!doctype html>
<html><head><meta charset="utf-8"><title>TesterCam Viewer</title>
<style>
body{font-family:sans-serif;background:#111;color:#eee;margin:12px}
img{border:1px solid #555;max-width:100%%;image-rendering:pixelated}
button,input{padding:6px 10px;margin:3px;font-size:14px}
#log{font-size:12px;white-space:pre-wrap;color:#9c9}
.row{display:flex;gap:12px;flex-wrap:wrap;align-items:flex-start}
</style></head><body>
<h3>TesterCam Viewer &nbsp;<small>camera: %(cam)s / 保存先: %(out)s</small></h3>
<div class="row">
 <div><div>ライブ（位置合わせ用）</div><img id="live" width="640"></div>
 <div><div>最後に保存した画像</div><img id="last" width="640"></div>
</div>
<div>
 <button onclick="live(true)">ライブ開始</button>
 <button onclick="live(false)">ライブ停止</button>
 メモ <input id="memo" size="14" placeholder="例 dcv_000.0">
 <button onclick="save(1,0)"><b>保存</b> (S)</button>
 枚数 <input id="n" type="number" value="5" min="1" max="100" style="width:4em">
 間隔[s] <input id="iv" type="number" value="1" min="0" step="0.5" style="width:4em">
 <button onclick="save(+n.value,+iv.value)">連続保存</button>
 <button onclick="ctl('vflip')">上下反転</button>
 <button onclick="ctl('hmirror')">左右反転</button>
</div>
<div id="log"></div>
<script>
const CAMHOST=%(camjs)s;
let S={};
function log(t){const l=document.getElementById('log');l.textContent=new Date().toLocaleTimeString()+' '+t+'\\n'+l.textContent;}
function live(on){document.getElementById('live').src=on?('http://'+CAMHOST.split(':')[0]+':81/stream'):'';}
async function save(n,iv){
  const memo=encodeURIComponent(document.getElementById('memo').value);
  log('保存中 '+n+'枚...');
  const r=await fetch('/save?n='+n+'&iv='+iv+'&memo='+memo);
  const j=await r.json();
  j.results.forEach(x=>log(x.ok?('保存 '+x.name+' ('+x.bytes+' B)'):('失敗 '+x.error)));
  document.getElementById('last').src='/latest.bmp?'+Date.now();
}
async function st(){try{S=await (await fetch('/status')).json();}catch(e){}}
async function ctl(v){await st();const val=S[v]?0:1;
  const t=await (await fetch('/control?var='+v+'&val='+val)).text();log(v+'='+val+' '+t);}
document.addEventListener('keydown',e=>{if(e.key==='s'&&document.activeElement.tagName!=='INPUT')save(1,0);});
st();
</script></body></html>"""


class Handler(BaseHTTPRequestHandler):
    def log_message(self, fmt, *args):  # アクセスログは出さない
        pass

    def send(self, code: int, body: bytes, ctype: str):
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        u = urllib.parse.urlparse(self.path)
        q = urllib.parse.parse_qs(u.query)

        if u.path == "/":
            body = PAGE % {
                "cam": html.escape(CAM),
                "out": html.escape(str(OUT)),
                "camjs": json.dumps(CAM),
            }
            self.send(200, body.encode("utf-8"), "text/html; charset=utf-8")

        elif u.path == "/save":
            n = max(1, min(100, int(q.get("n", ["1"])[0])))
            iv = max(0.0, float(q.get("iv", ["0"])[0]))
            memo = q.get("memo", [""])[0]
            results = []
            for k in range(n):
                results.append(save_one(memo))
                if k + 1 < n:
                    time.sleep(iv)
            self.send(200, json.dumps({"results": results}).encode(), "application/json")

        elif u.path == "/latest.bmp":
            p = OUT / "latest.bmp"
            if p.exists():
                self.send(200, p.read_bytes(), "image/bmp")
            else:
                self.send(404, b"no image yet", "text/plain")

        elif u.path in ("/status", "/control"):
            try:
                data = cam_get(self.path)
                ctype = "application/json" if u.path == "/status" else "text/plain"
                self.send(200, data, ctype)
            except urllib.error.HTTPError as e:
                self.send(e.code, e.read(), "text/plain")
            except (urllib.error.URLError, OSError) as e:
                self.send(502, f"camera unreachable: {e}".encode(), "text/plain")

        else:
            self.send(404, b"not found", "text/plain")


def main() -> int:
    global CAM, OUT, TIMEOUT
    ap = argparse.ArgumentParser(description="TesterCam ビューア")
    ap.add_argument("--cam", default="testercam.local", help="カメラのホスト名または IP")
    ap.add_argument("--port", type=int, default=8000, help="このビューアのポート")
    ap.add_argument("--out", default=None, help="保存先（既定: ..\\captures）")
    ap.add_argument("--timeout", type=float, default=10.0)
    args = ap.parse_args()

    CAM = args.cam
    TIMEOUT = args.timeout
    OUT = pathlib.Path(args.out) if args.out else pathlib.Path(__file__).resolve().parent.parent / "captures"
    OUT.mkdir(parents=True, exist_ok=True)

    try:
        st = json.loads(cam_get("/status"))
        print(f"[CAM] 接続OK: {st}")
    except (urllib.error.URLError, OSError, ValueError) as e:
        print(f"[WARN] カメラ {CAM} に接続できません: {e}")
        print("       --cam にシリアルモニタの IP を指定してください（ビューアは起動します）")

    srv = ThreadingHTTPServer(("127.0.0.1", args.port), Handler)
    print(f"[VIEW] http://localhost:{args.port}/   保存先: {OUT}")
    print("       終了: Ctrl+C")
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
