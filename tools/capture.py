#!/usr/bin/env python3
"""
AtomS3R-CAM カメラサーバーから静止画を取得して captures フォルダに保存する。

使い方（PowerShell / コマンドプロンプト）:
    python capture.py                         # 1枚取得（testercam.local）
    python capture.py --host 192.168.1.50     # IP 指定
    python capture.py -n 10 -i 1.0            # 1秒間隔で10枚
    python capture.py --format jpg            # JPEG で取得（既定は無劣化 BMP）

保存先: このスクリプトの1つ上の captures\\ フォルダ
  - YYYYmmdd_HHMMSS_mmm.bmp  （タイムスタンプ付き）
  - latest.bmp / latest.png   （最新の1枚。Pillow があれば PNG も作る）
  - latest_status.json        （取得時のカメラ状態）

標準ライブラリのみで動作。Pillow (pip install pillow) があれば PNG も保存する。
"""
import argparse
import datetime
import json
import pathlib
import shutil
import sys
import time
import urllib.error
import urllib.request

MAGIC = {"bmp": b"BM", "jpg": b"\xff\xd8"}


def fetch(url: str, timeout: float) -> bytes:
    with urllib.request.urlopen(url, timeout=timeout) as r:
        return r.read()


def to_png(src: pathlib.Path, dst: pathlib.Path) -> bool:
    try:
        from PIL import Image  # type: ignore
    except ImportError:
        return False
    with Image.open(src) as im:
        im.save(dst)
    return True


def main() -> int:
    ap = argparse.ArgumentParser(description="AtomS3R-CAM 静止画取得")
    ap.add_argument("--host", default="testercam.local", help="ホスト名または IP")
    ap.add_argument("-n", "--count", type=int, default=1, help="取得枚数")
    ap.add_argument("-i", "--interval", type=float, default=1.0, help="取得間隔[秒]")
    ap.add_argument("--format", choices=["bmp", "jpg"], default="bmp")
    ap.add_argument("--out", default=None, help="保存先フォルダ（既定: ..\\captures）")
    ap.add_argument("--timeout", type=float, default=10.0)
    args = ap.parse_args()

    out = pathlib.Path(args.out) if args.out else pathlib.Path(__file__).resolve().parent.parent / "captures"
    out.mkdir(parents=True, exist_ok=True)
    base = f"http://{args.host}"

    # カメラ状態
    try:
        status = json.loads(fetch(f"{base}/status", args.timeout))
        (out / "latest_status.json").write_text(json.dumps(status, indent=1), encoding="utf-8")
        print(f"status: {status}")
    except (urllib.error.URLError, OSError, ValueError) as e:
        print(f"[ERR] {base}/status に接続できません: {e}", file=sys.stderr)
        print("  - シリアルモニタに表示された IP を --host で指定してください", file=sys.stderr)
        return 1

    ok = 0
    for k in range(args.count):
        data = None
        for attempt in range(3):
            try:
                data = fetch(f"{base}/capture.{args.format}", args.timeout)
                if data[:2] != MAGIC[args.format]:
                    raise ValueError(f"不正なデータ: 先頭 {data[:16]!r}")
                break
            except (urllib.error.URLError, OSError, ValueError) as e:
                print(f"[WARN] 取得失敗 ({attempt + 1}/3): {e}", file=sys.stderr)
                data = None
                time.sleep(0.5)
        if data is None:
            continue

        ts = datetime.datetime.now().strftime("%Y%m%d_%H%M%S_%f")[:-3]
        path = out / f"{ts}.{args.format}"
        path.write_bytes(data)
        shutil.copyfile(path, out / f"latest.{args.format}")
        png = to_png(path, out / "latest.png")
        ok += 1
        print(f"[{k + 1}/{args.count}] {path.name}  {len(data)} bytes" + ("  (+latest.png)" if png else ""))

        if k + 1 < args.count:
            time.sleep(args.interval)

    print(f"保存 {ok}/{args.count} 枚 -> {out}")
    return 0 if ok == args.count else 2


if __name__ == "__main__":
    sys.exit(main())
