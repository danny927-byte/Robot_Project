#!/usr/bin/env python3
"""Render the mock prescription and diagnosis images for data/examples/records/ (simulation only).

    python3 scripts/make_mock_documents.py            # from the repo root, needs Pillow + a Korean font

The images are what the medication-guidance LLM reads (delivery_mission.core.guidance). Every value
comes from the record JSON next to them; patient, doctor, hospital and drug names are invented.
"""
import argparse
import json
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parents[1]
RECORDS = ROOT / "data/examples/records"
FONTS = ["/usr/share/fonts/truetype/nanum/NanumGothic.ttf", "/usr/share/fonts/truetype/wqy/wqy-zenhei.ttc",
         "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"]


def font(size):
    for f in FONTS:
        if Path(f).exists():
            return ImageFont.truetype(f, size)
    raise SystemExit("no Korean font found: install fonts-nanum")


def page(title, rows, footer):
    h = max(1100, 180 + 70 * len(rows) + 120)  # grow for multi-drug prescriptions so no row is cut off
    img = Image.new("RGB", (900, h), (250, 250, 246))
    d = ImageDraw.Draw(img)
    d.rectangle([20, 20, 880, h - 20], outline=(40, 40, 40), width=3)
    d.text((450, 70), title, font=font(46), fill=(20, 20, 20), anchor="mm")
    d.text((450, 120), "[모의 문서 - 시뮬레이션 전용, 실제 환자 아님]", font=font(22), fill=(180, 30, 30), anchor="mm")
    y = 180
    for k, v in rows:
        d.rectangle([50, y, 850, y + 70], outline=(120, 120, 120), width=1)
        d.line([250, y, 250, y + 70], fill=(120, 120, 120))
        d.text((65, y + 35), k, font=font(26), fill=(40, 40, 40), anchor="lm")
        size = 26
        while size > 14 and d.textlength(v, font=font(size)) > 570:
            size -= 1
        d.text((265, y + 35), v, font=font(size), fill=(10, 10, 10), anchor="lm")
        y += 70
    d.text((450, h - 70), footer, font=font(22), fill=(60, 60, 60), anchor="mm")
    return img


def render(record_path: Path):
    rec = json.loads(record_path.read_text(encoding="utf-8"))
    p, dx = rec["patient"], rec["diagnosis"]
    rx_rows = [("교부번호", rec["prescription_id"]), ("환자", f"{p['name']} ({p['age']}세)"),
               ("의료기관", rec["hospital"]), ("처방의", rec["doctor"])]
    for m in rec["medications"]:
        rx_rows += [("약품명", m["name"]), ("1회 투약량", m["dose"]), ("1일 투여횟수", f"{m['times_per_day']}회"),
                    ("용법", m["timing"]), ("총 투약일수", f"{m['days']}일")]
    rx_rows += [("주의사항", c) for c in rec.get("cautions", [])]
    dx_rows = [("환자", f"{p['name']} ({p['age']}세)"), ("의료기관", rec["hospital"]), ("병명", dx["name"]),
               ("소견", dx["findings"]), ("치료 계획", dx["plan"]), ("진단일", dx["date"]), ("의사", rec["doctor"])]
    out = {}
    for kind, title, rows in (("prescription", "처 방 전", rx_rows), ("diagnosis", "진 단 서", dx_rows)):
        name = rec["documents"][kind]
        page(title, rows, f"{rec['hospital']} (가상)").save(record_path.parent / name, optimize=True)
        out[kind] = name
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("records", nargs="*", type=Path, default=sorted(RECORDS.glob("*.json")))
    for path in ap.parse_args().records:
        print(path.name, render(path))


if __name__ == "__main__":
    main()
