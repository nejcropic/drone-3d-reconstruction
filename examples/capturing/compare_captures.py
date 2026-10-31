"""Offline comparison of two capture sessions. Never connects to Wi-Fi or Tello."""

import csv
from datetime import datetime
import json
import math
import os
from pathlib import Path
from statistics import median

import cv2
import numpy as np
from PIL import Image, ImageDraw
import questionary
from rich.console import Console
from rich.table import Table

from capture_statistics import find_metrics, select_capture_folder

ROOT = Path(__file__).resolve().parents[2]
PHOTO_DIR = ROOT / "data" / "photos"
OUTPUT_ROOT = ROOT / "data" / "analysis"
MATCH_WIDTH = 960
DETAIL_ZOOM = 3
CONTACT_LIMIT = 20  # Maximum thumbnails per session; statistics include all files.
console = Console()


def read_session(folder):
    metadata = find_metrics(folder)
    if metadata is None:
        raise ValueError(f"V mapi ni metapodatkov: {folder}")
    records = []
    with metadata.open(encoding="utf-8-sig", newline="") as stream:
        for row in csv.DictReader(stream):
            image_path = folder / row["filename"]
            if not image_path.is_file():
                console.print(f"Manjkajoča slika, preskočena: {image_path}", style="yellow")
                continue
            mode = row.get("capture_mode") or "photo"
            quality = row.get("requested_photo_quality") or row.get("requested_quality") or "n/a"
            records.append({**row, "path": image_path,
                            "mode": mode, "quality": "n/a" if mode == "video_frame" else quality,
                            "duration": float(row.get("capture_duration_seconds") or row["transfer_seconds"])})
    if not records:
        raise ValueError(f"V mapi ni uporabnih slik: {folder}")
    return records


def summarize_session(records):
    groups = {}
    for row in records:
        key = (row["mode"], row["quality"], int(row["width"]), int(row["height"]))
        groups.setdefault(key, []).append(row)
    return [{"mode": key[0], "quality": key[1], "width": key[2], "height": key[3],
             "count": len(rows), "median_bytes": median(int(r["bytes"]) for r in rows),
             "median_duration_seconds": median(r["duration"] for r in rows),
             "duration_range_seconds": [min(r["duration"] for r in rows), max(r["duration"] for r in rows)]}
            for key, rows in groups.items()]


def choose_image(records, label):
    choices = [questionary.Choice(f"{index + 1}: {row['mode']} / {row['quality']} – {row['filename']}",
                                 value=index) for index, row in enumerate(records)]
    index = questionary.select(f"{label}: kateri posnetek naj poravnam?",
                              choices=choices, default=len(records) // 2).ask()
    return records[index] if index is not None else None


def read_image(path):
    # PIL handles Windows Unicode paths; OpenCV arrays use BGR below.
    with Image.open(path) as image:
        return cv2.cvtColor(np.asarray(image.convert("RGB")), cv2.COLOR_RGB2BGR)


def panel(images, labels, width=640):
    thumbnails = []
    for pixels in images:
        image = Image.fromarray(cv2.cvtColor(pixels, cv2.COLOR_BGR2RGB))
        image.thumbnail((width, 480), Image.Resampling.LANCZOS)
        thumbnails.append(image)
    canvas = Image.new("RGB", (width * len(images), max(im.height for im in thumbnails) + 30), "white")
    draw = ImageDraw.Draw(canvas)
    for index, (image, label) in enumerate(zip(thumbnails, labels)):
        canvas.paste(image, (index * width, 30))
        draw.text((index * width + 6, 8), label, fill="black")
    return canvas


def contact_sheet(records_a, records_b):
    groups = [records_a[:CONTACT_LIMIT], records_b[:CONTACT_LIMIT]]
    height = sum(math.ceil(len(group) / 5) for group in groups) * 265
    canvas = Image.new("RGB", (1600, height), "white")
    draw, offset = ImageDraw.Draw(canvas), 0
    for label, group in zip(("A", "B"), groups):
        for index, row in enumerate(group):
            with Image.open(row["path"]) as original:
                image = original.convert("RGB")
            image.thumbnail((320, 240), Image.Resampling.LANCZOS)
            x, y = (index % 5) * 320, offset + (index // 5) * 265
            canvas.paste(image, (x, y + 22))
            draw.text((x + 5, y + 4), f"{label} #{index + 1} {row['mode']} {row['quality']}", fill="black")
        offset += math.ceil(len(group) / 5) * 265
    return canvas


def align_images(reference, moving):
    """Return a homography from original B pixels to original A pixels."""
    def features(image):
        scale = min(1.0, MATCH_WIDTH / image.shape[1])
        small = cv2.resize(image, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
        points, descriptors = cv2.SIFT_create(nfeatures=2500).detectAndCompute(
            cv2.cvtColor(small, cv2.COLOR_BGR2GRAY), None)
        return scale, points, descriptors

    scale_a, points_a, descriptors_a = features(reference)
    scale_b, points_b, descriptors_b = features(moving)
    if descriptors_a is None or descriptors_b is None:
        raise ValueError("Premalo značilnic za poravnavo. Izberi drug par slik ali bolj teksturiran motiv.")
    pairs = cv2.BFMatcher().knnMatch(descriptors_b, descriptors_a, k=2)
    matches = [pair[0] for pair in pairs if len(pair) == 2 and pair[0].distance < 0.7 * pair[1].distance]
    if len(matches) < 12:
        raise ValueError("Premalo skladnih značilnic. Izberi drug par istega statičnega motiva.")
    source = np.float32([points_b[m.queryIdx].pt for m in matches])
    destination = np.float32([points_a[m.trainIdx].pt for m in matches])
    transform, mask = cv2.findHomography(source, destination, cv2.RANSAC, 3)
    inliers = int(mask.sum()) if mask is not None else 0
    if transform is None or inliers < 10 or inliers / len(matches) < 0.35:
        raise ValueError("Poravnava ni dovolj zanesljiva. Preglej overview.png in izberi drug par.")
    transform = np.diag([1 / scale_a, 1 / scale_a, 1]) @ transform @ np.diag([scale_b, scale_b, 1])
    if not np.isfinite(transform).all() or abs(np.linalg.det(transform)) < 1e-8:
        raise ValueError("Neveljavna geometrija poravnave; rezultatov ne primerjaj.")
    return transform, {"matches": len(matches), "inliers": inliers,
                       "moving_B_to_reference_A": transform.tolist()}


def choose_roi(image):
    height, width = image.shape[:2]
    default = (width // 3, height // 3, width // 3, height // 3)
    if not questionary.confirm("Želiš z miško izbrati območje detajla na sliki B?", default=True).ask():
        return default
    scale = min(1.0, 960 / width, 720 / height)
    preview = cv2.resize(image, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
    console.print("Z miško označi pravokotnik. ENTER potrdi, Esc uporabi sredinski izrez.")
    try:
        selected = cv2.selectROI("Select detail on B | ENTER: confirm | Esc: default", preview,
                                 showCrosshair=True, fromCenter=False)
    finally:
        cv2.destroyAllWindows()
    if not selected[2] or not selected[3]:
        return default
    x, y, w, h = [round(value / scale) for value in selected]
    return x, y, min(w, width - x), min(h, height - y)


def save_comparison(records_a, records_b, row_a, row_b, output, roi=None):
    """Analyze existing files only. Originals are never modified."""
    output.mkdir(parents=True, exist_ok=False)
    a, b = read_image(row_a["path"]), read_image(row_b["path"])
    label_a = f"A: {row_a['mode']} {row_a['quality']} | {a.shape[1]}x{a.shape[0]}"
    label_b = f"B: {row_b['mode']} {row_b['quality']} | {b.shape[1]}x{b.shape[0]}"
    panel([a, b], [label_a, label_b]).save(output / "overview.png")
    contact_sheet(records_a, records_b).save(output / "all_images.jpg", quality=95)
    report = {"session_A": str(row_a["path"].parent.resolve()),
              "session_B": str(row_b["path"].parent.resolve()),
              "image_A": row_a["filename"], "image_B": row_b["filename"],
              "summary_A": summarize_session(records_a), "summary_B": summarize_session(records_b),
              "notes": ["A/B were captured at different times; neither is a ground-truth reference.",
                        "Video cached-read time is not exposure or transfer latency.",
                        "Review contact sheet for damaged frames; they are not auto-detected.",
                        "Homography is an approximation for scenes with depth or motion.",
                        "Both detail panels use Lanczos interpolation, without sharpening."]}
    try:
        transform, alignment = align_images(a, b)
        report["alignment"] = alignment
        console.print(f"Poravnava: {alignment['inliers']}/{alignment['matches']} skladnih značilnic.")
        roi = choose_roi(b) if roi is None else roi
        x, y, w, h = roi
        if w <= 0 or h <= 0 or x < 0 or y < 0 or x + w > b.shape[1] or y + h > b.shape[0]:
            raise ValueError("Izrez je zunaj slike B.")
        inverse = np.linalg.inv(transform)
        a_on_b = cv2.warpPerspective(a, inverse, (b.shape[1], b.shape[0]), flags=cv2.INTER_LANCZOS4)
        valid = cv2.warpPerspective(np.ones(a.shape[:2], dtype=np.uint8), inverse,
                                    (b.shape[1], b.shape[0]), flags=cv2.INTER_NEAREST)
        if float(valid[y:y+h, x:x+w].mean()) < 0.98:
            raise ValueError("Izbrani izrez ni v skupnem vidnem območju obeh slik.")
        zoom = min(DETAIL_ZOOM, 900 / w, 700 / h)
        size = (round(w * zoom), round(h * zoom))
        crop_transform = np.array([[zoom, 0, -zoom*x], [0, zoom, -zoom*y], [0, 0, 1]], dtype=float)
        detail_a = cv2.warpPerspective(a, crop_transform @ inverse, size, flags=cv2.INTER_LANCZOS4)
        detail_b = cv2.warpPerspective(b, crop_transform, size, flags=cv2.INTER_LANCZOS4)
        # Keep the crop at its calculated pixel size, rather than thumbnailing it.
        detail = Image.new("RGB", (size[0]*2, size[1]+30), "white")
        draw = ImageDraw.Draw(detail)
        for index, (pixels, label) in enumerate(((detail_a, label_a), (detail_b, label_b))):
            detail.paste(Image.fromarray(cv2.cvtColor(pixels, cv2.COLOR_BGR2RGB)), (index*size[0], 30))
            draw.text((index*size[0]+6, 8), label, fill="black")
        detail.save(output / "detail.png")
        b_display = b.copy()
        for image in (a_on_b, b_display):
            cv2.rectangle(image, (x, y), (x+w, y+h), (0, 180, 255), 2)
        panel([a_on_b, b_display], [label_a + " aligned to B", label_b]).save(output / "aligned_view.png")
        report.update(roi_on_B=list(roi), detail_zoom_relative_to_B=zoom)
    except (ValueError, np.linalg.LinAlgError, cv2.error) as exc:
        report["alignment_error"] = str(exc)
        console.print(f"Poravnava ni uspela; preglej pregledne slike: {exc}", style="yellow")
    (output / "summary.json").write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8")
    table = Table(title="Meritve izbranih sej")
    for heading in ("Set", "Način", "JPEG", "N", "Ločljivost", "Mediana B", "Mediana s"):
        table.add_column(heading)
    for label in ("A", "B"):
        for group in report[f"summary_{label}"]:
            table.add_row(label, group["mode"], group["quality"], str(group["count"]),
                          f"{group['width']}x{group['height']}", f"{group['median_bytes']:,.0f}",
                          f"{group['median_duration_seconds']:.3f}")
    console.print(table)
    console.print("Tabela povzema vse posnetke sej; slikovni izrezi primerjajo samo izbrani par.")
    lines = ["# Primerjava zajemov", f"\nA: {report['session_A']}", f"\nB: {report['session_B']}",
             "\n- overview.png: enaka prikazna širina, različna izvorna kadra.",
             f"- all_images.jpg: do {CONTACT_LIMIT} sličic iz vsake seje za pregled napak.",
             "- aligned_view.png: A poravnan v kader B, označen izbrani detajl (če poravnava uspe).",
             "- detail.png: isto fizično območje; oba izreza z enako interpolacijo, brez ostrenja.",
             "- summary.json: meritve vseh slik, izbrana para, transformacija in morebitna napaka.",
             "\nČas branja video predpomnilnika ni čas prenosa ali ekspozicije. Več pik ali višji",
             "odziv robov ne dokazuje boljše rekonstrukcije. Premikajočega motiva ne primerjaj pixelwise.",
             "Preveri poravnavo na predmetu; globinska scena lahko povzroči lokalne napake."]
    (output / "README.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    return report


def main():
    console.print("Primerjava shranjenih posnetkov. Brez Wi-Fi povezovanja ali krmiljenja drona.")
    console.print("[bold]Izberi set A (priporočeno: photo).[/bold]")
    folder_a = select_capture_folder(PHOTO_DIR)
    if folder_a is None:
        return
    console.print("[bold]Izberi set B (priporočeno: video_frame).[/bold]")
    folder_b = select_capture_folder(PHOTO_DIR)
    if folder_b is None:
        return
    records_a, records_b = read_session(folder_a), read_session(folder_b)
    console.print("Privzeto je izbrana sredinska sličica. Pri videu se izogni poškodovanim začetnim sličicam.")
    row_a = choose_image(records_a, "A")
    if row_a is None:
        return
    row_b = choose_image(records_b, "B")
    if row_b is None:
        return
    output = OUTPUT_ROOT / f"comparison_{datetime.now():%Y%m%d_%H%M%S_%f}"
    save_comparison(records_a, records_b, row_a, row_b, output)
    console.print(f"[bold]Rezultati:[/bold] {output.resolve()}")
    if os.name == "nt" and questionary.confirm("Odpreti mapo z rezultati?", default=True).ask():
        os.startfile(output.resolve())


if __name__ == "__main__":
    try:
        main()
    except (KeyboardInterrupt, EOFError):
        console.print("Primerjava preklicana.")
    except Exception as exc:
        console.print(f"Napaka primerjave: {exc}", style="red")
        raise SystemExit(1)
