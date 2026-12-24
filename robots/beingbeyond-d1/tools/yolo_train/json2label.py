#!/usr/bin/env python3
"""
LabelMe JSON → YOLO OBB labels + train/val split.

Usage:
    python tools/yolo_train/json2label.py

Input:  tools/yolo_train/dataset/raw/*.jpg + *.json  (LabelMe polygon annotations)
Output: tools/yolo_train/dataset/
         images/train/  images/val/
         labels/train/  labels/val/    (YOLO OBB format)
         labels_preview/               (annotation visualisation)

Note: the order of CLASS_NAMES is the class index and must exactly match names in data.yaml.
"""
import json, os, shutil, sys
import cv2, numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(HERE, "dataset", "raw")
OUT = os.path.join(HERE, "dataset")
CLASS_NAMES = ["red_cube", "blue_cube", "green_cube", "yellow_cube"]
TRAIN_RATIO = 0.8


def labelme_to_obb(img_path, json_path, label_dir, preview_dir):
    with open(json_path) as f:
        data = json.load(f)
    shapes = data.get("shapes", [])
    w, h = data["imageWidth"], data["imageHeight"]
    scale = np.array([[w, h]], dtype=float)

    lines = []
    for s in shapes:
        name = s["label"]
        if name not in CLASS_NAMES:
            print(f"  ⚠ unknown class '{name}': {json_path}")
            continue
        cid = CLASS_NAMES.index(name)
        pts = np.array(s["points"], dtype=np.float32)
        rect = cv2.minAreaRect(pts)
        box = cv2.boxPoints(rect) / scale
        flat = box.reshape(-1)
        lines.append(f"{cid} " + " ".join(f"{v:.6f}" for v in flat) + "\n")

    if not lines:
        return False

    base = os.path.splitext(os.path.basename(json_path))[0]
    with open(os.path.join(label_dir, base + ".txt"), "w") as f:
        f.writelines(lines)

    # preview image
    img = cv2.imread(img_path)
    if img is not None:
        h, w = img.shape[:2]
        for line in lines:
            parts = line.strip().split()
            cid = int(parts[0])
            xy = np.array([float(v) for v in parts[1:]]).reshape(-1, 2)
            pts = (xy * [w, h]).astype(np.int32)
            cv2.polylines(img, [pts], True, (0, 255, 255), 2)
            cv2.putText(img, CLASS_NAMES[cid], tuple(pts[0]),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (36, 255, 12), 2)
        cv2.imwrite(os.path.join(preview_dir, base + ".jpg"), img)

    return True


def main():
    if not os.path.isdir(SRC):
        print(f"❌ {SRC} does not exist")
        sys.exit(1)

    imgs = sorted(f for f in os.listdir(SRC)
                  if os.path.splitext(f)[1].lower() in {".png", ".jpg", ".jpeg"})
    paired = [f for f in imgs if os.path.exists(
        os.path.join(SRC, os.path.splitext(f)[0] + ".json"))]

    missing = len(imgs) - len(paired)
    print(f"images: {len(imgs)}  labelled: {len(paired)}" +
          (f"  missing JSON: {missing}" if missing else ""))
    if not paired:
        print("❌ no labelled images found")
        sys.exit(1)

    tmp = os.path.join(OUT, "labels_tmp")
    prev = os.path.join(OUT, "labels_preview")
    for d in [tmp, prev]:
        if os.path.exists(d): shutil.rmtree(d)
        os.makedirs(d)

    ok = 0
    for f in paired:
        base = os.path.splitext(f)[0]
        if labelme_to_obb(os.path.join(SRC, f), os.path.join(SRC, base + ".json"), tmp, prev):
            ok += 1
    print(f"converted: {ok}/{len(paired)}")

    # split train/val
    rng = np.random.RandomState(42)
    idx = rng.permutation(len(paired))
    n = int(len(paired) * TRAIN_RATIO)

    for split, sel in [("train", idx[:n]), ("val", idx[n:])]:
        img_d = os.path.join(OUT, "images", split)
        lbl_d = os.path.join(OUT, "labels", split)
        for d in [img_d, lbl_d]:
            if os.path.exists(d): shutil.rmtree(d)
            os.makedirs(d)
        for i in sel:
            f = paired[i]
            base = os.path.splitext(f)[0]
            shutil.copy2(os.path.join(SRC, f), os.path.join(img_d, f))
            src_l = os.path.join(tmp, base + ".txt")
            if os.path.exists(src_l):
                shutil.move(src_l, os.path.join(lbl_d, base + ".txt"))

    shutil.rmtree(tmp)
    print(f"✅ train: {n}  val: {len(paired)-n}")
    print(f"   {OUT}/images/  +  {OUT}/labels/")
    print(f"   preview: {prev}/")


if __name__ == "__main__":
    main()
