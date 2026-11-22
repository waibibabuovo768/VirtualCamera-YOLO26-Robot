import sys
import os
import json
import time
import traceback

import numpy as np
import cv2


MODEL_PATH = os.environ.get("YOLO_MODEL_PATH", r"E:\yolo26\runs\train\train-7\weights\best.pt")
H_TOP_JSON = os.environ.get("YOLO_CALIB_TOP_JSON", r"C:\Users\Administrator\WorkBuddy\2026-11-14-22-28-26\calib\calib_top_result.json")
H_BOTTOM_JSON = os.environ.get("YOLO_CALIB_BOTTOM_JSON", r"C:\Users\Administrator\WorkBuddy\2026-11-14-22-28-26\calib\calib_result.json")

Z_TOP = 0.25
Z_BOTTOM = 0.05
WORKPIECE_HEIGHT = 0.20

CONF_THRESHOLD = 0.25


def load_h(path):
    with open(path, "r", encoding="utf-8") as f:
        data = json.load(f)
    h = np.array(data["homography_pixel_to_world"], dtype=np.float64)
    if h.shape != (3, 3):
        raise ValueError("矩阵形状异常: %s" % (h.shape,))
    return h


def pixel_to_world(pixel_xy, h):
    pts = np.array(pixel_xy, dtype=np.float64).reshape(1, -1, 2)
    out = cv2.perspectiveTransform(pts, h)
    return out.reshape(-1, 2)


def run_inference(image_path):
    start = time.time()

    result = {
        "frame_id": "",
        "image_path": image_path,
        "inference_time": "",
        "detection_count": 0,
        "detections": [],
        "elapsed_seconds": 0.0,
        "status": "no_detection",
    }

    if not os.path.isfile(image_path):
        result["status"] = "error"
        result["error"] = "截图文件不存在: %s" % image_path
        result["elapsed_seconds"] = round(time.time() - start, 4)
        return result

    base = os.path.splitext(os.path.basename(image_path))[0]
    result["frame_id"] = base
    result["inference_time"] = time.strftime("%Y-%m-%dT%H:%M:%S")

    h_top = load_h(H_TOP_JSON)
    h_bottom = load_h(H_BOTTOM_JSON)

    from ultralytics import YOLO
    model = YOLO(MODEL_PATH)
    results = model.predict(
        source=image_path,
        conf=CONF_THRESHOLD,
        verbose=False,
    )

    detections = []
    for r in results:
        boxes = r.boxes
        if boxes is None or len(boxes) == 0:
            continue
        for box in boxes:
            xyxy = box.xyxy[0].cpu().numpy().tolist()
            conf = float(box.conf[0].cpu().numpy())
            cls_id = int(box.cls[0].cpu().numpy())
            cls_name = r.names.get(cls_id, str(cls_id)) if hasattr(r, "names") else str(cls_id)

            x1, y1, x2, y2 = xyxy
            cx = (x1 + x2) / 2.0
            cy = (y1 + y2) / 2.0
            pixel_center = [round(cx, 4), round(cy, 4)]

            top_xy = pixel_to_world([[cx, cy]], h_top)[0]
            top_x = round(float(top_xy[0]), 6)
            top_y = round(float(top_xy[1]), 6)

            bottom_x = top_x
            bottom_y = top_y

            detections.append({
                "class_id": cls_id,
                "class_name": cls_name,
                "confidence": round(conf, 4),
                "bbox_xyxy": [round(v, 2) for v in xyxy],
                "pixel_center": pixel_center,
                "world_bottom_center": {"x": bottom_x, "y": bottom_y, "z": Z_BOTTOM},
                "world_top_center": {"x": top_x, "y": top_y, "z": Z_TOP},
            })

    result["detections"] = detections
    result["detection_count"] = len(detections)
    result["elapsed_seconds"] = round(time.time() - start, 4)
    result["status"] = "ok" if len(detections) > 0 else "no_detection"
    return result


def main():
    if len(sys.argv) < 2:
        print(json.dumps({"status": "error", "error": "缺少截图路径参数"}, ensure_ascii=False))
        sys.exit(2)

    image_path = sys.argv[1]

    try:
        result = run_inference(image_path)
    except Exception as exc:
        result = {
            "frame_id": os.path.splitext(os.path.basename(image_path))[0],
            "image_path": image_path,
            "inference_time": time.strftime("%Y-%m-%dT%H:%M:%S"),
            "detection_count": 0,
            "detections": [],
            "elapsed_seconds": 0.0,
            "status": "error",
            "error": "%s: %s" % (type(exc).__name__, str(exc)),
            "traceback": traceback.format_exc(),
        }

    out_path = os.path.splitext(image_path)[0] + ".json"
    try:
        with open(out_path, "w", encoding="utf-8") as f:
            json.dump(result, f, ensure_ascii=False, indent=2)
    except Exception as wex:
        print(json.dumps(result, ensure_ascii=False, indent=2))
        sys.exit(3)

    print(json.dumps(result, ensure_ascii=False))
    sys.exit(0 if result["status"] in ("ok", "no_detection") else 1)


if __name__ == "__main__":
    main()
