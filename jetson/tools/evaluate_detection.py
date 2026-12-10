"""Evaluate COCO-format or YOLO-labeled detection datasets on CPU."""

import argparse
from collections import defaultdict
import csv
from datetime import datetime, timezone
from hashlib import file_digest
import json
from pathlib import Path
from uuid import uuid4

import cv2
import matplotlib
import numpy as np
from pycocotools.coco import COCO
from pycocotools.cocoeval import COCOeval
import torch
import ultralytics
import yaml

matplotlib.use("Agg")
from matplotlib import pyplot as plt  # noqa: E402


def digest(path):
    with path.open("rb") as handle:
        return file_digest(handle, "sha256").hexdigest()


def load_dataset(path, split, images):
    if path.suffix.lower() == ".json":
        if images is None:
            raise ValueError("--images is required for COCO JSON")
        return COCO(str(path)), images

    config = yaml.safe_load(path.read_text())
    root = path.parent / config.get("path", ".")
    if not isinstance(config.get(split), str):
        raise ValueError(f"{split!r} must point to a YOLO image directory")
    image_dir = root / config[split]
    label_dir = root / "labels" / image_dir.relative_to(root / "images")
    if not label_dir.is_dir():
        raise ValueError(f"Missing label directory: {label_dir}")
    names = config["names"]
    names = dict(enumerate(names)) if isinstance(names, list) else names
    categories = [{"id": int(key), "name": name} for key, name in names.items()]
    category_ids = {item["id"] for item in categories}
    files = sorted(p for p in image_dir.rglob("*") if p.suffix.lower() in {".jpg", ".jpeg", ".png"})
    records, annotations = [], []
    for image_id, image in enumerate(files, 1):
        pixels = cv2.imread(str(image))
        if pixels is None:
            raise ValueError(f"Cannot read image: {image}")
        height, width = pixels.shape[:2]
        filename = image.relative_to(image_dir)
        records.append(dict(id=image_id, file_name=str(filename), width=width, height=height))
        label = (label_dir / filename).with_suffix(".txt")
        for line in label.read_text().splitlines() if label.exists() else []:
            if not line.strip():
                continue
            cls, x, y, w, h = map(float, line.split())
            if cls not in category_ids or not (0 <= x <= 1 and 0 <= y <= 1 and 0 < w <= 1 and 0 < h <= 1):
                raise ValueError(f"Invalid detection label in {label}: {line}")
            annotations.append(dict(
                id=len(annotations) + 1, image_id=image_id, category_id=int(cls),
                bbox=[(x - w / 2) * width, (y - h / 2) * height, w * width, h * height],
                area=w * width * h * height, iscrowd=0,
            ))
    coco = COCO()
    coco.dataset = dict(images=records, categories=categories, annotations=annotations)
    coco.createIndex()
    return coco, image_dir


def predict(weights, truth, image_dir, args):
    model = ultralytics.YOLO(str(weights), task="detect")
    categories = {item["name"]: item["id"] for item in truth.cats.values()}
    model_names = model.names
    class_ids = {key: categories[name] for key, name in model_names.items() if name in categories}
    missing = categories.keys() - set(model_names.values())
    if missing:
        raise ValueError(f"{weights.name} does not support dataset classes: {sorted(missing)}")
    records = [truth.imgs[key] for key in sorted(truth.imgs)]
    files = [str(image_dir / record["file_name"]) for record in records]
    if not all(Path(name).is_file() for name in files):
        raise ValueError(f"Missing image under {image_dir}")
    options = dict(imgsz=args.imgsz, conf=args.score_floor, iou=args.nms_iou, max_det=args.max_det,
                   device=args.device, batch=1, stream=True, verbose=False)
    newer_runtime = "nms" in ultralytics.cfg.DEFAULT_CFG_DICT
    if newer_runtime:
        options["nms"] = True
    predictions = []
    for record, result in zip(records, model.predict(files, **options), strict=True):
        for x1, y1, x2, y2, score, cls in result.boxes.data.tolist():
            if int(cls) in class_ids:
                predictions.append(dict(
                    image_id=record["id"], category_id=class_ids[int(cls)],
                    bbox=[x1, y1, x2 - x1, y2 - y1], score=score,
                ))
    backend = model.predictor.model
    mode = "end_to_end_no_iou_nms" if getattr(backend, "end2end", False) else "class_aware_iou_nms"
    return predictions, mode


def evaluate(truth, detections, args, *, classwise):
    evaluator = COCOeval(truth, detections, "bbox")
    evaluator.params.areaRng = [[0, 1e10]]
    evaluator.params.areaRngLbl = ["all"]
    evaluator.params.maxDets = [args.max_det]
    evaluator.params.useCats = int(classwise)
    standard = np.round(np.linspace(0.50, 0.95, 10), 2)
    evaluator.params.iouThrs = np.unique(np.append(standard, args.eval_iou)) if classwise else np.array([args.eval_iou])
    evaluator.evaluate()
    return evaluator


def counts(evaluator, confidence, person, eval_iou):
    index = list(evaluator.params.iouThrs).index(eval_iou)
    by_scope = defaultdict(lambda: np.zeros(3, dtype=int))
    for image in filter(None, evaluator.evalImgs):
        kept = (np.asarray(image["dtScores"]) >= confidence) & ~image["dtIgnore"][index]
        matched = image["dtMatches"][index] > 0
        tp = np.count_nonzero(kept & matched)
        fp = np.count_nonzero(kept & ~matched)
        fn = np.count_nonzero(np.asarray(image["gtIgnore"]) == 0) - tp
        by_scope["all"] += (tp, fp, fn)
        if image["category_id"] == person:
            by_scope["person"] += (tp, fp, fn)
    return by_scope


def metric_row(run_id, model, scope, point, confidence, values, eval_iou):
    tp, fp, fn = map(int, values)
    return dict(
        run_id=run_id, model=model, scope=scope, operating_point=point, confidence=confidence,
        eval_iou=eval_iou, tp=tp, fp=fp, fn=fn, support=tp + fn,
        precision=tp / (tp + fp) if tp + fp else None,
        recall=tp / (tp + fn) if tp + fn else None,
        f1=2 * tp / (2 * tp + fp + fn) if tp + fn else None,
    )


def average_precision(evaluator, category):
    precision = evaluator.eval["precision"][:, :, :, 0, 0]
    ious = evaluator.params.iouThrs
    if category is not None:
        precision = precision[:, :, [evaluator.params.catIds.index(category)]]
    ap50 = precision[np.isclose(ious, 0.50)]
    standard = np.round(np.linspace(0.50, 0.95, 10), 2)
    ap = precision[np.isin(ious, standard)]
    return [float(np.mean(values[values >= 0])) if np.any(values >= 0) else None
            for values in (ap50, ap)]


def confusion_matrix(truth, detections, args):
    evaluator = evaluate(truth, detections, args, classwise=False)
    categories = sorted(truth.cats)
    indices = {category: index for index, category in enumerate(categories)}
    background = len(categories)
    matrix = np.zeros((background + 1, background + 1), dtype=int)
    for image in filter(None, evaluator.evalImgs):
        for dt, gt, ignored in zip(image["dtIds"], image["dtMatches"][0], image["dtIgnore"][0], strict=True):
            if not ignored:
                pred = indices[detections.anns[dt]["category_id"]]
                actual = indices[truth.anns[gt]["category_id"]] if gt else background
                matrix[actual, pred] += 1
        for gt, dt, ignored in zip(image["gtIds"], image["gtMatches"][0], image["gtIgnore"], strict=True):
            if not ignored and not dt:
                matrix[indices[truth.anns[gt]["category_id"]], background] += 1
    return matrix, [truth.cats[key]["name"] for key in categories] + ["background"]


def save_confusion(matrix, names, path, title):
    size = max(7, len(names) * 0.18)
    figure, axes = plt.subplots(figsize=(size, size))
    plot = axes.imshow(matrix, cmap="Blues")
    axes.set(xticks=range(len(names)), yticks=range(len(names)), xlabel="Predicted",
             ylabel="Ground truth", title=title)
    axes.set_xticklabels(names, rotation=90, fontsize=6)
    axes.set_yticklabels(names, fontsize=6)
    figure.colorbar(plot, ax=axes, shrink=0.7)
    figure.savefig(path, dpi=130, bbox_inches="tight")
    plt.close(figure)


def save_plots(summary, sweep, path):
    for scope in ("all", "person"):
        figure, axes = plt.subplots(1, 2, figsize=(10, 4), sharey=True)
        for metric, ax in zip(("precision", "recall"), axes, strict=True):
            for model in dict.fromkeys(row["model"] for row in sweep):
                rows = [row for row in sweep if row["scope"] == scope and row["model"] == model]
                ax.plot([row["confidence"] for row in rows], [row[metric] for row in rows], label=model)
            ax.set(xlabel="Confidence", ylabel=metric.capitalize(), ylim=(0, 1.05))
        axes[1].legend()
        figure.savefig(path / f"{scope}_confidence.png", bbox_inches="tight")
        plt.close(figure)

    figure, axes = plt.subplots(1, 2, figsize=(14, 5), sharey=True)
    metrics = ("precision", "recall", "f1", "map50", "map50_95")
    for scope, ax in zip(("all", "person"), axes, strict=True):
        rows = [row for row in summary if row["scope"] == scope and row["operating_point"] == "common"]
        width = 0.8 / len(rows)
        for index, row in enumerate(rows):
            ax.bar(np.arange(len(metrics)) + (index - (len(rows) - 1) / 2) * width,
                   [np.nan if row[key] is None else row[key] for key in metrics], width, label=row["model"])
        ax.set(xticks=range(len(metrics)), xticklabels=metrics, title=scope, ylim=(0, 1.05))
    axes[1].legend()
    figure.savefig(path / "comparison.png", bbox_inches="tight")
    plt.close(figure)


def save_csv(path, rows):
    with path.open("w", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)


def load_predictions(truth, predictions):
    if predictions:
        return truth.loadRes(predictions)
    empty = COCO()
    empty.dataset = dict(images=list(truth.imgs.values()), categories=list(truth.cats.values()), annotations=[])
    empty.createIndex()
    return empty


def named_values(parser, values, convert):
    entries = {}
    for value in values:
        name, separator, raw = value.partition("=")
        if not separator or not name or not raw or name in entries or not all(
            letter.isascii() and (letter.isalnum() or letter in "_-") for letter in name
        ):
            parser.error(f"Expected unique NAME=VALUE: {value}")
        try:
            entries[name] = convert(raw)
        except ValueError:
            parser.error(f"Invalid value: {value}")
    return entries


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data", type=Path, required=True, help="YOLO dataset YAML or COCO annotations JSON")
    parser.add_argument("--images", type=Path, help="Image directory for COCO JSON")
    parser.add_argument("--split", default="val")
    parser.add_argument("--device", choices=["cpu"], default="cpu")
    parser.add_argument("--model", action="append", required=True, metavar="NAME=WEIGHTS")
    parser.add_argument("--baseline", default="yolo11n")
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--imgsz", type=int, default=640)
    parser.add_argument("--threads", type=int, default=4)
    parser.add_argument("--score-floor", type=float, default=0.001)
    parser.add_argument("--confidence", type=float, default=0.25)
    parser.add_argument("--operating-point", action="append", default=[], metavar="NAME=CONF",
                        help="Model-specific confidence selected on separate validation data")
    parser.add_argument("--eval-iou", type=float, default=0.50)
    parser.add_argument("--nms-iou", type=float, default=0.70)
    parser.add_argument("--max-det", type=int, default=100)
    args = parser.parse_args()
    models = named_values(parser, args.model, lambda value: Path(value).expanduser().resolve(strict=True))
    operating = named_values(parser, args.operating_point, float)
    if not 0 < args.score_floor <= args.confidence <= 1 or not all(
        args.score_floor <= value <= 1 for value in operating.values()
    ):
        parser.error("Confidence values must be between score floor (>0) and 1")
    if not 0 < args.eval_iou <= 1 or not 0 < args.nms_iou <= 1:
        parser.error("IoU thresholds must be in (0, 1]")
    if min(args.imgsz, args.threads, args.max_det) < 1 or operating.keys() - models.keys():
        parser.error("Image size, threads and max detections must be positive; operating points need a model")
    torch.set_num_threads(args.threads)
    data = args.data.expanduser().resolve(strict=True)
    truth, image_dir = load_dataset(data, args.split, args.images.expanduser() if args.images else None)
    if not truth.imgs or not truth.anns:
        parser.error("Evaluation requires images and ground-truth annotations")
    person = next((key for key, item in truth.cats.items() if item["name"] == "person"), None)

    run_id = f"{datetime.now(timezone.utc):%Y%m%dT%H%M%SZ}-{uuid4().hex[:8]}"
    output = args.output / run_id
    output.mkdir(parents=True, exist_ok=False)
    (output / "plots").mkdir()
    (output / "predictions").mkdir()
    config = dict(vars(args), run_id=run_id, status="incomplete", models={}, image_dir=str(image_dir),
                  data_sha256=digest(data), image_count=len(truth.imgs),
                  annotation_count=len(truth.anns),
                  evaluation_backend="pycocotools",
                  torch=torch.__version__, ultralytics=ultralytics.__version__)
    config_path = output / "run_config.json"
    config_path.write_text(json.dumps(config, default=str, indent=2))
    summary, sweep = [], []
    grid = sorted({args.score_floor, args.confidence, *operating.values(), *np.round(np.linspace(0.05, 1, 20), 2)})
    for name, weights in models.items():
        predictions, mode = predict(weights, truth, image_dir, args)
        config["models"][name] = dict(weights=str(weights), sha256=digest(weights), postprocess=mode,
                                      effective_nms_iou=args.nms_iou if mode == "class_aware_iou_nms" else None)
        (output / "predictions" / f"{name}.json").write_text(json.dumps(predictions))
        evaluator = evaluate(truth, load_predictions(truth, predictions), args, classwise=True)
        evaluator.accumulate()
        points = [("common", args.confidence)]
        if name in operating:
            points.append(("model_specific", operating[name]))
        for point, confidence in points:
            values = counts(evaluator, confidence, person, args.eval_iou)
            for scope, category in (("all", None), ("person", person)):
                row = metric_row(run_id, name, scope, point, confidence, values[scope], args.eval_iou)
                ap50, ap = average_precision(evaluator, category) if scope == "all" or category is not None else (None, None)
                summary.append(dict(row, map50=ap50, map50_95=ap))
        for confidence in (value for value in grid if value >= args.score_floor):
            values = counts(evaluator, confidence, person, args.eval_iou)
            sweep.extend(metric_row(run_id, name, scope, "sweep", confidence, values[scope], args.eval_iou)
                         for scope in ("all", "person"))

        filtered = [row for row in predictions if row["score"] >= args.confidence]
        matrix, names = confusion_matrix(truth, load_predictions(truth, filtered), args)
        denominators = matrix.sum(axis=1, keepdims=True)
        normalized = np.divide(matrix, denominators, out=np.zeros_like(matrix, dtype=float), where=denominators != 0)
        caption = f"{name} | confidence {args.confidence:g} | IoU {args.eval_iou:g}"
        save_confusion(matrix, names, output / "plots" / f"{name}_confusion.png", caption)
        save_confusion(normalized, names, output / "plots" / f"{name}_confusion_normalized.png", caption)
        config_path.write_text(json.dumps(config, default=str, indent=2))

    save_csv(output / "metrics.csv", summary)
    save_csv(output / "confidence_sweep.csv", sweep)
    save_plots(summary, sweep, output / "plots")
    config["status"] = "complete"
    config_path.write_text(json.dumps(config, default=str, indent=2))
    print(f"Results: {output}")


if __name__ == "__main__":
    main()
