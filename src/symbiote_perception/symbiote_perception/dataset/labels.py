"""YOLO labels, the split into train/val/test, and the class balance."""

import random

# YOLO class numbers. In Gazebo each class has the label number + 1, because 0 is the background.
CLASSES = ('earth_red', 'earth_blue', 'sky', 'mustika', 'building_spot')
SMALLEST = 12           # pixels; a smaller box is not labelled
VISIBLE = 0.25          # share of the full box that must show the object
SPLITS = (('train', 0.7), ('val', 0.2), ('test', 0.1))


def area(box):
    """Return the area of a box (x0, y0, x1, y1), in pixels."""
    return max(0, box[2] - box[0]) * max(0, box[3] - box[1])


def yolo_line(cls, box, width, height):
    """Return a YOLO label line for a box in pixels, cut at the picture's edge."""
    x0, y0 = max(box[0], 0), max(box[1], 0)
    x1, y1 = min(box[2], width), min(box[3], height)
    w, h = x1 - x0, y1 - y0
    if w < SMALLEST or h < SMALLEST:
        return None
    return (f'{cls} {(x0 + x1) / 2 / width:.6f} {(y0 + y1) / 2 / height:.6f} '
            f'{w / width:.6f} {h / height:.6f}')


def visible_enough(class_pixels, full_box):
    """Whether enough of an object can be seen, compared with its full box."""
    return area(full_box) > 0 and class_pixels >= VISIBLE * area(full_box)


def _inside(inner, outer, tolerance=2):
    return (inner[0] >= outer[0] - tolerance and inner[1] >= outer[1] - tolerance and
            inner[2] <= outer[2] + tolerance and inner[3] <= outer[3] + tolerance)


def boxes(visible, full, count):
    """
    Return (class, box) for the objects that are visible enough.

    visible and full are (Gazebo label, box) from the two box cameras. count(label, box) returns
    the number of pixels of that label inside the box. When two objects of one class overlap, the
    pixels of both are counted.
    """
    result = []
    for label, box in visible:
        if not 1 <= label <= len(CLASSES):
            continue
        around = [b for lab, b in full if lab == label and _inside(box, b)]
        whole = min(around, key=area) if around else box
        if visible_enough(count(label, box), whole):
            result.append((label - 1, box))
    return result


def split_of(scene, seed):
    """Return the split of a scene: train, val or test."""
    draw = random.Random(seed * 1_000_003 + scene).random()
    for name, share in SPLITS:
        if draw < share:
            return name
        draw -= share
    return SPLITS[-1][0]


def balance(label_files):
    """Count objects per class, and pictures without objects."""
    count = dict.fromkeys(CLASSES, 0)
    count['empty_pictures'] = 0
    for path in label_files:
        rows = [row for row in path.read_text().splitlines() if row.strip()]
        if not rows:
            count['empty_pictures'] += 1
        for row in rows:
            count[CLASSES[int(row.split()[0])]] += 1
    return count
