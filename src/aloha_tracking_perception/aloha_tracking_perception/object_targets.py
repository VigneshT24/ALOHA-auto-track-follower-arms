"""Object classes shared by YOLO inference and the arm target router."""
TARGET_LABELS = ('cup', 'wine glass')


def target_class_ids(names):
    entries = names.items() if isinstance(names, dict) else enumerate(names)
    mapping = {label: int(index) for index, label in entries}
    missing = [label for label in TARGET_LABELS if label not in mapping]
    if missing:
        raise ValueError('YOLO model lacks required classes: ' + ', '.join(missing))
    return [mapping[label] for label in TARGET_LABELS]
