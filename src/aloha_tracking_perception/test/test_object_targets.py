from aloha_tracking_perception.object_targets import TARGET_LABELS, target_class_ids
import pytest


def test_coco_drinkware_classes():
    names = {2: 'car', 6: 'train', 7: 'truck', 39: 'bottle', 40: 'wine glass', 41: 'cup'}
    assert TARGET_LABELS == ('cup', 'wine glass')
    assert set(target_class_ids(names)) == {40, 41}


def test_ids_come_from_model_labels_rather_than_assumed_coco_order():
    assert target_class_ids(['cup', 'person', 'wine glass']) == [0, 2]


def test_missing_class_is_explicit():
    with pytest.raises(ValueError, match='wine glass'):
        target_class_ids({0: 'cup'})
