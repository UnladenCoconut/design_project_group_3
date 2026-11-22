"""Seven-colour HSV schema (v2) used by HSV_blob_grab; independent of YOLO class IDs."""
import json
from pathlib import Path
import tempfile
import unittest

import cv2
import numpy as np
import yaml

LABELS = ['pink','purple','green','blue','red','orange','yellow']


class SevenColorsTests(unittest.TestCase):
    def test_green_names_and_orange_select_the_expected_targets(self):
        from HSV_blob_grab import GripperHSV
        hsv=np.zeros((160,240,3),np.uint8)
        hsv[40:110,40:130]=[65,160,100]          # green bar -> green_cuboid
        bgr=cv2.cvtColor(hsv,cv2.COLOR_HSV2BGR)
        runner=GripperHSV()
        for colors in (['green'],['green_1'],['green_cuboid'],['all']):
            report,masks,_=runner.process(bgr,colors=colors)
            self.assertEqual(len(masks),1,colors)
            self.assertEqual(report['instances'][0]['label'],'green_cuboid')
            self.assertEqual(report['instances'][0]['color'],'green')
        report,masks,_=runner.process(bgr,colors=['green_cylinder'])
        self.assertEqual(masks,[])
        hsv[40:110,40:130]=[10,210,170]
        report,masks,_=runner.process(cv2.cvtColor(hsv,cv2.COLOR_HSV2BGR),label='orange')
        self.assertEqual(len(masks),1)
        self.assertEqual(report['instances'][0]['label'],'orange')

    def test_default_config_classifies_seven_colours_with_exclusive_masks(self):
        from HSV_blob_grab.hsv import HSVSegmenter, HSV_CLASSES, HSV_PALETTE
        hues=[[165,85,166],[142,48,93],[66,140,60],[107,210,62],[1,190,118],[9,213,163],[23,213,136]]
        hsv=np.zeros((140,560,3),np.uint8)
        for i,colour in enumerate(hues):
            hsv[45:115,10+i*80:70+i*80]=colour
        runner=HSVSegmenter()
        self.assertEqual(runner.class_labels,LABELS)
        self.assertEqual(HSV_CLASSES,LABELS)
        self.assertEqual(set(HSV_PALETTE),set(LABELS))
        items=runner._segment(cv2.cvtColor(hsv,cv2.COLOR_HSV2BGR))
        self.assertEqual([i['label'] for i in items],LABELS)
        self.assertLessEqual(np.stack([i['mask'] for i in items]).astype(bool).sum(axis=0).max(),1)
        self.assertNotIn('class_candidates',items[2])

    def test_v2_keeps_seven_separate_labels_and_ids(self):
        from HSV_blob_grab.hsv import HSVSegmenter
        settings = dict(version=2,opencv_hsv=True,min_area_px=20,morphology_kernel=1,
            classes=[dict(id=i,label=label,ranges=[dict(lower=[i*20,150,80],upper=[i*20+10,255,255])])
                     for i,label in enumerate(LABELS)])
        hsv = np.zeros((100,400,3),np.uint8)
        for i in range(7):
            hsv[35:80,10+i*55:45+i*55] = [i*20+5,220,180]
        with tempfile.TemporaryDirectory() as tmp:
            p=Path(tmp)/'hsv.yaml';p.write_text(yaml.safe_dump(settings))
            items=HSVSegmenter(p)._segment(cv2.cvtColor(hsv,cv2.COLOR_HSV2BGR))
        self.assertEqual([i['label'] for i in items],LABELS)
        self.assertEqual([i['class_id'] for i in items],list(range(7)))
        self.assertTrue(all(i['confidence'] is None for i in items))


if __name__ == '__main__':
    unittest.main()
