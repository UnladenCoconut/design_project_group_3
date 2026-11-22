"""2D geometry fixtures are synthetic, not measured grasp poses."""
import importlib.util
import unittest

import cv2
import numpy as np


class RectangleTests(unittest.TestCase):
    def test_default_process_returns_all_seven_targets_and_yellow_only_on_request(self):
        from HSV_blob_grab import GripperHSV, TARGET_CLASSES
        colours = [('pink',[165,80,180]),('purple',[120,150,100]),
                   ('green_cuboid',[65,160,100]),('blue',[105,220,180]),
                   ('red',[0,180,180]),('orange',[10,210,170]),('yellow',[28,220,180])]
        hsv = np.zeros((160,840,3),np.uint8)
        for index, (_,value) in enumerate(colours):
            hsv[40:90,20+index*120:110+index*120] = value
        image = cv2.cvtColor(hsv,cv2.COLOR_HSV2BGR)
        runner = GripperHSV()
        report,masks,_ = runner.process(image)
        self.assertEqual(report['target_label'],'all')
        self.assertEqual(report['target_classes'],TARGET_CLASSES)
        self.assertEqual({item['label'] for item in report['instances']},{name for name,_ in colours[:-1]})
        self.assertEqual(len(masks),6)
        self.assertTrue(report['selection_required'])
        self.assertFalse(report['grasp_pose_valid'])
        for item in report['instances']:
            self.assertEqual(item['target_label'],item['label'])
            self.assertEqual(item['shape'],'bar')
            self.assertTrue(item['closing_direction']['available'])
        report,_,_ = runner.process(image,colors=['yellow'])
        item, = report['instances']
        self.assertIn('yellow_cylinder_axis_unresolved',item['closing_direction']['reasons'])
        self.assertFalse(item['closing_direction']['available'])
        filtered,_,_ = runner.process(image,label='red')
        self.assertEqual([item['label'] for item in filtered['instances']],['red'])

    def test_cli_without_label_uses_all_on_real_image(self):
        import json,subprocess,sys,tempfile
        from pathlib import Path
        root=Path(__file__).resolve().parents[1]
        with tempfile.TemporaryDirectory() as directory:
            result=subprocess.run([sys.executable,'-m','HSV_blob_grab',
                '--rgb',str(root/'samples/red_2/rgb.png'),'--output',str(Path(directory)/'result')],
                cwd=root,capture_output=True,text=True)
            self.assertEqual(result.returncode,0,result.stderr)
            report=json.loads(result.stdout)
            self.assertEqual(report['target_label'],'all')
            self.assertIn('red',{item['label'] for item in report['instances']})

    def test_subpackage_is_in_distribution(self):
        from pathlib import Path
        import tomllib
        root = Path(__file__).resolve().parents[1]
        settings = tomllib.loads((root/'pyproject.toml').read_text())
        self.assertIn('HSV_blob_grab',settings['tool']['setuptools']['packages'])

    def test_cli_writes_real_yellow_result_without_claiming_grasp_direction(self):
        import json
        import subprocess
        import sys
        import tempfile
        from pathlib import Path
        root = Path(__file__).resolve().parents[1]
        image = Path('/home/student/robot_system_project/data/blocks_split_val50_redmerged_v1/images/train/yellow_001.png')
        if not image.is_file():
            self.skipTest('Local yellow training image absent (only on the lab desktop)')
        with tempfile.TemporaryDirectory() as tmp:
            output = Path(tmp)/'result'
            command = [sys.executable,'-m','HSV_blob_grab',
                       '--rgb',str(image),'--label','yellow','--output',str(output)]
            completed = subprocess.run(command,cwd=root,capture_output=True,text=True)
            self.assertEqual(completed.returncode,0,completed.stderr)
            report = json.loads(completed.stdout)
            self.assertEqual(json.loads((output/'result.json').read_text()),report)
            self.assertTrue(report['instances'])
            self.assertFalse(report['grasp_pose_valid'])
            for item in report['instances']:
                self.assertTrue(item['minimum_rectangle']['valid'])
                self.assertGreater(item['minimum_rectangle']['short_side_px'],0)
                self.assertFalse(item['closing_direction']['available'])
                self.assertIn('yellow_cylinder_axis_unresolved',item['closing_direction']['reasons'])
                self.assertTrue((output/item['mask_path']).is_file())
            self.assertIsNotNone(cv2.imread(str(output/'overlay.png')))
            again = subprocess.run(command,cwd=root,capture_output=True,text=True)
            self.assertNotEqual(again.returncode,0,'Must refuse output overwrite')

    def test_roi_returns_global_coordinates_and_reuses_hsv(self):
        import HSV_blob_grab as HSV_blob_grab
        self.assertTrue(hasattr(HSV_blob_grab,'GripperHSV'), 'Missing GripperHSV frontend')
        hsv = np.zeros((300,400,3),np.uint8)
        hsv[100:141,140:241] = [0,180,180]
        hsv[10:40,10:80] = [0,180,180]  # Excluded by the target ROI.
        bgr = cv2.cvtColor(hsv,cv2.COLOR_HSV2BGR)
        runner = HSV_blob_grab.GripperHSV()
        report,masks,overlay = runner.process(bgr,label='red',roi=[100,60,300,240])
        self.assertEqual(len(report['instances']),1)
        self.assertEqual(report['segmentation_backend'],'HSV_blob_grab')
        self.assertFalse(report['grasp_pose_valid'])
        self.assertEqual(report['roi_xyxy'],[100,60,300,240])
        item = report['instances'][0]
        rect = item['minimum_rectangle']
        np.testing.assert_allclose(rect['center_uv'],[190,120])
        self.assertAlmostEqual(rect['short_side_px'],40)
        self.assertAlmostEqual(rect['long_side_px'],100)
        self.assertTrue(item['closing_direction']['available'])
        self.assertTrue(item['closing_direction']['candidate_only'])
        self.assertEqual(masks[0].shape,bgr.shape[:2])
        self.assertEqual(int(masks[0][15,15]),0)
        self.assertEqual(overlay.shape,bgr.shape)

    def test_rotated_short_axis_does_not_follow_opencv_width_angle_swaps(self):
        from HSV_blob_grab import minimum_rectangle
        for angle in (-80,-45,-5,0,25,85):
            with self.subTest(angle=angle):
                mask = np.zeros((240,240),np.uint8)
                box = cv2.boxPoints(((120,120),(100,40),angle))
                cv2.fillConvexPoly(mask,np.rint(box).astype(np.int32),255)
                result = minimum_rectangle(mask)
                self.assertTrue(result['valid'])
                self.assertLess(abs(result['short_side_px']-40),3)
                expected = (angle+90)%180
                error = abs((result['short_axis_angle_deg']-expected+90)%180-90)
                self.assertLess(error,2)
                self.assertAlmostEqual(float(np.linalg.norm(result['short_axis_unit_uv'])),1)

    def test_empty_degenerate_and_nonbinary_masks(self):
        from HSV_blob_grab import minimum_rectangle
        for mask in (np.zeros((30,30),np.uint8),np.zeros((0,0),np.uint8)):
            self.assertFalse(minimum_rectangle(mask)['valid'])
        line = np.zeros((30,30),np.uint8)
        line[10,2:20] = 255
        self.assertEqual(minimum_rectangle(line)['reason'],'degenerate_rectangle')
        for mask in (np.full((10,10),2),np.zeros((2,2,3)),np.full((2,2),np.nan)):
            with self.subTest(shape=mask.shape),self.assertRaises(ValueError):
                minimum_rectangle(mask)

    def test_square_border_and_missing_target_do_not_make_a_grasp_claim(self):
        from HSV_blob_grab import GripperHSV
        runner = GripperHSV()
        hsv = np.zeros((200,240,3),np.uint8)
        hsv[60:111,80:131] = [0,180,180]
        bgr = cv2.cvtColor(hsv,cv2.COLOR_HSV2BGR)
        report,_,_ = runner.process(bgr,label='red')
        item = report['instances'][0]
        # A square top is graspable across either side: available, 90-degree symmetric.
        self.assertEqual(item['shape'],'square')
        self.assertEqual(item['symmetry_deg'],90.)
        self.assertTrue(item['closing_direction']['available'])
        report,_,_ = runner.process(bgr,label='red',roi=[80,50,200,160])
        item = report['instances'][0]
        self.assertIn('component_touches_roi_border',item['closing_direction']['reasons'])
        report,masks,_ = runner.process(bgr,label='yellow')
        self.assertEqual(report['instances'],[])
        self.assertEqual(masks,[])
        self.assertEqual(report['reason'],'no_matching_hsv_component')
        for roi in ([0,0,0,1],[-1,0,10,10],[0,0,300,300],[0.,0,10,10]):
            with self.subTest(roi=roi),self.assertRaises(ValueError):
                runner.process(bgr,label='red',roi=roi)
        with self.assertRaises(ValueError):
            runner.process(bgr,label='red_2')
        with self.assertRaises(ValueError):
            runner.process(None,label='red')
        for ratio in (1,0,float('nan'),True):
            with self.subTest(ratio=ratio),self.assertRaises(ValueError):
                GripperHSV(min_aspect_ratio=ratio)

    def test_green_is_split_by_top_view_shape_and_colors_list_filters(self):
        from HSV_blob_grab import GripperHSV
        hsv = np.zeros((240,420,3),np.uint8)
        cv2.rectangle(hsv,(30,60),(110,140),(66,140,90),-1)      # green square top
        cv2.circle(hsv,(220,100),45,(66,140,90),-1)              # green round top
        cv2.rectangle(hsv,(290,60),(400,100),(1,190,140),-1)     # red bar
        bgr = cv2.cvtColor(hsv,cv2.COLOR_HSV2BGR)
        runner = GripperHSV()
        report,_,_ = runner.process(bgr,colors=['all'])
        got = {i['label']:(i['shape'],i['symmetry_deg'],i['color']) for i in report['instances']}
        self.assertEqual(got,{'green_cuboid':('square',90.,'green'),
                              'green_cylinder':('round',0.,'green'),'red':('bar',180.,'red')})
        report,_,_ = runner.process(bgr,colors=['red','green_cylinder'])
        self.assertEqual(sorted(i['label'] for i in report['instances']),['green_cylinder','red'])
        self.assertEqual(report['hsv_colors'],['green','red'])
        report,_,_ = runner.process(bgr,colors=['pink'])
        self.assertEqual(report['instances'],[])
        with self.assertRaises(ValueError):
            runner.process(bgr,colors=['black'])
        with self.assertRaises(ValueError):
            runner.process(bgr,colors=[])
        for ratio in (0.7,1.0,True):
            with self.subTest(ratio=ratio),self.assertRaises(ValueError):
                GripperHSV(square_fill_ratio=ratio)

    def test_multiple_targets_are_not_silently_replaced_with_largest(self):
        from HSV_blob_grab import GripperHSV
        hsv = np.zeros((220,320,3),np.uint8)
        hsv[40:81,30:131] = [0,180,180]
        hsv[140:181,180:281] = [0,180,180]
        report,masks,_ = GripperHSV().process(cv2.cvtColor(hsv,cv2.COLOR_HSV2BGR),label='red')
        self.assertEqual(report['candidate_count'],2)
        self.assertTrue(report['selection_required'])
        self.assertEqual(len(masks),2)

    def test_no_torch_import(self):
        import subprocess,sys
        result = subprocess.run([sys.executable,'-c',
            'import sys; from HSV_blob_grab import GripperHSV; '
            'runner=GripperHSV(); assert "torch" not in sys.modules; assert "ultralytics" not in sys.modules'],
            capture_output=True,text=True)
        self.assertEqual(result.returncode,0,result.stderr)

    def test_short_edges_and_closing_segment_have_short_length(self):
        self.assertIsNotNone(importlib.util.find_spec('HSV_blob_grab'))
        from HSV_blob_grab import minimum_rectangle
        mask = np.zeros((120,180),np.uint8)
        mask[30:71,40:141] = 255
        result = minimum_rectangle(mask)
        self.assertTrue(result['valid'])
        np.testing.assert_allclose(result['center_uv'],[90,50])
        self.assertAlmostEqual(result['short_side_px'],40)
        self.assertAlmostEqual(result['long_side_px'],100)
        for edge in result['short_edges_uv']:
            self.assertAlmostEqual(float(np.linalg.norm(np.diff(edge,axis=0))),40)
        segment = np.array(result['short_axis_segment_uv'])
        self.assertAlmostEqual(float(np.linalg.norm(segment[1]-segment[0])),40)
        np.testing.assert_allclose(result['short_axis_unit_uv'],[0,1],atol=1e-6)
        self.assertAlmostEqual(result['short_axis_angle_deg'],90)
        midpoints = np.array(result['short_edge_midpoints_uv'])
        self.assertAlmostEqual(float(np.linalg.norm(midpoints[1]-midpoints[0])),100)
