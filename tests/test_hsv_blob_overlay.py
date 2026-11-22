"""Candidate display contracts; synthetic values are not physical acceptance."""
import copy
import unittest
import numpy as np
from HSV_blob_grab import selection


def item():
    return dict(label='pink', track_id=7, quality=dict(score=.81, passed=True),
        bbox_xyxy=[180,80,240,130], minimum_rectangle=dict(center_uv=[210,105]),
        candidate_pose=dict(valid=True, position_m=[9,9,9], reason='raw'),
        stable_pose=dict(valid=True, frame_id='color_optical', position_m=[.0123,-.0456,.5021],
            quaternion_xyzw=[.1,.2,.3,.9], jaw_opening_m=.0345))


class OverlayTests(unittest.TestCase):
    def test_text_uses_stable_camera_values_not_raw(self):
        self.assertTrue(hasattr(selection, 'pose_label_lines'), 'missing object-adjacent pose text')
        source=item(); before=copy.deepcopy(source)
        lines=selection.pose_label_lines(source)
        self.assertEqual(lines, ['pink #7 Q=0.81 STABLE', 'color_optical CANDIDATE ONLY',
            'XYZ(m) +0.0123 -0.0456 +0.5021', 'q(x,y,z,w) +0.100 +0.200 +0.300 +0.900', 'width=34.5 mm'])
        self.assertEqual(source,before)


    def test_unconfirmed_and_invalid_never_display_metric_pose(self):
        for raw_valid, reason, state in [(True,'confirming_independent_frames','CONFIRMING'),
                (True,'pose_jump_rejected_reconfirm_required','CONFIRMING'),
                (False,'depth_disabled_or_missing_calibration','UNAVAILABLE'),
                (False,'near_square_short_axis_ambiguous','UNAVAILABLE'),
                (False,'yellow_cylinder_axis_unresolved','UNAVAILABLE'),
                (False,'quality_below_threshold','UNAVAILABLE')]:
            source=item(); source['candidate_pose'].update(valid=raw_valid,reason=reason)
            source['stable_pose'].update(valid=False,reason=reason)  # deliberately retain stale values
            source['temporal']=dict(confirmation_count=1,required_frames=3)
            with self.subTest(reason=reason):
                lines=selection.pose_label_lines(source)
                self.assertIn(state,lines[0])
                self.assertIn(reason,' '.join(lines))
                self.assertNotIn('XYZ', ' '.join(lines))
                self.assertNotIn('width=', ' '.join(lines))
                self.assertNotIn('q(x', ' '.join(lines))
                if raw_valid:
                    self.assertIn('1/3',' '.join(lines))


    def test_layout_is_bounded_adjacent_and_avoids_other_panels(self):
        self.assertTrue(hasattr(selection,'pose_label_layout'), 'missing panel layout')
        for shape, boxes in [((480,640),[[5,5,60,50],[580,420,639,479]]),
                ((720,1280),[[0,0,60,50],[1220,0,1280,60],[0,660,60,720],[1220,660,1280,720]]),
                ((480,640),[[280,180,320,220],[330,190,370,230]]),
                ((80,100),[[80,60,100,80]])]:
            objects=[]
            for box in boxes:
                obj=item(); obj['bbox_xyxy']=box; objects.append(obj)
            panels=selection.pose_label_layout(dict(instances=objects),shape)
            self.assertEqual(len(panels),len(boxes))
            for i,panel in enumerate(panels):
                x0,y0,x1,y1=panel['rect']
                self.assertTrue(0<=x0<x1<=shape[1])
                self.assertTrue(0<=y0<y1<=shape[0])
                for line in panel['lines']:
                    import cv2
                    self.assertLessEqual(cv2.getTextSize(line,0,panel['scale'],1)[0][0]+8,x1-x0)
                self.assertLessEqual(len(panel['lines'])*panel['line_height']+8,y1-y0)
                for other in panels[:i]:
                    a,b,c,d=other['rect']
                    self.assertEqual(max(0,min(x1,c)-max(x0,a))*max(0,min(y1,d)-max(y0,b)),0)
            if len(boxes)==1 and shape[1]>200:
                self.assertLess(abs(panels[0]['rect'][0]-boxes[0][2]),100)

    def test_shared_renderer_draws_the_layout_and_preserves_report(self):
        from test_hsv_blob_depth import scene
        from HSV_blob_grab import GripperHSV
        bgr,depth,cal=scene()
        report,_,_=GripperHSV().process(bgr,depth=depth,calibration=cal)
        before=copy.deepcopy(report)
        self.assertTrue(hasattr(selection,'pose_label_layout'), 'missing shared renderer layout')
        panels=selection.pose_label_layout(report,bgr.shape[:2])
        overlay=selection.render(bgr,report)
        self.assertEqual(report,before)
        x,y,_,_=panels[0]['rect']
        np.testing.assert_array_equal(overlay[y+2,x+2],[20,20,20])
        self.assertTrue(any('UNAVAILABLE' not in text for text in panels[0]['lines']))
        self.assertEqual(selection.pose_label_layout(dict(instances=[]),bgr.shape[:2]),[])


if __name__ == '__main__': unittest.main()
