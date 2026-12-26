"""Independent tests for V3 measurement; optional vision numpy dependency."""
import sys, unittest
from pathlib import Path
from types import SimpleNamespace
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'src/rc_vision'))
try:
    import numpy as np
except ImportError:
    np=None
if np is not None:
    from rc_vision.oakd_measurement import best_box, box_depth_m, pixel_to_camera

@unittest.skipUnless(np is not None,'vision numpy not installed')
class OakdMeasurementTests(unittest.TestCase):
    def test_class_and_confidence(self):
        boxes=[SimpleNamespace(cls=np.array([i]),conf=np.array([c]),xyxy=np.array([[1,2,3,4]])) for i,c in [(0,.99),(1,.5),(1,.8)]]
        result=SimpleNamespace(names={0:'other',1:'rc_car'},boxes=boxes)
        self.assertEqual(best_box(result,'rc_car',.6),(1,2,3,4,.8))
        self.assertIsNone(best_box(result,'rc_car',.9))
    def test_depth_median_and_invalid(self):
        d=np.ones((100,100),np.float32)*1.5; d[50,50]=0
        self.assertEqual(box_depth_m(d,(20,20,80,80),.3,.2,5.),1.5)
        d[:]=0; d[48:52,48:52]=1.5
        self.assertIsNone(box_depth_m(d,(20,20,80,80),.3,.2,5.))
    def test_pixel_to_camera(self):
        self.assertEqual(pixel_to_camera(420,140,2.,[[500,0,320],[0,500,240],[0,0,1]]),(.4,-.4,2.))
