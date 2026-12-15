import unittest
import numpy as np
from door_fusion import projection, combine, matches

class FusionTest(unittest.TestCase):
    target = [60,110,240,200]

    def vote(self,depth,*states):
        predictions = [dict(state=s,box=[] if s=='unknown' else [40,5,255,230]) for s in states]
        return combine(depth,'depth',predictions,[self.target]*len(states))[0]

    def test_vote(self):
        self.assertEqual(self.vote('unknown','open','unknown','open'),'open')
        self.assertEqual(self.vote('unknown','open','unknown'),'unknown')
        self.assertEqual(self.vote('open','closed','closed'),'unknown')
        self.assertEqual(self.vote('ajar','open','open'),'ajar')
        self.assertEqual(self.vote('unknown','closed','closed','open'),'unknown')
        self.assertEqual(self.vote('closed','unknown','unknown'),'closed')
        self.assertEqual(self.vote('unknown','unknown','unknown'),'unknown')

    def test_projection(self):
        xyz = np.array([[-.3,.2,1],[.3,.2,1],[.3,-.2,1],[-.3,-.2,1]])
        intr = (300,300,320,180)
        np.testing.assert_allclose(projection(xyz,intr,(640,360),(320,320)),[80,106.66667,240,213.33333])
        self.assertIsNone(projection(-xyz,intr,(640,360),(320,320)))
        self.assertFalse(matches(self.target,[0,0,75,300]))
        self.assertFalse(matches(None,[0,0,320,320]))
