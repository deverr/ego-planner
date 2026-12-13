import unittest
from score import closest, gates, cKDTree, np

class ScoreTest(unittest.TestCase):
    def test_mid_segment_collision(self):
        tree = cKDTree([[0,0,0]])
        d, endpoints = closest(tree,np.array([[-1,0,0],[1,0,0]]))
        self.assertEqual(d,0.)
        self.assertTrue(np.all(endpoints==1))

    def test_matches_brute_force(self):
        rng = np.random.default_rng(193)
        for _ in range(20):
            p = rng.normal(size=(10,3))
            p[1] = p[0]
            pts = rng.normal(size=(100,3))
            best = np.inf
            for a,b in zip(p[:-1],p[1:]):
                v = b-a
                s = np.clip((pts-a)@v/max(1e-30,v@v),0,1)
                best = min(best,np.linalg.norm(pts-a-s[:,None]*v,axis=1).min())
            self.assertAlmostEqual(closest(cKDTree(pts),p)[0],best)

    def test_must_fly_circuit_in_order(self):
        p=np.array([[-15,0,1],[0,15,1],[15,0,1],[0,-15,1],[-15,0,1]])
        self.assertTrue(gates(p))
        self.assertFalse(gates(p[::-1]))
        self.assertFalse(gates(p[[0,-1]]))

if __name__=='__main__':
    unittest.main()
