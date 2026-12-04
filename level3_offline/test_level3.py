import unittest
import math
import level3 as l

class Level3Tests(unittest.TestCase):
    def test_reorder_when_cost_changes(self):
        old={('start','B'):2,('start','C'):4,('B','C'):4,('C','B'):4}
        new={**old,('start','B'):8}
        self.assertEqual(l.optimize(['B','C'],old),['B','C'])
        self.assertEqual(l.optimize(['B','C'],new),['C','B'])
        self.assertEqual(l.length(['B','C'],new),12)
        self.assertEqual(l.length(['C','B'],new),8)
    def test_map_experiments(self):
        for start in [(0,0),(10,0)]:
            initial,updated,retain,reorder,before,after,*_=l.scenario(start,(5.5,1))
            self.assertTrue(math.isfinite(retain))
            self.assertTrue(math.isfinite(reorder))
            self.assertLessEqual(reorder,retain+1e-9)
            self.assertEqual(set(updated),set(initial[1:]))
            self.assertNotIn(initial[0],updated)
    def test_path_cells(self):
        g=l.grid((5.5,1))
        cost,path=l.astar(g,l.POINTS['center_aisle'],l.POINTS['north_row_middle'])
        self.assertTrue(math.isfinite(cost))
        self.assertTrue(all(not g[l.cell(p)] for p in path))
if __name__=='__main__':unittest.main(verbosity=2)
