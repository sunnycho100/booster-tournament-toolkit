"""Replay toolkit checks on the scripted demo replay (btt.replay.synth): every fact asserted is set by the script."""
import json
import math
import os
import shutil
import tempfile
import unittest

from btt.replay import events, frames, heatmap, io, kicks, restarts, synth


class ReplayTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.mkdtemp()
        cls.D = synth.make(os.path.join(cls.tmp, 'demo'))
        cls.R, cls.F = events.analyse(cls.D, 'Home Demo')

    @classmethod
    def tearDownClass(cls):
        shutil.rmtree(cls.tmp)

    def test_load_and_lag(self):
        m, F = io.load(self.D)
        self.assertEqual(len(F), 261)
        self.assertEqual(io.lagfit(F, io.touches(m)), -1.0)
        self.assertEqual(io.side_of(m, '1002'), 'away')
        self.assertAlmostEqual(io.yaw([math.cos(0.5), 0, 0, math.sin(0.5)]), 1.0)

    def test_intent(self):
        m = {'a': (3.0, 0.0)}
        self.assertEqual(kicks.intent((5.0, 0.0), 0.0, 10, m, 1.0)[0], 'shot')
        self.assertEqual(kicks.intent((0.0, 0.0), math.pi / 4, 5, {'a': (3.0, 3.2)}, 1.0), ('pass', 'a'))
        self.assertEqual(kicks.intent((-5.0, 0.0), math.pi / 2, 10, {}, 1.0)[0], 'clearance')
        self.assertEqual(kicks.intent((-5.0, 0.0), math.pi / 2, 10, {}, -1.0)[0], 'other')
        self.assertEqual(kicks.intent((3.0, 0.0), 0.0, 3, {}, 1.0)[0], 'other')     # power-3 push from 4 m

    def test_goal_and_kicks(self):
        R = self.R
        self.assertEqual(R['score'], [1, 0])
        g = [g for g in R['goals'] if g['kind'] == 'goal']
        self.assertEqual(len(g), 1)
        self.assertEqual(g[0]['by'], 'us')
        self.assertEqual(g[0]['scoring_kick']['robot'], 'robot2')
        self.assertEqual(g[0]['scoring_kick']['power'], 8.0)
        self.assertEqual([(k['robot'], k['intent'], k['outcome']) for k in R['kicks']],
                         [('robot1', 'pass', 'teammate'), ('robot2', 'shot', 'goal'), ('robot4', 'other', 'out, throw in lost'),
                          ('robot2', 'pass', 'teammate')])

    def test_passes_and_restarts(self):
        R = self.R
        self.assertEqual([(p['robot'], p['target'], p['received']) for p in R['passes']], [('robot1', 'robot2', True), ('robot2', 'robot1', True)])
        ko = [r for r in R['restarts'] if r['kind'] == 'kickoff' and r['who'] == 'us']
        self.assertEqual(ko[0]['option'], 'W')
        self.assertEqual(ko[0]['out10'], 'goal for')
        ti = [r for r in R['restarts'] if r['kind'] == 'throw in']
        self.assertEqual((ti[0]['who'], ti[0]['taker'], ti[0]['next_touch']['robot'], ti[0]['out5']), ('us', 'robot2', 'robot1', 'kept'))

    def test_outputs(self):
        out = os.path.join(self.tmp, 'ev')
        events.main([self.D, '--us', 'home', '--out', out])
        md = open(os.path.join(out, 'demo.md')).read()
        self.assertIn('## Restarts', md)
        self.assertEqual(os.listdir(os.path.join(out, 'demo_png')), ['000_0m02s95.png'])     # one flag: the goal
        t = restarts.table([f"demo={os.path.join(out, 'demo.json')}"])
        self.assertTrue(any('| demo | kickoff | 1 |' in line for line in t), t)
        lines = frames.lines(self.D, [(0.0, 3.0)])
        self.assertEqual(len(lines), 4)                      # one a second, the first before the kickoff
        self.assertTrue(lines[0].startswith('0:00.0 read'))
        self.assertIn('ball(+7.2,-0.3)', lines[3])           # in the goal

    def test_heatmap(self):
        H, stats, used = heatmap.collect([self.D], 'Away Demo')
        self.assertEqual(used, 1)
        n = sum(stats['our_half']) + sum(stats['their_half'])
        self.assertGreater(n, 0)
        self.assertEqual(n, len(H['our_half']) + len(H['their_half']))

    @unittest.skipUnless(shutil.which('ffmpeg'), 'ffmpeg not installed')
    def test_clip(self):
        from btt.replay import clip
        out = os.path.join(self.tmp, 'c.mp4')
        clip.render(out, [dict(replay=self.D, us='home', start=0.0, end=1.0, title='demo', caption='kickoff')])
        self.assertGreater(os.path.getsize(out), 1000)


if __name__ == '__main__':
    unittest.main()
