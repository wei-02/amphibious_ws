import math
import unittest

from amphibious_control.navigation_core import CommandMux, FlatGrid, track_path
from amphibious_control.mission_core import SegmentRunner, validate_segments


class MuxTests(unittest.TestCase):
    def test_auto_requires_lease_and_fresh_command(self):
        mux = CommandMux()
        mux.receive('auto', 1, 1, 0.1, 0)
        self.assertIsNone(mux.select(1.1, 1.1)[0])
        mux.auto_permission = (True, 1.1)
        self.assertIsNone(mux.select(1.1, 1.1)[0])
        mux.receive('auto', 1.11, 1.11, 0.1, 0)
        self.assertEqual(mux.select(1.2, 1.2)[1], 'auto')
        self.assertIsNone(mux.select(1.5, 1.5)[0])

    def test_manual_zero_overrides_auto_and_old_auto_is_not_replayed(self):
        mux = CommandMux()
        mux.auto_permission = (True, 1)
        mux.receive('auto', 1, 1, 0.1, 0)
        mux.receive('manual', 1.1, 1.1, 0, 0)
        command, source = mux.select(1.2, 1.2)
        self.assertEqual(source, 'manual')
        self.assertEqual(command[2:], (0, 0))
        mux.auto_permission = (True, 2.2)
        self.assertIsNone(mux.select(2.2, 2.2)[0])

    def test_invalid_update_clears_previous_command(self):
        mux = CommandMux()
        mux.receive('manual', 1, 1, 0.1, 0)
        mux.receive('manual', 1.1, 1.1, math.nan, 0)
        self.assertIsNone(mux.select(1.2, 1.2)[0])

    def test_stale_future_invalid_and_clock_reset(self):
        mux = CommandMux()
        self.assertFalse(mux.receive('auto', 1, 1, math.nan, 0))
        mux.auto_permission = (True, 1)
        mux.receive('auto', 1, 2, 0.1, 0)
        self.assertIsNone(mux.select(1.1, 1.1)[0])
        mux.receive('manual', 1.2, 1.2, 0.1, 0)
        mux.select(1.3, 1.3)
        self.assertIsNone(mux.select(1.4, 0.2)[0])


class GridTests(unittest.TestCase):
    def setUp(self):
        self.grid = FlatGrid(resolution=0.1, size=4, radius=0.15, floor_z=0)
        points = [(x * 0.1 + 0.05, y * 0.1 + 0.05, 0) for x in range(-18, 18) for y in range(-18, 18)]
        self.grid.observe(points, 1)
        self.free = self.grid.navigable(1)

    def test_unknown_support_is_not_free(self):
        grid = FlatGrid()
        self.assertEqual(grid.navigable(1), set())
        self.assertEqual(grid.plan((0, 0), (1, 0), set()), [])

    def test_straight_path_and_tracker(self):
        path = self.grid.plan((0, 0), (1, 0), self.free)
        self.assertTrue(path)
        linear, angular, arrived = track_path((0, 0), 0, path, self.grid, self.free)
        self.assertGreater(linear, 0)
        self.assertLessEqual(abs(angular), 0.4)
        self.assertFalse(arrived)

    def test_obstacle_is_inflated_and_path_detours(self):
        self.grid.observe([(0.5, 0, 0.2)], 1)
        free = self.grid.navigable(1)
        self.assertNotIn(self.grid.cell((0.5, 0)), free)
        self.assertNotIn(self.grid.cell((0.4, 0)), free)
        path = self.grid.plan((0, 0), (1, 0), free)
        self.assertTrue(path)
        self.assertFalse(self.grid.segment_clear((0, 0), (1, 0), free))
        self.assertGreater(max(abs(point[1]) for point in path), 0.15)

    def test_hole_or_wall_cannot_be_crossed(self):
        self.grid.support = {cell: stamp for cell, stamp in self.grid.support.items() if abs(self.grid.center(cell)[0] - 0.5) > 0.2}
        self.assertEqual(self.grid.plan((0, 0), (1, 0), self.grid.navigable(1)), [])

    def test_diagonal_corner_cutting_is_rejected(self):
        first = self.grid.cell((0, 0))
        last = (first[0] + 1, first[1] + 1)
        self.assertEqual(self.grid.plan(self.grid.center(first), self.grid.center(last), {first, last}), [])

    def test_observation_expiry_and_future_stamp(self):
        self.assertEqual(self.grid.navigable(32), set())
        self.assertEqual(self.grid.navigable(0), set())

    def test_turn_and_arrival_are_stopped(self):
        path = self.grid.plan((0, 0), (1, 0), self.free)
        linear, angular, arrived = track_path((0, 0), math.pi, path, self.grid, self.free)
        self.assertEqual(linear, 0)
        self.assertFalse(arrived)
        self.assertEqual(track_path((1, 0), 0, path, self.grid, self.free), (0, 0, True))

    def test_blocked_segment_and_invalid_pose_stop(self):
        path = [(0, 0), (1, 0)]
        self.assertEqual(track_path((0, 0), 0, path, self.grid, set()), (0, 0, False))
        self.assertEqual(track_path((math.nan, 0), 0, path, self.grid, self.free), (0, 0, False))

    def test_invalid_configuration(self):
        for changes in (dict(resolution=0), dict(size=1000), dict(floor_z=math.nan), dict(obstacle_min=0.01)):
            with self.assertRaises(ValueError):
                FlatGrid(**changes)


class MissionTests(unittest.TestCase):
    def document(self, segments):
        return dict(frame='camera_init', segments=segments)

    def test_ground_only_and_explicit_start(self):
        segments = validate_segments(self.document([dict(type='ground', target=[1, 0])]))
        runner = SegmentRunner(segments)
        self.assertEqual(runner.state, 'IDLE')
        runner.start(1)
        token = runner.token
        self.assertFalse(runner.advance(2, token - 1))
        self.assertTrue(runner.advance(2, token))
        self.assertEqual(runner.state, 'SUCCEEDED')

    def test_full_segment_order_and_no_stale_completion(self):
        source = [dict(type='ground', target=[0.5, 0]), dict(type='takeoff'),
                  dict(type='air', target=[1, 0, 1]), dict(type='land'), dict(type='ground', target=[2, 0])]
        with self.assertRaises(ValueError):
            validate_segments(self.document(source))
        runner = SegmentRunner(validate_segments(self.document(source), True))
        runner.start(1)
        for index in range(5):
            self.assertEqual(runner.index, index)
            token = runner.token
            runner.advance(index + 2, token)
            self.assertFalse(runner.advance(index + 2, token))
        self.assertEqual(runner.state, 'SUCCEEDED')

    def test_invalid_sequences(self):
        cases = [[dict(type='air', target=[1, 0, 1])], [dict(type='ground', target=[0, 0]), dict(type='takeoff')],
                 [dict(type='ground', target=[0, 0]), dict(type='land')],
                 [dict(type='ground', target=[0, 0]), dict(type='takeoff'), dict(type='land')]]
        for source in cases:
            with self.assertRaises(ValueError):
                validate_segments(self.document(source), True)

    def test_invalid_coordinates_frame_and_timeout(self):
        for target in ([math.nan, 0], [1], [True, 0], [9, 0]):
            with self.assertRaises(ValueError):
                validate_segments(self.document([dict(type='ground', target=target)]))
        with self.assertRaises(ValueError):
            validate_segments(dict(frame='map', segments=[dict(type='ground', target=[0, 0])]))
        with self.assertRaises(ValueError):
            validate_segments(self.document([dict(type='ground', target=[0, 0], timeout=-1)]))

    def test_timeout_and_abort_latch_no_auto_restart(self):
        runner = SegmentRunner(validate_segments(self.document([dict(type='ground', target=[1, 0], timeout=5)])))
        runner.start(1)
        runner.check_timeout(7)
        self.assertEqual(runner.state, 'FAULT')
        self.assertFalse(runner.advance(8, runner.token))
        runner.start(9)
        runner.fail('operator abort')
        self.assertIsNone(runner.current)
