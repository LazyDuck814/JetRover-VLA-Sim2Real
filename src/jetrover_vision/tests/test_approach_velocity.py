import ast
import json
import math
import sys
import time
from pathlib import Path
from types import SimpleNamespace
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import unittest
from approach_status import GraspConfirmation, PostStopFrames, RealApproach, adapt_status, within_center_band, frame_stamp_ns
from approach_velocity import TurnRest, depth_approach_speed, ramp_velocity, stopping_speed, turn_approach_speed


class RampTests(unittest.TestCase):
    def test_sim_first_quiet_sample_and_current_image_resume_without_timer(self):
        rest = TurnRest(hold_ns=0, quiet_ns=0, clock_slop_ns=50_000_000)
        rest.start(1_000_000_000)
        rest.observe(1_010_000_000, .12)
        self.assertIsNone(rest.settled_at(1_010_000_000))
        rest.observe(1_020_000_000, .01)
        frames = PostStopFrames(0.)
        frames.stop(rest.settled_at(1_020_000_000))
        self.assertFalse(frames.accepts(dict(stamp=dict(sec=1, nanosec=10_000_000))))
        self.assertTrue(frames.accepts(dict(stamp=dict(sec=1, nanosec=20_000_000))))

    def test_turn_rest_needs_zero_hold_and_fresh_quiet_imu(self):
        rest = TurnRest()
        rest.start(1_000_000_000)
        rest.observe(990_000_000, 0.)
        self.assertIsNone(rest.settled_at(1_200_000_000))
        for t in range(1_000_000_000, 1_450_000_000, 50_000_000):
            rest.observe(t, .01)
        self.assertIsNone(rest.settled_at(1_440_000_000))
        rest.observe(1_450_000_000, .01)
        self.assertEqual(rest.settled_at(1_450_000_000), 1_450_000_000)
        rest.observe(1_500_000_000, .026)
        self.assertIsNone(rest.settled_at(1_500_000_000))
        for t in range(1_550_000_000, 1_800_000_000, 50_000_000):
            rest.observe(t, .01)
        self.assertEqual(rest.settled_at(1_750_000_000), 1_750_000_000)
        self.assertIsNone(rest.settled_at(1_950_000_000))
        rest.observe(1_950_000_000, .01)
        self.assertIsNone(rest.settled_at(1_950_000_000))

    def publisher(self, args):
        source = Path(__file__).resolve().parents[1] / 'scripts' / 'align_target.py'
        tree = ast.parse(source.read_text(encoding='utf-8'))
        publisher = next(node for node in tree.body if isinstance(node, ast.ClassDef)
                         and node.name == 'SmoothPublisher')
        namespace = {'math': math, 'ramp_velocity': ramp_velocity,
                     'GraspConfirmation': GraspConfirmation,
                     'Twist': lambda: SimpleNamespace(linear=SimpleNamespace(x=0.),
                                                     angular=SimpleNamespace(z=0.))}
        exec(compile(ast.Module(body=[publisher], type_ignores=[]), str(source), 'exec'), namespace)
        stamp = SimpleNamespace(nanoseconds=0)
        clock = SimpleNamespace(now=lambda: stamp)
        node = SimpleNamespace(get_clock=lambda: clock, create_timer=lambda *_: None)
        velocity = namespace['SmoothPublisher'](node, SimpleNamespace(publish=lambda _: None), args)
        return velocity, stamp

    def test_brief_loss_cannot_replenish_the_last_forward_command(self):
        args = SimpleNamespace(velocity_mode='direct', distance_reference='camera',
                               linear_accel=1., direct_turn_accel=10., forward_speed=.3)
        for remaining in (.20, .007):
            velocity, clock = self.publisher(args)
            clock.nanoseconds = 100_000_000
            velocity.last_sim = .1
            velocity.limit_camera_travel(remaining, clock.nanoseconds, True)
            velocity.current = velocity.target = (.3 if remaining > .15 else .025, 0.)
            self.assertTrue(velocity.coast_on_loss())
            travel = 0.
            for step in range(100):
                velocity.coast_on_loss()
                if remaining > .15 and step < 16:
                    self.assertEqual(velocity.current, (.3, 0.))
                travel += velocity.current[0] * .02
                clock.nanoseconds += 20_000_000
                velocity.tick()
            self.assertGreater(travel, 0.)
            self.assertLessEqual(travel, min(.15, remaining) + .0005)
            if remaining > .15:
                self.assertGreater(travel, .14)
            self.assertEqual(velocity.current, (0., 0.))
            self.assertFalse(velocity.coast_on_loss())
            velocity.limit_camera_travel(.01, clock.nanoseconds, True)
            self.assertAlmostEqual(velocity.forward_remaining, .01)

    def test_camera_drive_and_turn_switch_through_zero(self):
        args = SimpleNamespace(velocity_mode='direct', distance_reference='camera',
                               linear_accel=1., direct_turn_accel=10., use_sim_time='true')
        velocity, clock = self.publisher(args)
        sent = []
        velocity.publisher.publish = lambda msg: sent.append((msg.linear.x, msg.angular.z))
        for v, w in [(.3, 0.), (0., .65), (.3, 0.), (0., -.65)]:
            for _ in range(40):
                velocity.publish(SimpleNamespace(linear=SimpleNamespace(x=v), angular=SimpleNamespace(z=w)))
                clock.nanoseconds += 20_000_000
                velocity.tick()
            self.assertEqual(sent[-1], (v, w))
        self.assertTrue(all(v * w == 0. for v, w in sent))
        self.assertTrue(all(v * new_w == w * new_v == 0.
                            for (v, w), (new_v, new_w) in zip(sent, sent[1:])))

    def test_real_visual_turn_brakes_to_zero_before_switching_direction(self):
        args = SimpleNamespace(velocity_mode='direct', distance_reference='camera', linear_accel=.2)
        velocity, stamp = self.publisher(args)

        def tick():
            stamp.nanoseconds += 20_000_000
            velocity.tick()

        def twist(linear, angular):
            return SimpleNamespace(linear=SimpleNamespace(x=linear), angular=SimpleNamespace(z=angular))

        velocity.publish(twist(0., .12))
        tick()
        self.assertAlmostEqual(velocity.current[1], .012)
        for _ in range(15):
            tick()
        self.assertEqual(velocity.current, (0., .12))
        velocity.publish(twist(.06, 0.))
        tick()
        self.assertAlmostEqual(velocity.current[1], .108)
        velocity.publish(twist(.06, -.12))
        for _ in range(15):
            tick()
        self.assertEqual(velocity.current, (0., 0.))
        self.assertLessEqual(abs(velocity.turn_stopped_ns - (stamp.nanoseconds - 120_000_000)), 20_000_000)
        velocity.publish(twist(0., -.12))
        tick()
        self.assertAlmostEqual(velocity.current[1], -.012)
        velocity.hard_stop()
        self.assertEqual(velocity.current, (0., 0.))
        self.assertEqual(velocity.turn_stopped_ns, stamp.nanoseconds)

        velocity.publish(twist(.06, 0.))
        tick()
        self.assertAlmostEqual(velocity.current[0], .004)
        for _ in range(15):
            tick()
        self.assertEqual(velocity.current, (.06, 0.))
        velocity.publish(twist(.015, 0.))
        tick()
        self.assertAlmostEqual(velocity.current[0], .056)
        for _ in range(15):
            tick()
        self.assertEqual(velocity.current, (.015, 0.))
        velocity.publish(twist(0., -.12))
        tick()
        self.assertAlmostEqual(velocity.current[0], .011)
        self.assertIsNone(velocity.forward_stopped_ns)
        velocity.publish(twist(.06, 0.))
        for _ in range(3):
            tick()
        self.assertEqual(velocity.current, (0., 0.))
        self.assertEqual(velocity.target, (0., 0.))
        self.assertEqual(velocity.forward_stopped_ns, stamp.nanoseconds)
        velocity.publish(twist(0., 1.8))
        velocity.hard_stop()

        # A delayed or repeated 301.25 mm depth frame must not renew forward travel.
        args.linear_accel = 1.
        depth_ns = stamp.nanoseconds
        travelled = 0.
        for _ in range(25):
            velocity.limit_camera_travel(.30125 - .296, depth_ns)
            velocity.publish(twist(.02, 0.))
            tick()
            travelled += velocity.current[0] * .02
        self.assertGreater(travelled, .004)
        self.assertLessEqual(travelled, .00565)
        self.assertEqual(velocity.current, (0., 0.))
        velocity.limit_camera_travel(.002, stamp.nanoseconds)
        velocity.publish(twist(.02, 0.))
        tick()
        self.assertGreater(velocity.current[0], 0.)

        velocity.hard_stop()
        depth_ns = stamp.nanoseconds
        travel = 0.
        for _ in range(150):
            velocity.limit_camera_travel(.31871578 - .296, depth_ns, True)
            velocity.publish(twist(.043, 0.))
            tick()
            self.assertGreaterEqual(velocity.current[0], 0.)
            self.assertLessEqual(velocity.current[0], .0341)
            travel += velocity.current[0] * .02
        self.assertGreater(travel, .022)
        self.assertLessEqual(travel, .022716)
        self.assertEqual(velocity.current, (0., 0.))
        velocity.hard_stop()
        args.forward_speed = .30
        velocity.limit_camera_travel(.020, stamp.nanoseconds, True)
        self.assertAlmostEqual(velocity.camera_speed(.30), .030)
        velocity.current = (.02, 0.)
        stamp.nanoseconds += 150_000_000
        velocity.limit_camera_travel(.010, stamp.nanoseconds - 50_000_000, True)
        self.assertAlmostEqual(velocity.forward_remaining, .005)
        self.assertAlmostEqual(velocity.camera_speed(.30), .025)
        velocity.limit_camera_travel(0., stamp.nanoseconds, True)
        self.assertEqual(velocity.current, (0., 0.))
        self.assertEqual(velocity.camera_speed(.30), 0.)

        # 10 Hz Depth, 60 ms delivery delay, one control tick of actuator lag.
        depth = .336
        samples = []
        for step in range(250):
            samples.append((depth, stamp.nanoseconds))
            if step % 5 == 3:
                measured, captured = samples[-4]
                left = measured - .296
                velocity.limit_camera_travel(left, captured, True)
                velocity.publish(twist(velocity.camera_speed(.30), 0.))
            depth -= velocity.current[0] * .02
            tick()
            self.assertGreaterEqual(velocity.current[0], 0.)
        self.assertEqual(velocity.current, (0., 0.))
        self.assertTrue(.295 <= depth <= .296, depth)
    def test_final_turn_does_not_reenable_forward_on_depth_jitter(self):
        args = SimpleNamespace(velocity_mode='direct', distance_reference='camera', linear_accel=1.,
                               direct_turn_accel=10., min_turn_speed=.65, align_turn_speed=.85,
                               turn_speed=1.8, center_margin=.008, drive_center_margin=.045,
                               forward_speed=.30)
        velocity, clock = self.publisher(args)
        clock.nanoseconds = 100_000_000
        velocity.last_sim = .1
        velocity.current = (.045, 0.)
        velocity.limit_camera_travel(.029484, clock.nanoseconds, True, False)
        velocity.publish(SimpleNamespace(linear=SimpleNamespace(x=0.), angular=SimpleNamespace(z=.79)))
        for _ in range(3):
            clock.nanoseconds += 20_000_000
            velocity.tick()
        self.assertAlmostEqual(velocity.forward_remaining, .029484 - .0015)
        velocity.limit_camera_travel(.0301, clock.nanoseconds, True, False)
        self.assertAlmostEqual(velocity.forward_remaining, .029484 - .0015)
        self.assertEqual(velocity.current[0], 0.)

    def test_direct_approach_requires_quiet_yaw_and_new_frame_before_straight(self):
        source = Path(__file__).resolve().parents[1] / 'scripts' / 'align_target.py'
        tree = ast.parse(source.read_text(encoding='utf-8'))
        adapter = next(node for node in tree.body if isinstance(node, ast.ClassDef)
                       and node.name == 'Adapter')
        namespace = dict(Node=object, json=json, time=time, String=SimpleNamespace,
                         Parameter=lambda *args, **kwargs: None, adapt_status=adapt_status, frame_stamp_ns=frame_stamp_ns,
                         within_center_band=within_center_band, turn_approach_speed=turn_approach_speed,
                         depth_approach_speed=depth_approach_speed)
        exec(compile(ast.Module(body=[adapter], type_ignores=[]), str(source), 'exec'), namespace)
        clock = SimpleNamespace(nanoseconds=1_000_000_000)
        stamp = lambda t: dict(sec=t // 1_000_000_000, nanosec=t % 1_000_000_000)
        commands = []
        node = object.__new__(namespace['Adapter'])
        node.projected_bin = lambda: None
        node.get_clock = lambda: SimpleNamespace(now=lambda: clock)
        node.controller = SimpleNamespace(status_callback=lambda msg: commands.append(json.loads(msg.data)),
                                          set_parameters=lambda _: None)
        node.args = SimpleNamespace(distance_reference='camera', distance=.296, center_margin=.02, velocity_mode='direct',
                                    base_frame='base_link', camera_depth_offset=0., turn_speed=.16,
                                    align_turn_speed=.12, forward_speed=.06, slowdown_distance=.06)
        node.velocity = SimpleNamespace(target=(0., 0.), current=(0., 0.), turn_stopped_ns=clock.nanoseconds,
                                        limit_camera_travel=lambda *_: None, camera_speed=lambda speed: speed,
                                        forward_stopped_ns=None, braking_turn=False, braking_forward=False)
        node.range_memory, node.turn_rest, node.post_stop_frames = RealApproach(), TurnRest(), PostStopFrames()
        node.straight, node.reached, node.wrist, node.last = False, False, None, None
        node.confirmation = None
        node.start_turn_rest()

        def observe(t, yaw):
            clock.nanoseconds = t
            node.turn_rest.observe(t, yaw)

        def image(t):
            return SimpleNamespace(data=json.dumps(dict(found=True, stale=False, width=640, height=360,
                box=[310, 100, 330, 120], stamp=stamp(t), depth_valid=True, target_xyz_camera=[0., 0., .4])))

        for t in range(1_000_000_000, 1_550_000_000, 50_000_000):
            observe(t, .04)
        node.callback(image(clock.nanoseconds))
        self.assertEqual(commands, [])
        for t in range(1_550_000_000, 1_950_000_000, 50_000_000):
            observe(t, .01)
        node.callback(image(1_899_999_999))
        self.assertEqual(commands, [])
        node.callback(image(1_900_000_000))
        self.assertEqual([cmd['direction'] for cmd in commands], ['center'])

        node.post_stop_frames = PostStopFrames(0.)
        node.args.center_margin = .008
        node.args.drive_center_margin = .045
        node.args.turn_speed, node.args.align_turn_speed, node.args.min_turn_speed = 1.8, .85, .65
        node.controller.now = lambda: clock.nanoseconds * 1e-9
        node.args.velocity_mode = 'direct'
        node.wrist = SimpleNamespace(feedback=None)
        node.update_wrist = lambda result, aligned: dict(result, wrist_ready=True)
        node.confirmation = GraspConfirmation()
        node.controller.stop = lambda: commands.append('stop')
        def stop_at_depth():
            node.velocity.current = node.velocity.target = (0., 0.)
        node.velocity.hard_stop = stop_at_depth
        node.args.distance = .297
        mock_velocity = node.velocity
        node.args.linear_accel = 1.
        node.velocity, sim_clock = self.publisher(node.args)
        sim_clock.nanoseconds = clock.nanoseconds
        node.velocity.last_sim = clock.nanoseconds * 1e-9
        node.velocity.current = node.velocity.target = (.06, 0.)
        node.callback(image(clock.nanoseconds))
        self.assertAlmostEqual(node.velocity.forward_remaining, .103)
        for source in ('lost', 'depth_track', 'lost'):
            clock.nanoseconds += 20_000_000
            sim_clock.nanoseconds = clock.nanoseconds
            node.velocity.tick()
            packet = json.loads(image(clock.nanoseconds).data)
            packet.update(found=source != 'lost', source=source)
            node.callback(SimpleNamespace(data=json.dumps(packet)))
            self.assertGreater(node.velocity.target[0], 0.)
            self.assertLessEqual(node.velocity.forward_remaining, .1031)
            if source == 'depth_track':
                self.assertEqual(node.velocity.forward_depth_ns, clock.nanoseconds)
        clock.nanoseconds += 20_000_000
        sim_clock.nanoseconds = clock.nanoseconds
        packet = json.loads(image(clock.nanoseconds).data)
        packet.update(target_xyz_camera=[0., 0., .391], depth_stamp_ns=clock.nanoseconds)
        node.callback(SimpleNamespace(data=json.dumps(packet)))
        self.assertAlmostEqual(node.velocity.forward_remaining, .094)
        node.velocity = mock_velocity
        node.straight = False
        node.confirmation = GraspConfirmation()
        for x, depth in [(293, .365), (293, .32648441195), (293, .3271), (305, .2924)]:
            clock.nanoseconds += 100_000_000
            t = clock.nanoseconds
            frame = json.loads(image(t).data)
            frame.update(box=[x-10, 100, x+10, 120], depth_stamp_ns=t, target_xyz_camera=[0., 0., depth])
            node.callback(SimpleNamespace(data=json.dumps(frame)))
            self.assertEqual(node.velocity.current[0], 0.)
            self.assertEqual(node.velocity.target[0], 0.)
            if depth < .294:
                self.assertEqual(node.velocity.target[1], 0.)
                self.assertIsNone(node.confirmation.close_view)
            else:
                self.assertEqual(commands[-1]['direction'], 'left')
                self.assertGreater(node.velocity.turn_limit, 0.)
            self.assertFalse(node.reached)
        node.velocity.current = node.velocity.target = (.025, 0.)
        for depth in (.2755156755, .277452737, .277452737):
            clock.nanoseconds += 100_000_000
            t = clock.nanoseconds
            frame = json.loads(image(t).data)
            frame.update(box=[286, 100, 306, 120], depth_stamp_ns=t, target_xyz_camera=[0., 0., depth])
            node.callback(SimpleNamespace(data=json.dumps(frame)))
            self.assertEqual(node.velocity.current, (0., 0.))
            self.assertEqual(node.velocity.target, (0., 0.))
            self.assertFalse(node.reached)
            self.assertIsNone(node.confirmation.close_view)
        self.assertEqual(node.confirmation.overshoot, .277452737)
        node.confirmation = GraspConfirmation()
        node.args.distance = .296

        node.velocity.current = node.velocity.target = (.0375, 0.)
        for offset, x, done in [(1, 306, False), (2, 315, False), (3, 320, True), (4, 325, True), (5, 320, True)]:
            t = clock.nanoseconds + offset
            frame = json.loads(image(t).data)
            depth = [.296, .29968, .296, .2959, .294][offset-1]
            frame.update(box=[x-10, 100, x+10, 120], depth_stamp_ns=t, target_xyz_camera=[0., 0., depth])
            node.callback(SimpleNamespace(data=json.dumps(frame)))
            self.assertEqual(node.velocity.current, (0., 0.))
            self.assertEqual(node.reached, done)
        node.velocity.current = node.velocity.target = (.0375, 0.)
        node.straight = True
        node.velocity.brake_forward = lambda: setattr(node.velocity, 'target', (0., 0.))
        frame.update(box=[304, 100, 324, 120], target_xyz_camera=[0., 0., .30125])
        node.callback(SimpleNamespace(data=json.dumps(frame)))
        self.assertEqual(node.velocity.target, (0., 0.))
        self.assertFalse(node.reached)
        node.velocity.current = (0., 0.)
        node.wrist = SimpleNamespace(feedback=(t, 1.1938), goal=1.1938, settled_ns=t,
                                     fresh_feedback=lambda _: True, TOLERANCE_RAD=.012)
        node.velocity.hard_stop = lambda: setattr(node.velocity, 'target', (0., 0.))
        frame.update(box=[337, 300, 357, 359], target_xyz_camera=[0., 0., .296])
        node.callback(SimpleNamespace(data=json.dumps(frame)))
        self.assertFalse(node.reached)
        self.assertIsNone(node.confirmation.close_view)
        frame.update(box=[310, 300, 330, 359])
        node.callback(SimpleNamespace(data=json.dumps(frame)))
        node.velocity.target = (0., -.55)
        for step, expected in [(1, False), (1, False), (2, True)]:
            clock.nanoseconds = t + step * 100_000_000
            missing = dict(found=False, stale=False, stamp=stamp(clock.nanoseconds))
            node.callback(SimpleNamespace(data=json.dumps(missing)))
            self.assertEqual(node.velocity.target, (0., 0.))
            self.assertEqual(node.reached, expected)
        self.assertTrue(node.occluded_grasp)
        clock.nanoseconds += 200_000_000
        node.wrist = node.confirmation = None
        node.args.distance_reference = 'base'
        node.args.velocity_mode = 'direct'
        node.args.target_x = node.args.distance = .33
        node.args.base_tolerance = .012
        node.bin_close_stamp = 0
        node.args.use_sim_time = 'true'
        node.args.require_live_depth = True
        packet = json.loads(image(clock.nanoseconds).data)
        packet.update(base_frame='base_link', base_valid=True, target_xyz_camera=[0., 0., .27])
        for x, y, direction, reached in [(.40, .04, 'left', False), (.35, .0, 'center', False),
                                         (.329, .0, 'center', True)]:
            packet['target_xyz_base'] = [x, y, -.04]
            node.callback(SimpleNamespace(data=json.dumps(packet)))
            self.assertEqual(commands[-1]['direction'], direction)
            self.assertEqual(node.reached, reached)

        node.velocity.current = (0., .5)
        packet['target_xyz_base'] = [.327, .01157, 0.]
        node.callback(SimpleNamespace(data=json.dumps(packet)))
        self.assertEqual(commands[-1]['direction'], 'left')
        self.assertFalse(node.reached)
        node.velocity.current = (0., 0.)

        def stop():
            node.velocity.target = node.velocity.current = (0., 0.)

        node.velocity.hard_stop = stop
        def measure(x, age=0, y=0.):
            clock.nanoseconds += 200_000_000
            packet.update(stamp=stamp(clock.nanoseconds), depth_stamp_ns=clock.nanoseconds - age,
                          target_xyz_base=[x, y, -.04])
            node.callback(SimpleNamespace(data=json.dumps(packet)))

        node.velocity.current = (.02, 0.)
        measure(.314)
        self.assertEqual(node.velocity.current, (0., 0.))
        self.assertTrue(node.reached)
        measure(.2141)
        self.assertTrue(node.reached)
        self.assertEqual(node.bin_last_pose, (.2141, 0.))
        node.args.target_x = .25
        node.reached = False
        packet['align_only'] = True
        for front in (.32, .257):
            measure(front)
            self.assertFalse(node.reached)
            self.assertEqual(node.velocity.target, (0., 0.))
        del packet['align_only']
        for front in (.260, .257, .256):
            measure(front)
            self.assertTrue(node.reached)
            self.assertEqual(node.bin_last_pose, (front, 0.))
            self.assertEqual(node.velocity.target, (0., 0.))
        measure(.32)
        clock.nanoseconds += 100_000_000
        missing = dict(found=False, stale=False, stamp=stamp(clock.nanoseconds))
        node.callback(SimpleNamespace(data=json.dumps(missing)))
        self.assertFalse(node.reached)
        self.assertEqual(node.velocity.target, (0., 0.))

        namespace.update(Time=type('Time', (), {
            '__init__': lambda self, **kw: None, 'from_msg': staticmethod(lambda s: s)}),
            Twist=lambda: SimpleNamespace(linear=SimpleNamespace()))
        del node.projected_bin
        shift = SimpleNamespace(x=-.05, y=0.)
        transform = SimpleNamespace(translation=shift, rotation=SimpleNamespace(w=1., x=0., y=0., z=0.))
        node.bin_tf = SimpleNamespace(lookup_transform_full=lambda *args: SimpleNamespace(
            header=SimpleNamespace(stamp=clock), transform=transform))
        node.args.crawl_speed = .02
        node.controller.now = lambda: clock.nanoseconds * 1e-9
        node.velocity.publish = lambda cmd: setattr(node.velocity, 'target', (cmd.linear.x, 0.))
        # Replay a centered depth track moving away while the chassis advances.
        node.bin_odom_active = False
        node.bin_close_stamp = 0
        measure(.47462085, y=.0029)
        anchor = node.bin_close_stamp
        packet['source'] = 'depth_track'
        for distance, travel in ((.36042988, .114), (.37247578, .160)):
            shift.x = -travel
            measure(distance, y=.0054)
            self.assertEqual(node.bin_close_stamp, anchor)
            self.assertEqual(node.bin_last_pose, (.47462085, .0029))
            self.assertTrue(node.bin_odom_active)
        # Reappearing YOLO must not restart travel from a farther point.
        del packet['source']
        shift.x = -.180
        measure(.37247578, y=.0054)
        self.assertEqual(node.bin_close_stamp, anchor)
        self.assertTrue(node.bin_odom_active)
        shift.x = -.215
        node.bin_odom_tick()
        self.assertTrue(node.reached)
        self.assertAlmostEqual(node.bin_last_pose[0], .25962085)
        self.assertEqual(node.velocity.target, (0., 0.))
        shift.x = 0.
        measure(.35)
        missing.update(stamp=stamp(clock.nanoseconds))
        node.callback(SimpleNamespace(data=json.dumps(missing)))
        self.assertTrue(node.bin_odom_active)
        measure(.257)
        self.assertTrue(node.reached)
        self.assertFalse(node.bin_odom_active)
        self.assertEqual(node.velocity.target, (0., 0.))
        for front, stop in [(.32, .25), (.30, .256), (.28, .257), (.261, .260)]:
            shift.x = 0.
            measure(front)
            clock.nanoseconds += 100_000_000
            missing.update(stamp=stamp(clock.nanoseconds))
            node.callback(SimpleNamespace(data=json.dumps(missing)))
            self.assertGreater(node.velocity.target[0], 0.)
            self.assertFalse(node.reached)
            shift.x = stop - front
            node.bin_odom_tick()
            self.assertTrue(node.reached)
            self.assertAlmostEqual(node.bin_last_pose[0], stop)
            self.assertEqual(node.velocity.target, (0., 0.))
        shift.x = 0.
        measure(.44, y=-.009)
        anchor = node.bin_close_stamp
        shift.x = -.0147
        measure(.4253, y=-.01328)
        self.assertEqual(node.bin_close_stamp, anchor)
        self.assertGreater(node.velocity.target[0], 0.)
        missing.update(stamp=stamp(clock.nanoseconds + 100_000_000))
        node.callback(SimpleNamespace(data=json.dumps(missing)))
        self.assertGreater(node.velocity.target[0], 0.)
        shift.x = -.19
        node.bin_odom_tick()
        self.assertTrue(node.reached)
        self.assertAlmostEqual(node.bin_last_pose[0], .25)
        shift.x, shift.y = -.015, .02
        measure(.30)
        clock.nanoseconds += 100_000_000
        missing.update(stamp=stamp(clock.nanoseconds))
        node.callback(SimpleNamespace(data=json.dumps(missing)))
        self.assertFalse(node.reached)
        self.assertEqual(node.velocity.target, (0., 0.))

    def test_turn_speed_decreases_towards_horizontal_center(self):
        for error, expected in ((.14, .16), (.09, .14), (.06, .12), (.04, .09), (.02, 0.)):
            self.assertAlmostEqual(turn_approach_speed(error, .02, .16, .12), expected)

    def test_isaac_turn_holds_minimum_until_centered(self):
        self.assertEqual(turn_approach_speed(.02, .02, 1., .38, .28), 0.)
        self.assertEqual(turn_approach_speed(.021, .02, 1., .38, .28), .28)
        self.assertAlmostEqual(turn_approach_speed(.10, .035, 1., .38, .28), .5866666667)

    def test_camera_speed_decreases_before_the_range_threshold(self):
        for remaining, expected in ((.07, .06), (.06, .06), (.03, .03), (.015, .015),
                                    (.001, .015), (0., 0.), (-.001, 0.)):
            self.assertAlmostEqual(depth_approach_speed(remaining, .06, .06), expected)

    def test_isaac_high_speed_approach_keeps_separate_final_speeds(self):
        for maximum, distance, crawl in ((.30, .16, .0375), (.42, .16, .06)):
            for remaining, expected in ((.4, maximum), (distance / 2, maximum / 2),
                                        (.001, crawl), (0., 0.), (-.01, 0.)):
                self.assertAlmostEqual(depth_approach_speed(remaining, maximum, distance, crawl), expected)

    def test_approach_brakes_before_target(self):
        self.assertEqual(stopping_speed(.3, .08, .2), .08)
        self.assertLess(stopping_speed(.005, .08, .2), .08)
        self.assertEqual(stopping_speed(0, .08, .2), 0.)
        self.assertEqual(stopping_speed(-.01, .08, .2), 0.)

    def test_start_and_switch_rate_limits(self):
        self.assertEqual(ramp_velocity((0., 0.), (.08, 1.), .02), (.004, .06))
        v, w = ramp_velocity((.08, 0.), (0., 1.), .02)
        self.assertAlmostEqual(v, .076)
        self.assertAlmostEqual(w, .06)

    def test_deceleration_and_no_overshoot(self):
        state = (.08, 1.)
        for _ in range(30):
            state = ramp_velocity(state, (0., 0.), .02)
        self.assertEqual(state, (0., 0.))
        self.assertEqual(ramp_velocity((.079, .99), (.08, 1.), .02), (.08, 1.))

    def test_clock_pause_and_gap(self):
        self.assertEqual(ramp_velocity((.02, .1), (.08, 1.), 0), (.02, .1))
        v, w = ramp_velocity((0., 0.), (.08, 1.), 10)
        self.assertAlmostEqual(v, .01)
        self.assertAlmostEqual(w, .15)
        with self.assertRaises(ValueError):
            ramp_velocity((0., 0.), (.08, 1.), -.01)


if __name__ == '__main__':
    unittest.main()
