import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import unittest
from approach_status import GraspConfirmation, PostStopFrames, RealApproach, adapt_status, within_center_band
from approach_wrist import ApproachWrist


class WristTransitionTests(unittest.TestCase):
    def test_distance_tilt_uses_measured_angle_without_timestamp_barrier(self):
        wrist = ApproachWrist(1.1938, .50, .08, settle_ns=0, start_x=1.)
        now, position = 10**9, .955
        for x in (1.2, 1., .95, .90, .85, .80, .75):
            wrist.observe_joint(position, now)
            frame = self.status(now, base_forward_m=x, distance_m=.29)
            command = wrist.next_command(frame, now, aligned=False)
            if x >= 1.:
                self.assertIsNone(command)
            else:
                self.assertAlmostEqual(command, .955 + (1.-x)*4*(1.1938-.955))
                position = command
            result = wrist.constrain_range(frame, now)
            self.assertEqual(result['depth_valid'], x > .5)
            self.assertFalse(result['reached'])
            now += 100_000_000
        wrist.observe_joint(position, now)
        old = self.status(now, depth_stamp_ns=now-1)
        self.assertTrue(wrist.constrain_range(old, now)['depth_valid'])
        self.assertTrue(wrist.constrain_range(self.status(now), now)['wrist_ready'])

    def test_measured_goal_overrides_pending_intermediate_command(self):
        wrist = ApproachWrist(1.1938, .50, .08, settle_ns=0, start_x=1.)
        now = 10**9
        wrist.set_command(1.17, now-100_000_000)
        wrist.observe_joint(1.1938, now)
        frame = self.status(now-16_700_000, distance_m=.473)
        self.assertIsNone(wrist.next_command(frame, now, True))
        self.assertTrue(wrist.constrain_range(frame, now)['wrist_ready'])
        self.assertFalse(wrist.constrain_range(dict(frame, depth_valid=False), now)['depth_valid'])

    def test_distance_tilt_updates_in_flight_without_reversing_or_stopping_early(self):
        wrist = ApproachWrist(1.1938, .50, .08, settle_ns=0, start_x=1.)
        now = 10**9
        wrist.observe_joint(.955, now)
        def command(x):
            return wrist.next_command(self.status(now, base_forward_m=x), now, False)
        self.assertAlmostEqual(command(.90), .955 + .4 * (1.1938 - .955))
        self.assertIsNone(command(.93))
        self.assertEqual(command(.75), wrist.goal)
        self.assertIsNone(command(.82))
        self.assertTrue(wrist.can_advance(self.status(now, base_forward_m=.65)))
        self.assertFalse(wrist.can_advance(self.status(now, base_forward_m=.50)))
        wrist.observe_joint(wrist.goal, now + 1)
        self.assertTrue(wrist.constrain_range(self.status(now + 1), now + 1)['wrist_ready'])

    def test_top_edge_and_close_start_send_full_goal_without_advancing(self):
        wrist = ApproachWrist(1.1938, .50, .08, settle_ns=0, start_x=1.)
        now, position = 10**9, .955
        wrist.observe_joint(position, now)
        edge = self.status(now, base_forward_m=.8, box=[310, 0, 330, 22])
        self.assertIsNone(wrist.next_command(edge, now, True))
        self.assertTrue(wrist.constrain_range(edge, now)['depth_valid'])
        frame = self.status(now, base_forward_m=.42)
        self.assertEqual(wrist.next_command(frame, now, False), wrist.goal)
        self.assertFalse(wrist.constrain_range(frame, now)['depth_valid'])
        self.assertFalse(wrist.can_advance(dict(frame, base_forward_m=.51)))

    def test_sim_no_delay_after_wrist_feedback(self):
        wrist = ApproachWrist(1.1938, .30, .08, settle_ns=0)
        wrist.observe_joint(1.1938, 10**9)
        frame = dict(found=True, stamp=dict(sec=1), depth_stamp_ns=10**9, depth_valid=True)
        self.assertTrue(wrist.constrain_range(frame, 10**9)['wrist_ready'])
        frame['depth_stamp_ns'] -= 1
        self.assertFalse(wrist.constrain_range(frame, 10**9)['wrist_ready'])

    def test_sim_clock_skew_does_not_change_old_feedback_limit(self):
        wrist = ApproachWrist(1.1938, .30, .08, clock_slop_ns=50_000_000)
        wrist.observe_joint(.955, 10**9)
        self.assertTrue(wrist.fresh_feedback(970_000_000))
        self.assertFalse(wrist.fresh_feedback(940_000_000))
        self.assertFalse(wrist.fresh_feedback(1_601_000_000))

    @staticmethod
    def status(stamp_ns, **overrides):
        return dict(dict(found=True, box=[305, 130, 335, 170], width=640, height=360,
                         depth_valid=True, reached=True, base_forward_m=.45,
                         stamp={'sec': stamp_ns // 10**9, 'nanosec': stamp_ns % 10**9},
                         depth_stamp_ns=stamp_ns), **overrides)

    def test_steps_wait_for_alignment_and_a_new_frame_after_measured_motion(self):
        wrist = ApproachWrist(1.1938, .30, .08)
        start = 10**9
        wrist.observe_joint(.955, start)
        visible = self.status(start)
        self.assertIsNone(wrist.next_command(visible, start, aligned=False))
        first = wrist.next_command(visible, start, aligned=True)
        self.assertAlmostEqual(first - .955, wrist.STEP_RAD)
        self.assertFalse(wrist.constrain_range(visible, start)['reached'])
        self.assertTrue(wrist.constrain_range(visible, start)['depth_valid'])
        arrived = start + 100_000_000
        wrist.observe_joint(first, arrived)
        self.assertIsNone(wrist.next_command(self.status(arrived), arrived, aligned=True))
        fresh = arrived + wrist.SETTLE_NS
        self.assertAlmostEqual(wrist.next_command(self.status(fresh), fresh, aligned=True),
                               first + wrist.STEP_RAD)

    def test_edge_boxes_allow_complementary_wrist_and_base_motion(self):
        now = 10**9
        for top, bottom, x, advance, tilt in (
                (0, 40, .35, True, False), (0, 40, .30, False, True),
                (330, 359, .35, False, True), (330, 359, .30, False, True),
                (0, 359, .35, False, True)):
            with self.subTest(top=top, bottom=bottom, x=x):
                wrist = ApproachWrist(1.1938, .30, .08)
                wrist.observe_joint(.955, now)
                status = self.status(now, box=[305, top, 335, bottom], base_forward_m=x)
                self.assertEqual(wrist.next_command(status, now, True) is not None, tilt)
                result = wrist.constrain_range(status, now)
                self.assertEqual(result['depth_valid'], advance)
                self.assertFalse(result['reached'])

    def test_missing_depth_only_blocks_forward_and_camera_depth_cannot_finish_during_tilt(self):
        wrist = ApproachWrist(1.1938, .30, .08)
        now = 10**9
        wrist.observe_joint(.955, now)
        for measured_depth in (.2, .6):
            result = wrist.constrain_range(self.status(now, distance_m=measured_depth), now)
            self.assertTrue(result['depth_valid'])
            self.assertFalse(result['reached'])
        result = wrist.constrain_range(self.status(now, depth_valid=False), now)
        self.assertTrue(result['found'])
        self.assertFalse(result['depth_valid'])
        self.assertFalse(wrist.constrain_range(self.status(now, base_forward_m=.30), now)['depth_valid'])
        self.assertIsNotNone(wrist.next_command(self.status(now, depth_valid=False), now, aligned=True))

    def test_handover_rejects_depth_captured_before_final_wrist_measurement(self):
        wrist = ApproachWrist(1.1938, .30, .08)
        first = 10**9
        wrist.observe_joint(1.17, first)
        self.assertEqual(wrist.next_command(self.status(first), first, aligned=True), wrist.goal)
        measured = first + 100_000_000
        wrist.observe_joint(wrist.goal, measured)
        settled = measured + wrist.SETTLE_NS
        old_depth = self.status(settled, depth_stamp_ns=first)
        self.assertFalse(wrist.constrain_range(old_depth, settled)['reached'])
        self.assertTrue(wrist.constrain_range(self.status(settled), settled)['reached'])

    def test_overlapping_step_and_goal_tolerances_still_send_final_goal(self):
        wrist = ApproachWrist(1.1938, .30, .08)
        now = 10**9
        wrist.observe_joint(1.144, now)
        self.assertLess(wrist.next_command(self.status(now), now, True), wrist.goal)
        wrist.observe_joint(1.185, now + wrist.SETTLE_NS)
        now += 2 * wrist.SETTLE_NS
        self.assertEqual(wrist.next_command(self.status(now), now, True), wrist.goal)
        self.assertFalse(wrist.constrain_range(self.status(now), now)['wrist_ready'])
        wrist.observe_joint(1.185, now + wrist.SETTLE_NS)
        now += 2 * wrist.SETTLE_NS
        self.assertIsNone(wrist.next_command(self.status(now), now, True))
        self.assertTrue(wrist.constrain_range(self.status(now), now)['wrist_ready'])

    def test_brief_detection_loss_does_not_reverse_wrist_motion(self):
        wrist = ApproachWrist(1.1938, .30, .08)
        now = 10**9
        wrist.observe_joint(.955, now)
        command = wrist.next_command(self.status(now), now, aligned=True)
        lost = dict(found=False)
        self.assertIsNone(wrist.next_command(lost, now + 100_000_000, aligned=False))
        self.assertEqual(wrist.command, command)
        recovered = now + 400_000_000
        wrist.observe_joint(command, recovered)
        self.assertIsNone(wrist.next_command(self.status(recovered), recovered, aligned=True))
        self.assertIsNone(wrist.next_command(lost, now + wrist.VISIBILITY_HOLD_NS, aligned=False))
        resume = recovered + wrist.SETTLE_NS + 1
        self.assertGreater(wrist.next_command(self.status(resume), resume, aligned=True), command)

    def test_sustained_detection_loss_returns_to_last_visible_pose(self):
        wrist = ApproachWrist(1.1938, .30, .08)
        now = 10**9
        wrist.observe_joint(.955, now)
        command = wrist.next_command(self.status(now), now, aligned=True)
        lost_at = now + wrist.VISIBILITY_HOLD_NS
        wrist.observe_joint(command, lost_at)
        self.assertEqual(wrist.next_command(dict(found=False), lost_at, aligned=False), .955)


class AdapterTests(unittest.TestCase):
    def test_occlusion_rejects_old_distant_or_conflicting_targets(self):
        confirm = GraspConfirmation()
        view = dict(wrist_ready=True, depth_valid=True, distance_m=.296, width=640, height=360,
                    grasp_x=347, box=[337, 100, 357, 130], stamp=dict(sec=1))
        for changes in [dict(distance_m=.2961), dict(distance_m=.29968), dict(distance_m=.45), dict(grasp_x=400), dict(wrist_ready=False)]:
            confirm.remember(dict(view, **changes), .296, .045)
            self.assertIsNone(confirm.close_view)
        confirm.remember(view, .296, .045)
        for index in range(1, 4):
            missing = dict(stale=False, stamp=dict(sec=1, nanosec=index * 100_000_000))
            self.assertEqual(confirm.lost_close_view(missing, 10**9 + index * 100_000_000), index == 3)
        for changes, now in [(dict(conflicting_id=True), 1_300_000_000), ({}, 3_000_000_000)]:
            confirm.remember(view, .296, .045)
            self.assertFalse(confirm.lost_close_view(dict(missing, **changes), now))
            self.assertIsNone(confirm.close_view)

    def test_redblock_trace_near_center_still_requires_final_depth(self):
        for x, z, expected in ((320, .309, False), (306, .293, False), (315, .295, True), (325, .295, True), (326, .295, False)):
            frame = dict(self.data(), box=[x-10, 200, x+10, 220], target_xyz_camera=[0., 0., z])
            result = adapt_status(frame, .296, .008, drive_center_margin=.045)
            self.assertEqual(result['direction'], 'left' if x < 315 else 'center' if x <= 325 else 'right')
            self.assertEqual(result['reached'], expected)

    def test_rgb_only_keeps_drive_or_final_center_band_without_reusing_depth(self):
        confirm = GraspConfirmation()
        def frame(z):
            source = dict(self.data(), box=[288, 100, 308, 120], depth_valid=z is not None,
                          target_xyz_camera=[0., 0., z])
            result = adapt_status(source, .296, .008, drive_center_margin=.045)
            confirm.retain_steering(result)
            return result
        self.assertEqual(frame(.4839)['direction'], 'center')
        missing = frame(None)
        self.assertEqual(missing['direction'], 'center')
        self.assertFalse(missing['depth_valid'])
        self.assertFalse(missing['reached'])
        self.assertEqual(frame(.299)['direction'], 'left')
        self.assertEqual(frame(None)['direction'], 'left')

    def test_real_bin_uses_live_footprint_coordinates(self):
        source = dict(self.data(), base_valid=True, base_frame='base_footprint',
                      target_xyz_base=[.248, .005, .14], target_xyz_camera=[0., 0., .45])
        def aligned(**changes):
            return adapt_status(dict(source, **changes), target_x=.25, base_tolerance=.012,
                                base_frame='base_footprint')
        self.assertTrue(aligned()['reached'])
        self.assertFalse(aligned(base_frame='base_link')['reached'])
        self.assertFalse(aligned(depth_valid=False)['reached'])
        self.assertFalse(aligned(target_xyz_base=[.26, .005, .14])['reached'])
        self.assertFalse(aligned(target_xyz_base=[.248, .02, .14])['reached'])

    def test_bin_needs_measured_chassis_alignment_and_live_depth(self):
        def aligned(x, y, valid=True):
            source = dict(self.data(), base_valid=True, base_frame='base_link',
                          target_xyz_base=[x, y, 0.], depth_valid=valid)
            return adapt_status(source, target_x=.33, base_tolerance=.012)
        self.assertTrue(aligned(.328, .002)['reached'])
        self.assertTrue(aligned(.315, .012)['reached'])
        self.assertTrue(aligned(.317, -.012)['reached'])
        self.assertFalse(aligned(.315, .013)['reached'])
        self.assertTrue(aligned(.314, 0.)['reached'])
        self.assertFalse(aligned(.314, 0., False)['reached'])
        self.assertEqual(aligned(.33, .025)['direction'], 'left')
        self.assertFalse(aligned(.33, -.025)['reached'])
        self.assertFalse(aligned(.37, 0.)['reached'])
        self.assertTrue(aligned(.25, 0.)['reached'])
        self.assertFalse(aligned(.33, 0., False)['reached'])

    def test_base_x_not_camera_depth_decides_handover(self):
        source = {**self.data(), 'box': [300, 300, 340, 340], 'base_valid': True,
                  'base_frame': 'base_link', 'target_xyz_base': [.28, 0, -.085],
                  'target_xyz_camera': [0, 0, .2]}
        self.assertFalse(adapt_status(source, target_x=.25)['reached'])
        source['target_xyz_base'] = [.25, 0, -.085]
        source['target_xyz_camera'] = [0, 0, .5]
        self.assertTrue(adapt_status(source, target_x=.25)['reached'])
        source['base_valid'] = False
        result = adapt_status(source, target_x=.25)
        self.assertFalse(result['reached'])
        self.assertFalse(result['found'])

    def data(self):
        return dict(found=True, stale=False, width=640, box=[260, 300, 300, 340],
                    depth_valid=True, target_xyz_camera=[0, 0, .4], reason='ok')

    def test_original_center_band_and_depth_offset(self):
        s = adapt_status(self.data(), center_margin_ratio=.15, camera_depth_offset=.03)
        self.assertEqual(s['direction'], 'center')
        self.assertAlmostEqual(s['distance_m'], .43)
        self.assertFalse(s['reached'])

    def test_camera_depth_stop_uses_raw_depth_by_default(self):
        for depth, reached in ((.297, False), (.296, True), (.295, True)):
            source = {**self.data(), 'box': [305, 130, 335, 170], 'target_xyz_camera': [0, 0, depth]}
            result = adapt_status(source, .296)
            self.assertEqual(result['distance_m'], depth)
            self.assertEqual(result['reached'], reached)

    def test_left_right_and_reached(self):
        for box, direction in (([10, 20, 50, 60], 'left'), ([580, 20, 620, 60], 'right')):
            s = adapt_status({**self.data(), 'box': box, 'target_xyz_camera': [0, 0, .3]})
            self.assertEqual(s['direction'], direction)
            self.assertFalse(s['reached'])

    def test_close_target_must_be_centered_before_stop(self):
        s = adapt_status({**self.data(), 'box': [300, 300, 340, 340],
                          'target_xyz_camera': [0, 0, .3]})
        self.assertEqual(s['direction'], 'center')
        self.assertTrue(s['reached'])
        s = adapt_status({**self.data(), 'target_xyz_camera': [0, 0, .3]})
        self.assertEqual(s['direction'], 'left')
        self.assertFalse(s['reached'])

    def test_stale_and_missing_depth(self):
        self.assertFalse(adapt_status({**self.data(), 'stale': True})['found'])
        s = adapt_status({**self.data(), 'depth_valid': False})
        self.assertFalse(s['depth_valid'])
        self.assertFalse(s['reached'])

    def test_isaac_center_band_includes_twelve_pixels_on_each_side(self):
        for x, direction in ((307, 'left'), (308, 'center'), (332, 'center'), (333, 'right')):
            source = {**self.data(), 'box': [x - 10, 100, x + 10, 120]}
            self.assertEqual(adapt_status(source)['direction'], direction)

    def test_drive_band_accepts_pixel_jitter_at_distance_but_does_not_loosen_grasp(self):
        for x in (306, 307, 308):
            source = {**self.data(), 'box': [x - 10, 100, x + 10, 120],
                      'target_xyz_camera': [0, 0, .370]}
            far = adapt_status(source, .296, drive_center_margin=.035)
            self.assertEqual(far['direction'], 'center')
            self.assertFalse(far['reached'])
            source['target_xyz_camera'][2] = .296
            near = adapt_status(source, .296, drive_center_margin=.035)
            self.assertEqual(near['reached'], x == 308)

    def test_real_straight_band_accepts_small_drift_without_changing_center(self):
        for x in (300, 301, 305, 335, 339, 340, 353):
            with self.subTest(x=x):
                source = {**self.data(), 'box': [x - 10, 100, x + 10, 120],
                          'target_xyz_camera': [0, 0, .308]}
                result = adapt_status(source, .339, .02)
                self.assertFalse(result['reached'])
                self.assertEqual(within_center_band(result, .02 * 1.5), 301 <= x <= 339)
                self.assertTrue(within_center_band(result, .02 * 3))

    def test_post_stop_frames_rejects_images_captured_before_settling(self):
        frames = PostStopFrames()
        frames.stop(10_000_000_000)
        self.assertFalse(frames.accepts({'stamp': {'sec': 9}}))
        self.assertFalse(frames.accepts({'stamp': {'sec': 10, 'nanosec': 149_999_999}}))
        self.assertTrue(frames.accepts({'stamp': {'sec': 10, 'nanosec': 150_000_000}}))

    def close_measurement(self, stamp, distance=.311):
        return adapt_status({**self.data(), 'box': [300, 300, 340, 340],
                             'target_xyz_camera': [0, 0, distance], 'depth_stamp_ns': stamp}, .345)

    def test_one_fresh_centered_close_measurement_completes_approach(self):
        approach = RealApproach()
        self.assertFalse(approach.observe({'found': False}, .2, .345))
        self.assertFalse(approach.observe(self.close_measurement(1, distance=.35), .3, .345))
        self.assertTrue(approach.observe(self.close_measurement(2), .4, .345))

    def test_cached_depth_can_hold_position_but_cannot_complete_approach(self):
        approach = RealApproach()
        self.assertTrue(approach.observe(self.close_measurement(1), .0, .345))
        missing_depth = {**self.close_measurement(2), 'depth_valid': False, 'reached': False}
        self.assertFalse(approach.observe(missing_depth, .1, .345))
        self.assertTrue(missing_depth['depth_from_memory'])
        self.assertTrue(missing_depth['reached'])

if __name__ == '__main__':
    unittest.main()
