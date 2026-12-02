"""
38 kHz IR verici feneri ve 2x TSOP2238 alıcı nirengisiyle istasyona yanaşma birim testleri.
"""

import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from self_balancing_robot import CONFIG, IRHomingController
from self_balancing_robot.ir_homing import IRReading


class IRHomingTests(unittest.TestCase):
    def test_symmetric_signal_when_aligned_on_centerline(self):
        homing = IRHomingController()
        reading = homing.read_receivers(
            robot_xy=(0.0, 1.00),
            robot_yaw_rad=0.0,
            beacon_xy=(0.0, 1.462),
        )
        self.assertTrue(reading.in_cone)
        self.assertGreater(reading.ir_left, 0.1)
        self.assertAlmostEqual(reading.ir_left, reading.ir_right, places=6)
        self.assertAlmostEqual(reading.ir_diff, 0.0, places=6)
        self.assertAlmostEqual(reading.bearing_rad, 0.0, places=6)

    def test_differential_signal_steers_toward_beacon(self):
        homing = IRHomingController()
        homing.start()

        # Robot X = -0.12 m solda, düz ileri (+Y) bakıyor -> İstasyon robotun sağında (+bearing, ir_right > ir_left)
        reading_left_pos = homing.read_receivers(
            robot_xy=(-0.12, 1.15),
            robot_yaw_rad=0.0,
            beacon_xy=(0.0, 1.462),
        )
        self.assertGreater(reading_left_pos.ir_right, reading_left_pos.ir_left)
        self.assertGreater(reading_left_pos.ir_diff, 0.0)
        self.assertGreater(reading_left_pos.bearing_rad, 0.0)

        v_cmd, turn_cmd, docked = homing.compute_commands(reading_left_pos)
        self.assertFalse(docked)
        self.assertGreater(v_cmd, 0.0)
        self.assertGreater(turn_cmd, 0.0)  # Sağa dönüş (+turn_command)

        # Robot X = +0.12 m sağda -> İstasyon robotun solunda (-bearing, ir_left > ir_right)
        reading_right_pos = homing.read_receivers(
            robot_xy=(0.12, 1.15),
            robot_yaw_rad=0.0,
            beacon_xy=(0.0, 1.462),
        )
        self.assertGreater(reading_right_pos.ir_left, reading_right_pos.ir_right)
        self.assertLess(reading_right_pos.ir_diff, 0.0)
        _, turn_cmd_left, _ = homing.compute_commands(reading_right_pos)
        self.assertLess(turn_cmd_left, 0.0)  # Sola dönüş (-turn_command)

    def test_stops_cleanly_at_dock_distance(self):
        homing = IRHomingController()
        homing.start()
        # Robotun ön kenarı vericiye dock_stop_distance_m (6.5 cm) mesafedeyken
        robot_y = 1.462 - CONFIG.homing.receiver_forward_offset_m - (CONFIG.homing.dock_stop_distance_m - 0.01)
        reading = homing.read_receivers(
            robot_xy=(0.0, robot_y),
            robot_yaw_rad=0.0,
            beacon_xy=(0.0, 1.462),
        )
        v_cmd, turn_cmd, docked = homing.compute_commands(reading)
        self.assertTrue(docked)
        self.assertEqual(v_cmd, 0.0)
        self.assertEqual(turn_cmd, 0.0)

        homing.stop()
        self.assertFalse(homing.active)
        self.assertEqual(homing.compute_commands(reading), (0.0, 0.0, False))

    def test_rotates_in_place_when_heading_error_is_large(self):
        homing = IRHomingController()
        homing.start()
        # Robot 65 derece sola dönükken (yaw = +65 deg ENU'da sola bakış), istasyon sağında kalır
        reading = homing.read_receivers(
            robot_xy=(0.0, 1.15),
            robot_yaw_rad=math.radians(65.0),
            beacon_xy=(0.0, 1.462),
        )
        v_cmd, turn_cmd, docked = homing.compute_commands(reading)
        self.assertFalse(docked)
        self.assertEqual(v_cmd, 0.0)  # Önce yerinde hizalanır
        self.assertGreater(turn_cmd, 0.0)

        # Robot koni içinde ama tam arkası dönükken (yaw = 140 deg, ir_sum == 0) yerinde tarama (scan) yapar
        reading_back = homing.read_receivers(
            robot_xy=(0.0, 1.15),
            robot_yaw_rad=math.radians(140.0),
            beacon_xy=(0.0, 1.462),
        )
        self.assertEqual(reading_back.ir_sum, 0.0)
        v_scan, turn_scan, docked_scan = homing.compute_commands(reading_back)
        self.assertFalse(docked_scan)
        self.assertEqual(v_scan, 0.0)
        self.assertAlmostEqual(abs(turn_scan), CONFIG.homing.search_turn_rate, places=6)

    def test_observe_webots_receivers_decodes_beacon_packets_without_ground_truth(self):
        class _FakeReceiver:
            def __init__(self, packets):
                self._pkts = list(packets)

            def getQueueLength(self):
                return len(self._pkts)

            def getBytes(self):
                return self._pkts[0][0]

            def getSignalStrength(self):
                return self._pkts[0][1]

            def getEmitterDirection(self):
                return self._pkts[0][2]

            def nextPacket(self):
                self._pkts.pop(0)

        homing = IRHomingController()
        homing.start()
        # Sol bolge: yalniz L paketi -> pozitif corridor_bias (+0.48'e dogru)
        left_only = homing.observe_webots_receivers(
            _FakeReceiver([(b"L", 4.0, [0.95, 0.1, 0.0])]),
            _FakeReceiver([(b"L", 4.0, [0.90, 0.1, 0.0])]),
            tcrt5000_raw=0.0,
        )
        self.assertTrue(left_only.sees_left_led)
        self.assertFalse(left_only.sees_right_led)
        self.assertGreater(left_only.corridor_bias, 0.0)

        # Orta koridor: hem L hem R paketi -> corridor_bias 0'a sonumlenir
        for _ in range(25):
            center = homing.observe_webots_receivers(
                _FakeReceiver([(b"L", 16.0, [0.98, 0.0, 0.0]), (b"R", 16.0, [0.98, 0.0, 0.0])]),
                _FakeReceiver([(b"L", 16.0, [0.98, 0.0, 0.0]), (b"R", 16.0, [0.98, 0.0, 0.0])]),
                tcrt5000_raw=1100.0,
            )
        self.assertTrue(center.sees_left_led and center.sees_right_led)
        self.assertLess(abs(center.corridor_bias), 0.05)
        self.assertFalse(center.tcrt5000_triggered)

        # TCRT5000 gercekci 2.5 cm esigi (>= 1800 ADC) ile kenetlenme tetiklenir
        near_dock = homing.observe_webots_receivers(
            _FakeReceiver([(b"L", 16.0, [0.98, 0.0, 0.0]), (b"R", 16.0, [0.98, 0.0, 0.0])]),
            _FakeReceiver([(b"L", 16.0, [0.98, 0.0, 0.0]), (b"R", 16.0, [0.98, 0.0, 0.0])]),
            tcrt5000_raw=1800.0,
        )
        self.assertTrue(near_dock.tcrt5000_triggered)

    def test_single_eye_align_does_not_deadlock_with_corridor_bias(self):
        homing = IRHomingController()
        homing.start()
        # Tarama sonrasi yalniz sol goz Sol LED'i yakaladiginda ir_diff=-1.0, corridor_bias=+0.65
        # Eski formulde 0.55*(-1.0) + 0.85*(+0.65) = +0.0025 ile yerinde kilitleniyordu.
        reading = IRReading(
            ir_left=0.40,
            ir_right=0.0,
            ir_diff=-1.0,
            ir_sum=0.40,
            distance_m=0.55,
            bearing_rad=-0.55,
            heading_error_rad=-0.55,
            lateral_error_m=0.0,
            in_cone=True,
            tcrt5000_triggered=False,
            left_seen=True,
            right_seen=False,
            corridor_bias=0.65,
            sees_left_led=True,
            sees_right_led=False,
        )
        v_cmd, turn_cmd, docked = homing.compute_commands(reading)
        self.assertFalse(docked)
        self.assertEqual(homing.state, "ALIGN")
        self.assertAlmostEqual(v_cmd, 0.0, places=5)
        self.assertLess(turn_cmd, -0.5)

    def test_dock_align_tolerance_controls_align_exit(self):
        from dataclasses import replace as dc_replace

        reading = IRReading(
            ir_left=0.24,
            ir_right=0.36,
            ir_diff=0.20,
            ir_sum=0.60,
            distance_m=0.34,
            bearing_rad=0.11,
            heading_error_rad=0.11,
            lateral_error_m=0.0,
            in_cone=True,
            tcrt5000_triggered=False,
            left_seen=True,
            right_seen=True,
            corridor_bias=0.0,
            sees_left_led=True,
            sees_right_led=True,
        )

        tight_cfg = dc_replace(CONFIG, homing=dc_replace(CONFIG.homing, dock_align_tolerance_rad=0.03))
        homing_tight = IRHomingController(tight_cfg)
        homing_tight.start()
        homing_tight.aligning_in_place = True
        v_tight, _, _ = homing_tight.compute_commands(reading)
        self.assertTrue(homing_tight.aligning_in_place)
        self.assertEqual(homing_tight.state, "ALIGN")
        self.assertAlmostEqual(v_tight, 0.0, places=5)

        loose_cfg = dc_replace(CONFIG, homing=dc_replace(CONFIG.homing, dock_align_tolerance_rad=0.08))
        homing_loose = IRHomingController(loose_cfg)
        homing_loose.start()
        homing_loose.aligning_in_place = True
        v_loose, _, _ = homing_loose.compute_commands(reading)
        self.assertFalse(homing_loose.aligning_in_place)
        self.assertEqual(homing_loose.state, "APPROACH")
        self.assertGreater(v_loose, 0.0)

    def test_centerline_straighten_antistall_cooldown(self):
        homing = IRHomingController()
        homing.start()
        homing.in_creep = True
        homing.aligning_in_place = False

        reading = IRReading(
            ir_left=0.35,
            ir_right=0.50,
            ir_diff=0.18,
            ir_sum=0.85,
            distance_m=0.27,
            bearing_rad=0.10,
            heading_error_rad=0.10,
            lateral_error_m=0.0,
            in_cone=True,
            tcrt5000_triggered=False,
            left_seen=True,
            right_seen=True,
            corridor_bias=0.0,
            sees_left_led=True,
            sees_right_led=True,
        )
        v_initial, turn_initial, docked_initial = homing.compute_commands(reading)
        self.assertFalse(docked_initial)
        self.assertEqual(homing.state, "CREEP")
        self.assertAlmostEqual(v_initial, 0.0, places=5)
        self.assertGreater(turn_initial, 0.5)

        for _ in range(119):
            v_cmd, _, _ = homing.compute_commands(reading)
        # Step 120 breaks out into continuous forward CREEP during cooldown
        self.assertGreaterEqual(v_cmd, 0.020)

        for _ in range(10):
            v_cd, _, _ = homing.compute_commands(reading)
            self.assertGreaterEqual(v_cd, 0.020)

    def test_fov_drop_tie_does_not_falsely_zero_corridor_bias(self):
        class _FakeReceiver:
            def __init__(self, packets):
                self._pkts = list(packets)

            def getQueueLength(self):
                return len(self._pkts)

            def getBytes(self):
                return self._pkts[0][0]

            def getSignalStrength(self):
                return self._pkts[0][1]

            def getEmitterDirection(self):
                return self._pkts[0][2]

            def nextPacket(self):
                self._pkts.pop(0)

        homing = IRHomingController()
        homing.start()
        # Robot sol koridorda ilerlerken birkac adim L agirlikli oyu alir -> corridor_bias > 0.35
        for _ in range(10):
            rd = homing.observe_webots_receivers(
                _FakeReceiver([(b"L", 9.0, [0.96, 0.0, 0.0])]),
                _FakeReceiver([(b"L", 9.0, [0.65, 0.0, 0.0]), (b"R", 9.0, [0.64, 0.0, 0.0])]),
                tcrt5000_raw=0.0,
            )
        self.assertGreater(rd.corridor_bias, 0.30)

        # Buyuk yonelim acisinda sag goz yalniz R'yi cok zayif gorur, sol goz L'yi guclu gorur:
        # l_votes == r_votes == 1 ama abs(ir_diff) >= 0.35 -> merkez koridor sanilmamali.
        for _ in range(12):
            rd_drop = homing.observe_webots_receivers(
                _FakeReceiver([(b"L", 16.0, [0.95, 0.0, 0.0])]),
                _FakeReceiver([(b"R", 16.0, [0.58, 0.0, 0.0])]),
                tcrt5000_raw=0.0,
            )
            homing.compute_commands(rd_drop)
        self.assertGreater(rd_drop.corridor_bias, 0.25)
        self.assertFalse(homing._in_overlap_corridor)


if __name__ == "__main__":
    unittest.main()
