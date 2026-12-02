"""
38 kHz IR verici feneri ve 2x TSOP2238 alıcı nirengisiyle istasyona yanaşma birim testleri.
"""

from dataclasses import replace as dc_replace
import json
import math
from pathlib import Path

import pytest

from self_balancing_robot import CONFIG, IRHomingController
from self_balancing_robot.ir_homing import IRReading, IRReceiverSample
from webots.controllers.webots_self_balancing_robot.webots_ir_adapter import (
    observe_webots_receivers,
    read_webots_receiver,
)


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


def test_symmetric_signal_when_aligned_on_centerline():
    homing = IRHomingController()
    reading = homing.read_receivers(
        robot_xy=(0.0, 1.00),
        robot_yaw_rad=0.0,
        beacon_xy=(0.0, 1.462),
    )
    assert reading.in_cone is True
    assert reading.ir_left > 0.1
    assert reading.ir_left == pytest.approx(reading.ir_right, abs=1e-6)
    assert reading.ir_diff == pytest.approx(0.0, abs=1e-6)
    assert reading.bearing_rad == pytest.approx(0.0, abs=1e-6)


def test_differential_signal_steers_toward_beacon():
    homing = IRHomingController()
    homing.start()

    reading_left_pos = homing.read_receivers(
        robot_xy=(-0.12, 1.15),
        robot_yaw_rad=0.0,
        beacon_xy=(0.0, 1.462),
    )
    assert reading_left_pos.ir_right > reading_left_pos.ir_left
    assert reading_left_pos.ir_diff > 0.0
    assert reading_left_pos.bearing_rad > 0.0

    v_cmd, turn_cmd, docked = homing.compute_commands(reading_left_pos)
    assert docked is False
    assert v_cmd > 0.0
    assert turn_cmd > 0.0

    reading_right_pos = homing.read_receivers(
        robot_xy=(0.12, 1.15),
        robot_yaw_rad=0.0,
        beacon_xy=(0.0, 1.462),
    )
    assert reading_right_pos.ir_left > reading_right_pos.ir_right
    assert reading_right_pos.ir_diff < 0.0
    _, turn_cmd_left, _ = homing.compute_commands(reading_right_pos)
    assert turn_cmd_left < 0.0


def test_stops_cleanly_at_dock_distance():
    homing = IRHomingController()
    homing.start()
    robot_y = 1.462 - CONFIG.homing.receiver_forward_offset_m - (CONFIG.homing.dock_stop_distance_m - 0.01)
    reading = homing.read_receivers(
        robot_xy=(0.0, robot_y),
        robot_yaw_rad=0.0,
        beacon_xy=(0.0, 1.462),
    )
    v_cmd, turn_cmd, docked = homing.compute_commands(reading)
    assert docked is True
    assert v_cmd == 0.0
    assert turn_cmd == 0.0

    homing.stop()
    assert homing.active is False
    assert homing.compute_commands(reading) == (0.0, 0.0, False)


def test_rotates_in_place_when_heading_error_is_large():
    homing = IRHomingController()
    homing.start()
    reading = homing.read_receivers(
        robot_xy=(0.0, 1.15),
        robot_yaw_rad=math.radians(65.0),
        beacon_xy=(0.0, 1.462),
    )
    v_cmd, turn_cmd, docked = homing.compute_commands(reading)
    assert docked is False
    assert v_cmd == 0.0
    assert turn_cmd > 0.0

    reading_back = homing.read_receivers(
        robot_xy=(0.0, 1.15),
        robot_yaw_rad=math.radians(140.0),
        beacon_xy=(0.0, 1.462),
    )
    assert reading_back.ir_sum == 0.0
    v_scan, turn_scan, docked_scan = homing.compute_commands(reading_back)
    assert docked_scan is False
    assert v_scan == 0.0
    assert abs(turn_scan) == pytest.approx(CONFIG.homing.search_turn_rate, abs=1e-6)


def test_observe_webots_receivers_decodes_beacon_packets_without_ground_truth():
    homing = IRHomingController()
    homing.start()
    left_only = observe_webots_receivers(
        homing,
        _FakeReceiver([(b"L", 4.0, [0.95, 0.1, 0.0])]),
        _FakeReceiver([(b"L", 4.0, [0.90, 0.1, 0.0])]),
        tcrt5000_raw=0.0,
    )
    assert left_only.sees_left_led is True
    assert left_only.sees_right_led is False
    assert left_only.corridor_bias > 0.0

    for _ in range(25):
        center = observe_webots_receivers(
            homing,
            _FakeReceiver([(b"L", 16.0, [0.98, 0.0, 0.0]), (b"R", 16.0, [0.98, 0.0, 0.0])]),
            _FakeReceiver([(b"L", 16.0, [0.98, 0.0, 0.0]), (b"R", 16.0, [0.98, 0.0, 0.0])]),
            tcrt5000_raw=1100.0,
        )
    assert center.sees_left_led and center.sees_right_led
    assert abs(center.corridor_bias) < 0.05
    assert center.tcrt5000_triggered is False

    near_dock = observe_webots_receivers(
        homing,
        _FakeReceiver([(b"L", 16.0, [0.98, 0.0, 0.0]), (b"R", 16.0, [0.98, 0.0, 0.0])]),
        _FakeReceiver([(b"L", 16.0, [0.98, 0.0, 0.0]), (b"R", 16.0, [0.98, 0.0, 0.0])]),
        tcrt5000_raw=1800.0,
    )
    assert near_dock.tcrt5000_triggered is True


def test_single_eye_align_does_not_deadlock_with_corridor_bias():
    homing = IRHomingController()
    homing.start()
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
    assert docked is False
    assert homing.state == "ALIGN"
    assert v_cmd == pytest.approx(0.0, abs=1e-5)
    assert turn_cmd < -0.5


def test_dock_align_tolerance_controls_align_exit():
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
    assert homing_tight.aligning_in_place is True
    assert homing_tight.state == "ALIGN"
    assert v_tight == pytest.approx(0.0, abs=1e-5)

    loose_cfg = dc_replace(CONFIG, homing=dc_replace(CONFIG.homing, dock_align_tolerance_rad=0.08))
    homing_loose = IRHomingController(loose_cfg)
    homing_loose.start()
    homing_loose.aligning_in_place = True
    v_loose, _, _ = homing_loose.compute_commands(reading)
    assert homing_loose.aligning_in_place is False
    assert homing_loose.state == "APPROACH"
    assert v_loose > 0.0


def test_centerline_straighten_antistall_cooldown():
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
    assert docked_initial is False
    assert homing.state == "CREEP"
    assert v_initial == pytest.approx(0.0, abs=1e-5)
    assert turn_initial > 0.5

    for _ in range(119):
        v_cmd, _, _ = homing.compute_commands(reading)
    assert v_cmd >= 0.020

    for _ in range(10):
        v_cd, _, _ = homing.compute_commands(reading)
        assert v_cd >= 0.020


def test_fov_drop_tie_does_not_falsely_zero_corridor_bias():
    homing = IRHomingController()
    homing.start()
    for _ in range(10):
        rd = observe_webots_receivers(
            homing,
            _FakeReceiver([(b"L", 9.0, [0.96, 0.0, 0.0])]),
            _FakeReceiver([(b"L", 9.0, [0.65, 0.0, 0.0]), (b"R", 9.0, [0.64, 0.0, 0.0])]),
            tcrt5000_raw=0.0,
        )
    assert rd.corridor_bias > 0.30

    for _ in range(12):
        rd_drop = observe_webots_receivers(
            homing,
            _FakeReceiver([(b"L", 16.0, [0.95, 0.0, 0.0])]),
            _FakeReceiver([(b"R", 16.0, [0.58, 0.0, 0.0])]),
            tcrt5000_raw=0.0,
        )
        homing.compute_commands(rd_drop)
    assert rd_drop.corridor_bias > 0.25
    assert homing._in_overlap_corridor is False


def test_homing_params_file_env_override_and_validation(monkeypatch: pytest.MonkeyPatch, tmp_path: Path):
    monkeypatch.delenv("HOMING_PARAMS_FILE", raising=False)

    h_ok = tmp_path / "homing_ok.json"
    h_ok.write_text(
        json.dumps(
            {
                "kp_ir_turn": 2.5,
                "kp_bearing_turn": 2.0,
                "cruise_speed_mps": 0.18,
                "creep_speed_mps": 0.09,
                "max_homing_turn_rate": 1.25,
                "dock_align_tolerance_rad": 0.05,
            }
        ),
        encoding="utf-8",
    )
    monkeypatch.setenv("HOMING_PARAMS_FILE", str(h_ok))
    assert IRHomingController(CONFIG).cfg.homing.kp_ir_turn == pytest.approx(CONFIG.homing.kp_ir_turn)
    hom = IRHomingController.from_env(CONFIG)
    assert hom.cfg.homing.kp_ir_turn == pytest.approx(2.5)
    assert hom.cfg.homing.cruise_speed_mps == pytest.approx(0.18)
    assert hom.cfg.homing.dock_align_tolerance_rad == pytest.approx(0.05)

    for bad in ({}, {"unknown": 1.0}, {"cruise_speed_mps": 0.0}, {"kp_ir_turn": False}):
        h_bad = tmp_path / "homing_bad.json"
        h_bad.write_text(json.dumps(bad), encoding="utf-8")
        monkeypatch.setenv("HOMING_PARAMS_FILE", str(h_bad))
        with pytest.raises(ValueError):
            IRHomingController.from_env(CONFIG)


def test_ir_homing_odometry_receiver_edges_tcrt_bands_and_dock_latch():
    hom = IRHomingController()

    # 1. update_odometry yalnızca active=True iken biriktirir
    hom.update_odometry(1.5, 0.1)
    assert hom.odo_yaw == 0.0
    hom.start()
    hom.update_odometry(1.5, 0.1)
    assert hom.odo_yaw == pytest.approx(0.15)

    # 2. read_webots_receiver: None, getString yedegi, bos/sifir-guc paketi atlama ve <0.16 m 82-deg FOV genisletmesi
    fov_deg = hom.cfg.homing.receiver_fov_half_deg
    assert read_webots_receiver(None, fov_deg) == IRReceiverSample(None, False, False)

    class _StrDev:
        def __init__(self, pkts):
            self._q = list(pkts)

        def getQueueLength(self):
            return len(self._q)

        def getString(self):
            return self._q[0][0]

        def getSignalStrength(self):
            return self._q[0][1]

        def getEmitterDirection(self):
            return self._q[0][2]

        def nextPacket(self):
            self._q.pop(0)

    # strength=100.0 -> d_est = 0.10 m < 0.16 m -> 82 deg FOV; cos(75 deg) ~ 0.2588 > cos(82 deg) ~ 0.139 kabul edilir!
    dev = _StrDev([
        ("BAD", 0.0, [0.9, 0.0, 0.0]),  # strength <= 0 atlanir
        ("R", 100.0, [math.cos(math.radians(75.0)), 0.0, 0.0]),
    ])
    sample = read_webots_receiver(dev, fov_deg)
    assert sample.intensity is not None and sample.sees_left_led is False and sample.sees_right_led is True

    # 3. TCRT5000 5-bantli parcali mesafe kalibrasyonu monotonically azalir
    dists = [
        hom.observe_receiver_samples(None, None, tcrt5000_raw=raw).distance_m
        for raw in (75.0, 1000.0, 2400.0, 3500.0, 4000.0)
    ]
    assert all(dists[i] > dists[i + 1] for i in range(len(dists) - 1))

    # 4. Kör golge son surunme (<= 0.055 m, her iki goz kapaliyken in_creep=True), final_dock_zone turn=0,
    #    in_cone=False durdurma ve docked mandali cozulmesi
    hom_c = IRHomingController()
    hom_c.start()
    hom_c.in_creep = True
    blind_rd = IRReading(
        ir_left=0.0, ir_right=0.0, ir_diff=0.0, ir_sum=0.0, distance_m=0.045,
        bearing_rad=0.0, heading_error_rad=0.0, lateral_error_m=0.0,
        in_cone=True, tcrt5000_triggered=False, left_seen=False, right_seen=False,
    )
    v_cr, t_cr, docked_cr = hom_c.compute_commands(blind_rd)
    assert hom_c.state == "CREEP" and v_cr > 0.0 and t_cr == 0.0 and docked_cr is False

    # final dock zone (distance_m <= 0.055) goz acikken de donusu sifirlar
    zone_rd = IRReading(
        ir_left=0.4, ir_right=0.6, ir_diff=0.2, ir_sum=1.0, distance_m=0.05,
        bearing_rad=0.1, heading_error_rad=0.1, lateral_error_m=0.0,
        in_cone=True, tcrt5000_triggered=False, left_seen=True, right_seen=True,
    )
    _, t_zone, _ = hom_c.compute_commands(zone_rd)
    assert t_zone == 0.0

    # in_cone=False iken stop (0, 0, False)
    out_rd = IRReading(
        ir_left=0.5, ir_right=0.5, ir_diff=0.0, ir_sum=1.0, distance_m=0.40,
        bearing_rad=0.0, heading_error_rad=0.0, lateral_error_m=0.0,
        in_cone=False, tcrt5000_triggered=False, left_seen=True, right_seen=True,
    )
    assert hom_c.compute_commands(out_rd) == (0.0, 0.0, False)

    # docked mandali tutar ve koni + sinyal kaybinda birakir
    hom_c.docked = True
    assert hom_c.compute_commands(zone_rd) == (0.0, 0.0, True)
    lost_rd = IRReading(
        ir_left=0.0, ir_right=0.0, ir_diff=0.0, ir_sum=0.0, distance_m=0.40,
        bearing_rad=0.0, heading_error_rad=0.0, lateral_error_m=0.0,
        in_cone=False, tcrt5000_triggered=False, left_seen=False, right_seen=False,
    )
    assert hom_c.compute_commands(lost_rd)[2] is False and hom_c.docked is False
