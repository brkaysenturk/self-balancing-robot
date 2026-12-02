"""
Webots robot ve IR beacon kontrolculeri icin Webots runtime gerektirmeyen birim testleri.
"""

from __future__ import annotations

import importlib.util
import sys
import types
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
ROBOT_CTRL_PATH = ROOT / "webots" / "controllers" / "webots_self_balancing_robot" / "webots_self_balancing_robot.py"
BEACON_CTRL_PATH = ROOT / "webots" / "controllers" / "ir_beacon" / "ir_beacon.py"


def _load_controller_module(monkeypatch: pytest.MonkeyPatch, module_name: str, path: Path, controller_pkg: types.ModuleType):
    monkeypatch.setitem(sys.modules, "controller", controller_pkg)
    spec = importlib.util.spec_from_file_location(module_name, path)
    assert spec is not None and spec.loader is not None
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


class _FakeField:
    def __init__(self, initial=None):
        self.value = initial
        self.calls: list[object] = []

    def getSFVec3f(self):
        return list(self.value)

    def setSFVec3f(self, val):
        self.value = list(val)
        self.calls.append(list(val))

    def getSFRotation(self):
        return list(self.value)

    def setSFRotation(self, val):
        self.value = list(val)
        self.calls.append(list(val))

    def setSFFloat(self, val):
        self.value = float(val)
        self.calls.append(float(val))

    def getSFFloat(self):
        return float(self.value)

    def getSFNode(self):
        return self.value

    def getMFNode(self, _idx: int):
        return self.value[0] if isinstance(self.value, list) and self.value else None

    def getCount(self):
        return len(self.value) if isinstance(self.value, list) else 0

    def setMFVec3f(self, idx: int, val):
        if isinstance(self.value, list) and 0 <= idx < len(self.value):
            self.value[idx] = list(val)


class _FakeNode:
    def __init__(self, pos=None, orient=None, fields=None):
        self._pos = list(pos or [0.0, 0.0, 0.1])
        self._orient = list(orient or [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0])
        self._fields = dict(fields or {})
        self.forces: list[tuple[list[float], list[float] | None]] = []
        self.reset_count = 0

    def getPosition(self):
        return list(self._pos)

    def getOrientation(self):
        return list(self._orient)

    def getVelocity(self):
        return [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]

    def getField(self, name: str):
        return self._fields.get(name)

    def addForceWithOffset(self, force, offset, relative):
        self.forces.append((list(force), list(offset)))

    def addForce(self, force, relative):
        self.forces.append((list(force), None))

    def resetPhysics(self):
        self.reset_count += 1


class _FakeDevice:
    def __init__(self, name: str):
        self.name = name
        self.torques: list[float] = []
        self.enabled = False
        self.packets: list[bytes] = []

    def enable(self, _timestep: int):
        self.enabled = True

    def getRollPitchYaw(self):
        return [0.0, 0.02, 0.0]

    def getValues(self):
        if "accel" in self.name:
            return [0.0, 0.0, 9.81]
        return [0.0, 0.0, 0.0]

    def getValue(self):
        return 0.0

    def setPosition(self, _val):
        pass

    def setVelocity(self, _val):
        pass

    def setTorque(self, val: float):
        self.torques.append(float(val))

    def getQueueLength(self):
        return 0

    def send(self, payload: bytes):
        self.packets.append(bytes(payload))


class _FakeKeyboard:
    UP = 315
    DOWN = 317
    LEFT = 314
    RIGHT = 316

    def __init__(self, script_keys=None):
        self._queue: list[int] = []
        self._script = list(script_keys or [])
        self._step = 0

    def enable(self, _timestep: int):
        pass

    def advance_step(self):
        self._queue = list(self._script[self._step]) if self._step < len(self._script) else []
        self._step += 1

    def getKey(self) -> int:
        return self._queue.pop(0) if self._queue else -1


def _build_fake_controller_pkg(script_keys=None, max_steps: int = 30, box_pos=None):
    kbd = _FakeKeyboard(script_keys)
    devices: dict[str, _FakeDevice] = {
        name: _FakeDevice(name)
        for name in (
            "imu", "gyro", "accel", "left_encoder", "right_encoder",
            "left_motor", "right_motor", "tsop_left", "tsop_right",
            "tcrt5000", "ir_emitter_left", "ir_emitter_right",
        )
    }
    devices["left_motor"].setAvailableTorque = lambda _v: None
    devices["right_motor"].setAvailableTorque = lambda _v: None
    physics_node = _FakeNode(
        fields={
            "mass": _FakeField(1.0),
            "centerOfMass": _FakeField([[0.0, 0.0, 0.0]]),
        }
    )
    robot_node = _FakeNode(
        pos=[0.0, 0.0, 0.1],
        fields={
            "translation": _FakeField([0.0, 0.0, 0.1]),
            "rotation": _FakeField([0.0, 1.0, 0.0, 0.0]),
            "physics": _FakeField(physics_node),
        },
    )
    aspirin_node = _FakeNode(
        pos=box_pos or [0.0, 0.0, 0.18],
        fields={
            "translation": _FakeField(box_pos or [0.0, 0.0, 0.18]),
            "rotation": _FakeField([0.0, 1.0, 0.0, 0.0]),
        },
    )
    dock_node = _FakeNode(pos=[0.0, -0.5, 0.05])
    led_base = _FakeField([0.2, 0.2, 0.2])
    led_emissive = _FakeField([0.0, 0.0, 0.0])

    class _FakeSupervisor:
        latest = None

        def __init__(self):
            _FakeSupervisor.latest = self
            self._steps = 0
            self.labels: list[tuple[int, str]] = []
            self.quit_codes: list[int] = []
            self.devices = devices
            self.robot_node = robot_node
            self.aspirin_node = aspirin_node
            self.led_base = led_base

        def getBasicTimeStep(self):
            return 10

        def getDevice(self, name: str):
            return devices[name]

        def getKeyboard(self):
            return kbd

        def getSelf(self):
            return robot_node

        def getFromDef(self, name: str):
            return {
                "self_balancing_robot": robot_node,
                "aspirin_box": aspirin_node,
                "ir_dock_station": dock_node,
                "dock_led_base": led_base,
                "dock_led_emissive": led_emissive,
            }.get(name)

        def setLabel(self, label_id: int, text: str, *_args):
            self.labels.append((label_id, text))

        def step(self, _timestep: int) -> int:
            if self._steps >= max_steps:
                return -1
            self._steps += 1
            kbd.advance_step()
            return 0

        def simulationQuit(self, code: int):
            self.quit_codes.append(int(code))

    class _FakeRobot:
        latest = None

        def __init__(self):
            _FakeRobot.latest = self
            self._steps = 0
            self.devices = devices

        def getBasicTimeStep(self):
            return 10

        def getDevice(self, name: str):
            return devices[name]

        def step(self, _timestep: int) -> int:
            if self._steps >= max_steps:
                return -1
            self._steps += 1
            return 0

    pkg = types.ModuleType("controller")
    pkg.Supervisor = _FakeSupervisor
    pkg.Robot = _FakeRobot
    pkg.Keyboard = _FakeKeyboard
    return pkg


@pytest.mark.unit
def test_parse_simulated_key_and_passive_mode_regression(monkeypatch: pytest.MonkeyPatch, tmp_path: Path) -> None:
    pkg = _build_fake_controller_pkg(max_steps=30)
    mod = _load_controller_module(monkeypatch, "unit_webots_sbr_ctrl", ROBOT_CTRL_PATH, pkg)

    assert mod.parse_simulated_key(10, "") == 0
    seq = "5:W,10:UP,15:S,20:LEFT,25:RIGHT,30:H,35:M,40:O,45:SPACE"
    assert mod.parse_simulated_key(4, seq) == 0
    assert mod.parse_simulated_key(5, seq) == ord("W")
    assert mod.parse_simulated_key(10, seq) == ord("W")
    assert mod.parse_simulated_key(15, seq) == ord("S")
    assert mod.parse_simulated_key(20, seq) == ord("A")
    assert mod.parse_simulated_key(25, seq) == ord("D")
    assert mod.parse_simulated_key(30, seq) == ord("H")
    assert mod.parse_simulated_key(35, seq) == ord("M")
    assert mod.parse_simulated_key(40, seq) == ord("O")
    assert mod.parse_simulated_key(45, seq) == ord(" ")

    # Regression for passive mode >= 20 steps: pwm_left/pwm_right must be initialized
    monkeypatch.setenv("ROBOT_PASSIVE_TEST", "1")
    monkeypatch.setenv("WEBOTS_TEST_STEPS", "25")
    monkeypatch.setenv("PID_LOG_PATH", str(tmp_path / "passive_tel.csv"))
    monkeypatch.setenv("PID_EVALUATION_PATH", str(tmp_path / "passive_eval.csv"))
    monkeypatch.delenv("TEST_DRIVE_COMMANDS", raising=False)
    monkeypatch.delenv("TEST_PUSH_COMMANDS", raising=False)
    mod.main()

    sup = pkg.Supervisor.latest
    assert sup.quit_codes == [0]
    assert all(t == 0.0 for t in sup.devices["left_motor"].torques)
    assert (tmp_path / "passive_eval.csv").is_file()


@pytest.mark.unit
def test_webots_controller_keyboard_toggles_homing_reset_push_and_beacon(
    monkeypatch: pytest.MonkeyPatch, tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    # Step sequence: [M] mode toggle, [O] DOB toggle, [H] homing start, [P] push, [R] reset
    script_keys = [[] for _ in range(42)]
    script_keys[1] = [ord("M")]
    script_keys[3] = [ord("O")]
    script_keys[5] = [ord("H")]
    script_keys[8] = [ord("P")]
    script_keys[15] = [ord("R")]
    pkg = _build_fake_controller_pkg(
        script_keys=script_keys,
        max_steps=45,
        box_pos=[0.0, 0.5, 0.18],  # triggers body-frame payload drop alert once
    )
    mod = _load_controller_module(monkeypatch, "unit_webots_sbr_ctrl_active", ROBOT_CTRL_PATH, pkg)

    monkeypatch.setenv("ROBOT_PASSIVE_TEST", "0")
    monkeypatch.setenv("ROBOT_CONTROLLER", "pid")
    monkeypatch.setenv("ROBOT_ENABLE_DOB", "1")
    monkeypatch.setenv("WEBOTS_TEST_STEPS", "25")
    monkeypatch.setenv("TEST_PUSH_COMMANDS", "10:1.5")
    monkeypatch.setenv("PID_LOG_PATH", str(tmp_path / "active_tel.csv"))
    monkeypatch.setenv("PID_EVALUATION_PATH", str(tmp_path / "active_eval.csv"))
    monkeypatch.delenv("TEST_DRIVE_COMMANDS", raising=False)
    mod.main()

    out = capsys.readouterr().out
    assert "[MOD] Switched to LQI Controller" in out
    assert "[DOB] DOB disabled" in out
    assert "[IR HOMING]" in out
    assert "[DURTME]" in out
    assert "[SIFIRLAMA]" in out
    assert "Ilac kutusu hazneden dustu!" in out
    sup = pkg.Supervisor.latest
    assert sup.robot_node.reset_count >= 1
    assert len(sup.robot_node.forces) >= 2
    assert sup.quit_codes == [0]

    # Test IR beacon controller emits alternating L/R packets every step
    beacon_pkg = _build_fake_controller_pkg(max_steps=4)
    beacon_mod = _load_controller_module(monkeypatch, "unit_webots_ir_beacon", BEACON_CTRL_PATH, beacon_pkg)
    beacon_mod.main()
    rb = beacon_pkg.Robot.latest
    assert rb.devices["ir_emitter_left"].packets == [b"L", b"L", b"L", b"L"]
    assert rb.devices["ir_emitter_right"].packets == [b"R", b"R", b"R", b"R"]
