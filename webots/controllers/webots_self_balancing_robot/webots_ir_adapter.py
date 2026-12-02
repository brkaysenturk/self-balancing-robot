"""
Webots `Receiver` donanim adaptor katmani.
Webots `getQueueLength`/`getBytes`/`getSignalStrength`/`getEmitterDirection`/`nextPacket`
cagrilarini cekirdek `self_balancing_robot.ir_homing` sinifindan ayirir.
"""

from __future__ import annotations

from typing import Any

from self_balancing_robot.ir_homing import (
    IRHomingController,
    IRReading,
    IRReceiverSample,
    decode_ir_packets,
)


def read_webots_receiver(dev: Any, fov_half_deg: float) -> IRReceiverSample:
    """Webots `Receiver` kuyrugundaki paketleri bosaltip `IRReceiverSample` uretir."""
    if dev is None:
        return IRReceiverSample(intensity=None, sees_left_led=False, sees_right_led=False)

    packets: list[tuple[bytes | bytearray | str, float, Any]] = []
    while dev.getQueueLength() > 0:
        payload: bytes | bytearray | str = b""
        if hasattr(dev, "getBytes"):
            raw = dev.getBytes()
            if isinstance(raw, (bytes, bytearray, str)):
                payload = raw
        elif hasattr(dev, "getString"):
            payload = str(dev.getString())
        strength = float(dev.getSignalStrength())
        dir_vec = dev.getEmitterDirection()
        dev.nextPacket()
        packets.append((payload, strength, dir_vec))

    return decode_ir_packets(packets, fov_half_deg=fov_half_deg)


def observe_webots_receivers(
    homing: IRHomingController,
    tsop_left_dev: Any,
    tsop_right_dev: Any,
    tcrt5000_raw: float | None = None,
) -> IRReading:
    """Sol/sag Webots `Receiver` cihazlarini okuyup `homing.observe_receiver_samples()` cagirir."""
    fov_half_deg = homing.cfg.homing.receiver_fov_half_deg
    left_sample = read_webots_receiver(tsop_left_dev, fov_half_deg=fov_half_deg)
    right_sample = read_webots_receiver(tsop_right_dev, fov_half_deg=fov_half_deg)
    return homing.observe_receiver_samples(
        left_sample,
        right_sample,
        tcrt5000_raw=tcrt5000_raw,
    )
