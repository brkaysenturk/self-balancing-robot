"""
================================================================================
MODUL: 38 kHz DIFERANSIYEL IR NİRENGİ VE İSTASYONA YANAŞMA (IR HOMING)
================================================================================
Şartname Modül C kapsamında; istasyon üzerindeki 2x 38 kHz kızılötesi (IR) verici
feneri ve ortasındaki 28 mm mat siyah ayırıcı bölmeyi (Dual-Beam Septum) robotun
Katman 3 ön kenarındaki 85 mm aralıklı 2 adet TSOP2238 alıcısıyla okur.
Webots simülasyonunda yalnızca gerçek Receiver paketlerini (`b"L"` / `b"R"`) ve
TCRT5000 mesafe sensörünü kullanarak (Supervisor ground-truth verisi olmadan)
5 durumlu durum makinesiyle (`SCAN -> ALIGN -> APPROACH -> CREEP -> DOCK`)
otonom yanaşma komutlarını (`desired_v`, `desired_turn`) üretir.
================================================================================
"""

from dataclasses import dataclass, replace as dc_replace
import json
import math
import os
from pathlib import Path

from .config import CONFIG, RobotConfig
from .dc_motor_model import clamp


@dataclass(frozen=True)
class IRReading:
    """TSOP2238 alıcı gözlemi ve 38 kHz IR nirengi özeti."""

    ir_left: float               # Sol alıcı sinyal şiddeti [0.0 - 1.0]
    ir_right: float              # Sağ alıcı sinyal şiddeti [0.0 - 1.0]
    ir_diff: float               # Normalize fark: (ir_right - ir_left) / (ir_right + ir_left)
    ir_sum: float                # Toplam sinyal gücü: ir_left + ir_right
    distance_m: float            # Sensörden kestirilen istasyon mesafesi (m)
    bearing_rad: float           # Sensör diferansiyelinden kestirilen yönelim (rad)
    heading_error_rad: float     # Analitik referans için gövde açı hatası (compute_commands kullanmaz)
    lateral_error_m: float       # Analitik referans için yanal sapma (compute_commands kullanmaz)
    in_cone: bool                # 30 cm / +/-45° yaklaşma konisi veya aktif alım bölgesi
    tcrt5000_triggered: bool     # Ön tampondaki TCRT5000 yakınlık sensörü duruş eşiğinde mi?
    left_seen: bool = False      # Sol TSOP2238 alıcısı 38 kHz paket görüyor mu?
    right_seen: bool = False     # Sağ TSOP2238 alıcısı 38 kHz paket görüyor mu?
    corridor_bias: float = 0.0   # 2x IR LED + 28 mm siyah bölme koridor ofseti [-0.48, +0.48]
    sees_left_led: bool = False  # Sol IR LED (b"L") paket kimliği algılandı mı?
    sees_right_led: bool = False # Sağ IR LED (b"R") paket kimliği algılandı mı?


class IRHomingController:
    """
    2x TSOP2238 alıcı, 1x TCRT5000 yakınlık sensörü ve çift 38 kHz IR verici tabanlı
    5 durumlu (SCAN -> ALIGN -> APPROACH -> CREEP -> DOCK) gerçek sensör tabanlı kontrolcü.
    """

    def __init__(self, cfg: RobotConfig = CONFIG):
        homing_params_file = os.environ.get("HOMING_PARAMS_FILE")
        if homing_params_file:
            values = json.loads(Path(homing_params_file).read_text(encoding="utf-8"))
            allowed = {
                "kp_ir_turn",
                "kp_bearing_turn",
                "cruise_speed_mps",
                "creep_speed_mps",
                "max_homing_turn_rate",
                "dock_align_tolerance_rad",
            }
            if not isinstance(values, dict) or not values:
                raise ValueError("HOMING_PARAMS_FILE must contain a non-empty JSON object")
            unknown = set(values) - allowed
            if unknown:
                raise ValueError(f"Unknown homing parameter keys: {sorted(unknown)}")
            overrides: dict[str, float] = {}
            for key, value in values.items():
                if (
                    isinstance(value, bool)
                    or not isinstance(value, (int, float))
                    or not math.isfinite(value)
                    or float(value) <= 0.0
                ):
                    raise ValueError(f"Invalid homing parameter {key}: {value!r}")
                overrides[key] = float(value)
            cfg = dc_replace(cfg, homing=dc_replace(cfg.homing, **overrides))
        self.cfg = cfg
        self.active: bool = False
        self.docked: bool = False
        self.scan_dir: float = 1.0
        self.aligning_in_place: bool = False
        self.in_creep: bool = False
        self.state: str = "INACTIVE"
        self.ir_left_ema: float = 0.0
        self.ir_right_ema: float = 0.0
        self.corridor_bias_ema: float = 0.0
        self.odo_yaw: float = 0.0
        self._in_overlap_corridor: bool = False
        self._centerline_straightening: bool = False
        self._straighten_steps: int = 0
        self._straighten_cooldown_steps: int = 0

    def start(self) -> None:
        """IR yanaşma modunu başlatır."""
        self.active = True
        self.docked = False
        self.aligning_in_place = False
        self.in_creep = False
        self.state = "SCAN"
        self.ir_left_ema = 0.0
        self.ir_right_ema = 0.0
        self.corridor_bias_ema = 0.0
        self.odo_yaw = 0.0
        self._in_overlap_corridor = False
        self._centerline_straightening = False
        self._straighten_steps = 0
        self._straighten_cooldown_steps = 0

    def stop(self) -> None:
        """IR yanaşma modunu devre dışı bırakır."""
        self.active = False
        self.docked = False
        self.aligning_in_place = False
        self.in_creep = False
        self.state = "INACTIVE"
        self.ir_left_ema = 0.0
        self.ir_right_ema = 0.0
        self.corridor_bias_ema = 0.0
        self._in_overlap_corridor = False
        self._centerline_straightening = False
        self._straighten_steps = 0
        self._straighten_cooldown_steps = 0

    def update_odometry(self, yaw_rate: float, dt: float) -> None:
        """Yanaşma sırasında göreli dönme açısını entegre eder."""
        if not self.active:
            return
        self.odo_yaw += yaw_rate * dt

    def _read_receiver_device(self, dev: object) -> tuple[float | None, bool, bool]:
        """
        Webots Receiver kuyruğundaki her paketin payload (`b"L"` / `b"R"`) kimliğini,
        sinyal gücünü ve geliş yönünü okuyarak yoğunluk ve LED kimliklerini döndürür.
        """
        if dev is None:
            return None, False, False
        fov_half_rad = math.radians(self.cfg.homing.receiver_fov_half_deg)
        any_packet = False
        saw_left_led = False
        saw_right_led = False
        max_intensity = 0.0

        while dev.getQueueLength() > 0:
            any_packet = True
            payload: bytes = b""
            if hasattr(dev, "getBytes"):
                raw = dev.getBytes()
                if isinstance(raw, (bytes, bytearray)):
                    payload = bytes(raw)
                elif isinstance(raw, str):
                    payload = raw.encode("utf-8", errors="ignore")
            elif hasattr(dev, "getString"):
                payload = str(dev.getString()).encode("utf-8", errors="ignore")

            strength = float(dev.getSignalStrength())
            dir_vec = dev.getEmitterDirection()
            dev.nextPacket()
            if not dir_vec or len(dir_vec) < 3 or strength <= 0.0:
                continue

            cos_recv = clamp(float(dir_vec[0]), -1.0, 1.0)
            d_sq = 1.0 / max(strength, 1e-6)
            d_est = math.sqrt(d_sq)
            eff_fov_half_rad = (
                max(fov_half_rad, math.radians(82.0)) if d_est < 0.16 else fov_half_rad
            )
            cos_fov = math.cos(eff_fov_half_rad)
            if cos_recv <= cos_fov:
                continue

            recv_gain = (cos_recv - cos_fov) / (1.0 - cos_fov)
            atten = 1.0 / (1.0 + 4.5 * d_sq)
            pkt_intensity = float(clamp(recv_gain * atten, 0.0, 1.0))
            if pkt_intensity > max_intensity:
                max_intensity = pkt_intensity

            if b"L" in payload:
                saw_left_led = True
            elif b"R" in payload:
                saw_right_led = True

        if not any_packet:
            return None, False, False
        quantized = round(clamp(max_intensity, 0.0, 1.0) * 16.0) / 16.0
        return quantized, saw_left_led, saw_right_led

    def observe_webots_receivers(
        self,
        tsop_left_dev: object,
        tsop_right_dev: object,
        tcrt5000_raw: float | None = None,
    ) -> IRReading:
        """
        Yalnızca Webots donanım sensörlerinden (`tsop_left`, `tsop_right`, `tcrt5000`)
        paket kimliği (`L`/`R`), diferansiyel sinyal şiddeti ve yakınlık okur.
        Supervisor konum/yönelim verisi kullanmaz.
        """
        pkt_left, l_sees_l, l_sees_r = self._read_receiver_device(tsop_left_dev)
        pkt_right, r_sees_l, r_sees_r = self._read_receiver_device(tsop_right_dev)

        raw_left = pkt_left if pkt_left is not None else 0.0
        raw_right = pkt_right if pkt_right is not None else 0.0

        self.ir_left_ema = 0.80 * self.ir_left_ema + 0.20 * raw_left
        self.ir_right_ema = 0.80 * self.ir_right_ema + 0.20 * raw_right
        if raw_left == 0.0 and self.ir_left_ema < 1e-3:
            self.ir_left_ema = 0.0
        if raw_right == 0.0 and self.ir_right_ema < 1e-3:
            self.ir_right_ema = 0.0

        ir_left = self.ir_left_ema
        ir_right = self.ir_right_ema
        ir_sum = ir_left + ir_right
        ir_diff = (ir_right - ir_left) / (ir_sum + 1e-6) if ir_sum > 1e-4 else 0.0
        left_seen = ir_left >= 1e-3
        right_seen = ir_right >= 1e-3

        sees_left_led = l_sees_l or r_sees_l
        sees_right_led = l_sees_r or r_sees_r
        l_votes = int(l_sees_l) + int(r_sees_l)
        r_votes = int(l_sees_r) + int(r_sees_r)
        if l_votes > r_votes:
            raw_bias = 0.65 if r_votes == 0 else 0.42
        elif r_votes > l_votes:
            raw_bias = -0.65 if l_votes == 0 else -0.42
        elif (
            l_votes == 1
            and r_votes == 1
            and abs(ir_diff) >= 0.35
            and abs(self.corridor_bias_ema) > 0.12
        ):
            # Tek goz genis acida gorus alanindan dustugunde merkez koridor sanma; yon isaretini koru
            raw_bias = self.corridor_bias_ema
        else:
            raw_bias = 0.0
        self.corridor_bias_ema = 0.80 * self.corridor_bias_ema + 0.20 * raw_bias
        if abs(self.corridor_bias_ema) < 1e-3 and raw_bias == 0.0:
            self.corridor_bias_ema = 0.0

        # TCRT5000 yakınlık sensörü (~2.5 cm gerçekçi çalışma mesafesi -> >= 1800 ADC eşiği)
        tcrt5000_triggered = tcrt5000_raw is not None and tcrt5000_raw >= 1800.0
        bearing_rad = 0.55 * ir_diff

        if tcrt5000_raw is not None and tcrt5000_raw > 0.0:
            if tcrt5000_raw >= 3900.0:
                bumper_d = 0.003 * max(0.0, (4095.0 - tcrt5000_raw) / 195.0)
            elif tcrt5000_raw >= 3000.0:
                bumper_d = 0.003 + 0.009 * ((3900.0 - tcrt5000_raw) / 900.0)
            elif tcrt5000_raw >= 1800.0:
                bumper_d = 0.012 + 0.013 * ((3000.0 - tcrt5000_raw) / 1200.0)
            elif tcrt5000_raw >= 150.0:
                bumper_d = 0.025 + 0.010 * ((1800.0 - tcrt5000_raw) / 1650.0)
            else:
                bumper_d = 0.035 + 0.010 * ((150.0 - tcrt5000_raw) / 150.0)
            distance_m = bumper_d + 0.009
        elif ir_sum > 1e-3:
            norm_sum = ir_sum / max(0.35, math.cos(bearing_rad))
            distance_m = math.sqrt(
                max(0.0, (1.864 / max(0.05, min(1.864, norm_sum)) - 1.0) / 4.5)
            )
        else:
            distance_m = self.cfg.homing.max_detection_range_m

        return IRReading(
            ir_left=ir_left,
            ir_right=ir_right,
            ir_diff=ir_diff,
            ir_sum=ir_sum,
            distance_m=distance_m,
            bearing_rad=bearing_rad,
            heading_error_rad=bearing_rad,
            lateral_error_m=0.0,
            in_cone=True,
            tcrt5000_triggered=tcrt5000_triggered,
            left_seen=left_seen,
            right_seen=right_seen,
            corridor_bias=self.corridor_bias_ema,
            sees_left_led=sees_left_led,
            sees_right_led=sees_right_led,
        )

    def read_receivers(
        self,
        robot_xy: tuple[float, float],
        robot_yaw_rad: float,
        beacon_xy: tuple[float, float],
        beacon_normal_xy: tuple[float, float] = (0.0, -1.0),
        tcrt5000_raw: float | None = None,
    ) -> IRReading:
        """
        Analitik birim testler ve grafik karakterizasyonu için ideal optik TSOP2238
        geometrik modelini ve 90 derece yaklaşma konisi denetimini hesaplar.
        """
        hcfg = self.cfg.homing

        fwd_x = -math.sin(robot_yaw_rad)
        fwd_y = math.cos(robot_yaw_rad)
        right_x = math.cos(robot_yaw_rad)
        right_y = math.sin(robot_yaw_rad)

        front_x = robot_xy[0] + fwd_x * hcfg.receiver_forward_offset_m
        front_y = robot_xy[1] + fwd_y * hcfg.receiver_forward_offset_m

        dx_front = beacon_xy[0] - front_x
        dy_front = beacon_xy[1] - front_y
        dist_front = math.hypot(dx_front, dy_front)

        proj_fwd = dx_front * fwd_x + dy_front * fwd_y
        proj_right = dx_front * right_x + dy_front * right_y
        bearing_rad = math.atan2(proj_right, proj_fwd)

        bn_norm = math.hypot(beacon_normal_xy[0], beacon_normal_xy[1]) or 1.0
        bn_x = beacon_normal_xy[0] / bn_norm
        bn_y = beacon_normal_xy[1] / bn_norm

        beacon_half_rad = math.radians(hcfg.beacon_half_angle_deg)
        cos_cone = (-dx_front * bn_x - dy_front * bn_y) / max(dist_front, 1e-6)
        in_cone = (
            dist_front <= hcfg.max_detection_range_m
            and cos_cone >= math.cos(beacon_half_rad)
        )

        dock_in_x = -bn_x
        dock_in_y = -bn_y
        dock_right_x = -bn_y
        dock_right_y = bn_x

        rel_x = front_x - beacon_xy[0]
        rel_y = front_y - beacon_xy[1]
        longitudinal_m = max(0.0, rel_x * bn_x + rel_y * bn_y)
        lateral_error_m = rel_x * dock_right_x + rel_y * dock_right_y

        heading_error_rad = math.atan2(
            dock_in_x * right_x + dock_in_y * right_y,
            dock_in_x * fwd_x + dock_in_y * fwd_y,
        )

        half_space = 0.5 * hcfg.receiver_spacing_m
        cant_rad = math.radians(15.0)
        fov_half_rad = math.radians(hcfg.receiver_fov_half_deg)

        def sensor_intensity(side_sign: float) -> float:
            sx = front_x + side_sign * half_space * right_x
            sy = front_y + side_sign * half_space * right_y
            vx = beacon_xy[0] - sx
            vy = beacon_xy[1] - sy
            d = math.hypot(vx, vy)
            if d < 1e-4 or d > hcfg.max_detection_range_m:
                return 0.0

            cos_emit = (-vx * bn_x - vy * bn_y) / d
            eff_beacon_half_rad = (
                max(beacon_half_rad, math.radians(68.0)) if d < 0.15 else beacon_half_rad
            )
            if cos_emit <= math.cos(eff_beacon_half_rad):
                return 0.0
            emit_gain = (cos_emit - math.cos(eff_beacon_half_rad)) / (
                1.0 - math.cos(eff_beacon_half_rad)
            )

            look_angle = side_sign * cant_rad
            look_x = fwd_x * math.cos(look_angle) + right_x * math.sin(look_angle)
            look_y = fwd_y * math.cos(look_angle) + right_y * math.sin(look_angle)

            eff_fov_half_rad = max(fov_half_rad, math.radians(82.0)) if d < 0.15 else fov_half_rad
            cos_recv = (vx * look_x + vy * look_y) / d
            if cos_recv <= math.cos(eff_fov_half_rad):
                return 0.0
            recv_gain = (cos_recv - math.cos(eff_fov_half_rad)) / (1.0 - math.cos(eff_fov_half_rad))

            atten = 1.0 / (1.0 + 4.5 * (d ** 2))
            return float(clamp(emit_gain * recv_gain * atten, 0.0, 1.0))

        ir_left = sensor_intensity(-1.0)
        ir_right = sensor_intensity(+1.0)
        ir_sum = ir_left + ir_right
        ir_diff = (ir_right - ir_left) / (ir_sum + 1e-6) if ir_sum > 1e-4 else 0.0

        septum_half_corridor_m = 0.007 + 0.038 * longitudinal_m
        left_led_vis = clamp(0.5 - 0.5 * (lateral_error_m / max(1e-3, septum_half_corridor_m)), 0.0, 1.0)
        right_led_vis = clamp(0.5 + 0.5 * (lateral_error_m / max(1e-3, septum_half_corridor_m)), 0.0, 1.0)
        corridor_bias = 0.48 * (left_led_vis - right_led_vis) / max(1e-3, left_led_vis + right_led_vis)

        tcrt5000_triggered = (
            tcrt5000_raw >= 1800.0
            if tcrt5000_raw is not None
            else (dist_front <= hcfg.dock_stop_distance_m)
        )

        return IRReading(
            ir_left=ir_left,
            ir_right=ir_right,
            ir_diff=ir_diff,
            ir_sum=ir_sum,
            distance_m=dist_front,
            bearing_rad=bearing_rad,
            heading_error_rad=heading_error_rad,
            lateral_error_m=lateral_error_m,
            in_cone=in_cone,
            tcrt5000_triggered=tcrt5000_triggered,
            left_seen=ir_left >= 1e-3,
            right_seen=ir_right >= 1e-3,
            corridor_bias=corridor_bias,
            sees_left_led=left_led_vis > 0.05,
            sees_right_led=right_led_vis > 0.05,
        )

    def compute_commands(self, reading: IRReading) -> tuple[float, float, bool]:
        """
        Yalnızca sensör gözlemlerinden (`ir_left`, `ir_right`, `ir_diff`, `ir_sum`,
        `left_seen`, `right_seen`, `corridor_bias`, `tcrt5000_triggered`, `in_cone`)
        5 durumlu durum makinesiyle (`SCAN -> ALIGN -> APPROACH -> CREEP -> DOCK`)
        komut üretir. Gerçek dünya açısı (`heading_error_rad`) veya yanal sapma
        (`lateral_error_m`) kullanmaz.
        """
        hcfg = self.cfg.homing

        if not self.active:
            self.state = "INACTIVE"
            return 0.0, 0.0, False

        if reading.tcrt5000_triggered:
            self.state = "DOCK"
            self.docked = True
            self.aligning_in_place = False
            return 0.0, 0.0, True

        if self.docked and (reading.in_cone or reading.ir_sum >= 0.10):
            self.state = "DOCK"
            return 0.0, 0.0, True

        self.docked = False

        left_seen = reading.left_seen or (reading.ir_left >= 1e-3)
        right_seen = reading.right_seen or (reading.ir_right >= 1e-3)

        # TCRT5000 on-yansima bolgesinde (<= 5.5 cm) 28 mm bolme golgesi nedeniyle
        # iki TSOP2238 gozu birden kararabilir; bu durumda SCAN'e gecip donmek yerine
        # hold esiginin ustunde duz son surunme ile kenetlenmeyi tamamla.
        if self.in_creep and reading.distance_m <= 0.055:
            self.state = "CREEP"
            final_creep_mps = max(0.013, self.cfg.control.hold_cmd_threshold + 0.003)
            return final_creep_mps, 0.0, False

        # Durum 1 — SCAN: İki TSOP2238 gözü de ışığı görmüyorsa olduğu yerde tarar.
        if (not left_seen and not right_seen) or reading.ir_sum < 1e-3:
            self.state = "SCAN"
            self.aligning_in_place = True
            self.in_creep = False
            return 0.0, self.scan_dir * hcfg.search_turn_rate, False

        if not reading.in_cone:
            return 0.0, 0.0, False

        if abs(reading.ir_diff) > 0.05:
            self.scan_dir = 1.0 if reading.ir_diff >= 0.0 else -1.0

        # Durum 2 — ALIGN: Tek göz görüyorsa veya tarama sonrası çift göz oturana dek yerinde döner.
        if not (left_seen and right_seen):
            if not self.in_creep and reading.ir_sum < 0.55:
                self.aligning_in_place = True

        if self._in_overlap_corridor:
            self._in_overlap_corridor = abs(reading.corridor_bias) < 0.18
        else:
            self._in_overlap_corridor = (
                abs(reading.corridor_bias) < 0.12
                and left_seen
                and right_seen
                and abs(reading.ir_diff) < 0.45
            )
        in_overlap_corridor = self._in_overlap_corridor

        align_exit_diff = max(0.06, min(0.35, hcfg.dock_align_tolerance_rad * 4.0))
        # Durum 3 & 4 — APPROACH / CREEP: Ortusme koridorunda veya son 12 cm'de CREEP moduna gec
        if (
            in_overlap_corridor
            and left_seen
            and right_seen
            and not self.aligning_in_place
            and reading.distance_m <= hcfg.slowdown_distance_m
        ) or reading.distance_m <= 0.12:
            self.in_creep = True

        if self.aligning_in_place:
            # ALIGN sirasinda corridor_bias eklenmez; tek goz yakaladiginda
            # 0.55*ir_diff + 1.00*corridor_bias iptaliyle kilitlenmeyi onler.
            turn_err = clamp(1.20 * reading.ir_diff, -math.pi, math.pi)
        elif in_overlap_corridor:
            turn_err = clamp(1.35 * reading.ir_diff, -math.pi, math.pi)
        else:
            turn_err = clamp(
                0.55 * reading.ir_diff + 1.00 * reading.corridor_bias,
                -math.pi,
                math.pi,
            )

        if (
            self.aligning_in_place
            and (left_seen and right_seen)
            and abs(reading.ir_diff) <= align_exit_diff
        ):
            self.aligning_in_place = False

        turn_gain = (
            hcfg.kp_ir_turn
            if (self.aligning_in_place or in_overlap_corridor)
            else hcfg.kp_bearing_turn
        )
        desired_turn = clamp(
            turn_gain * turn_err,
            -hcfg.max_homing_turn_rate,
            hcfg.max_homing_turn_rate,
        )
        rotate_first = abs(turn_err) > 0.85
        # Son 4.5 cm'de (TCRT5000 on-yansima ve yakin alan bolgesi) LED'lere cok yakin olundugu icin
        # paralaks ve 28 mm bolme golgesinden kaynakli yalanci ir_diff nedeniyle sert donus yapma
        in_final_dock_zone = reading.distance_m <= 0.055
        if in_final_dock_zone:
            desired_turn = 0.0
        elif in_overlap_corridor and self.in_creep and not self.aligning_in_place and abs(turn_err) < 0.015:
            desired_turn = 0.0

        self._straighten_cooldown_steps = max(0, self._straighten_cooldown_steps - 1)
        can_straighten = (
            in_overlap_corridor
            and self.in_creep
            and not in_final_dock_zone
            and self._straighten_cooldown_steps == 0
        )
        straighten_exit = max(0.03, min(0.08, hcfg.dock_align_tolerance_rad * 1.4))
        straighten_enter = max(
            straighten_exit + 0.03, min(0.14, hcfg.dock_align_tolerance_rad * 2.5)
        )
        if not can_straighten:
            self._centerline_straightening = False
        elif self._centerline_straightening:
            self._centerline_straightening = abs(reading.ir_diff) > straighten_exit
        else:
            self._centerline_straightening = abs(reading.ir_diff) > straighten_enter

        if self._centerline_straightening:
            self._straighten_steps += 1
            if self._straighten_steps >= 120:
                self._centerline_straightening = False
                self._straighten_steps = 0
                self._straighten_cooldown_steps = 120
        else:
            self._straighten_steps = 0
        centerline_straighten = self._centerline_straightening

        if self.aligning_in_place or rotate_first:
            self.state = "ALIGN"
            desired_v = 0.0
        elif centerline_straighten:
            self.state = "CREEP"
            desired_v = 0.0
        elif self.in_creep:
            self.state = "CREEP"
            corridor_gate = (
                1.0
                if in_overlap_corridor
                else clamp(1.0 - 1.3 * abs(reading.corridor_bias), 0.32, 1.0)
            )
            desired_v = max(
                0.020,
                hcfg.creep_speed_mps
                * corridor_gate
                * max(0.35, math.cos(turn_err * 2.0)),
            )
            # Hold esigi (hold_cmd_threshold = 0.010 m/s) altina dusmeden yumusak son surunme hizi (1.3 cm/s)
            if reading.distance_m <= 0.055:
                final_creep_mps = max(0.013, self.cfg.control.hold_cmd_threshold + 0.003)
                desired_v = min(desired_v, final_creep_mps)
        else:
            self.state = "APPROACH"
            corridor_gate = (
                1.0
                if in_overlap_corridor
                else clamp(1.0 - 1.1 * abs(reading.corridor_bias), 0.35, 1.0)
            )
            desired_v = max(
                0.024,
                hcfg.cruise_speed_mps
                * corridor_gate
                * max(0.35, math.cos(turn_err * 1.5)),
            )

        return desired_v, desired_turn, False
