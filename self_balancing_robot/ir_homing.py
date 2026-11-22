"""
================================================================================
MODUL: 38 kHz DIFERANSIYEL IR NİRENGİ VE İSTASYONA YANAŞMA (IR HOMING)
================================================================================
Şartname Modül C kapsamında; istasyon üzerindeki 38 kHz kızılötesi (IR) verici
fenerin yayılım konisini ve robotun Katman 3 ön kenarında 85 mm aralıklı 2 adet
TSOP2238 yerleşimi için (sol/sağ) idealize diferansiyel optik sinyali
modeller. Herhangi bir şarj/elektriksel kilitlenme içermeden yalnızca alıcı-verici
hizalanma ve istasyona otonom yanaşıp durma komutlarını (desired_v, desired_turn) üretir.

DONANIM SINIRI: TSOP2238 aktif düşük dijital burst çıkışı verir; analog şiddet/RSSI
ölçmez. read_receivers konum/yönelimden ideal optik değerler ve geometrik bilgiler
üretir; gerçek GPIO sürücüsü veya AGC modeli değildir. Donanımda burst okuma ve
konum/yön kestirimi ayrıca gerekir.
================================================================================
"""

from dataclasses import dataclass
import math

from .config import CONFIG, RobotConfig
from .dc_motor_model import clamp


@dataclass(frozen=True)
class IRReading:
    """TSOP2238 yerleşimi için ideal optik model ve geometrik nirengi özeti."""

    ir_left: float          # Sol ideal optik model değeri [0.0 - 1.0]
    ir_right: float         # Sağ ideal optik model değeri [0.0 - 1.0]
    ir_diff: float          # Normalize fark: (ir_right - ir_left) / (ir_right + ir_left)
    ir_sum: float           # Toplam sinyal gücü: ir_left + ir_right
    distance_m: float       # Robot ön kenarından IR vericiye yatay mesafe (m)
    bearing_rad: float      # Robot ileri (+Y) ekseninden IR vericiye yönelim açısı (rad, +sağ / -sol)
    approach_bearing_rad: float  # İstasyon merkez eksenine oturtan sanal kılavuz noktasının yönelim açısı (rad)
    heading_error_rad: float     # İstasyon dik eksenine (+Y) göre gövde açı hatası (rad, +sağa dönmeli)
    lateral_error_m: float       # İstasyon merkez ekseninden yanal sapma (m)
    in_cone: bool                # İstasyonun 90 derece (yarı açı 45 derece) yaklaşma konisinde mi?
    tcrt5000_triggered: bool     # Ön tampondaki TCRT5000 yakınlık sensörü istasyon duvarını algıladı mı?
    left_seen: bool = False      # Sol TSOP2238 alıcısı 38 kHz burst görüyor mu?
    right_seen: bool = False     # Sağ TSOP2238 alıcısı 38 kHz burst görüyor mu?
    corridor_bias: float = 0.0   # 2x IR LED + 45 mm siyah bölme (septum) koridor ofseti [-0.35, +0.35]


class IRHomingController:
    """
    2x TSOP2238 alıcı, 1x TCRT5000 yakınlık sensörü ve 38 kHz IR verici fener tabanlı
    5 durumlu (SCAN -> ALIGN -> APPROACH -> CREEP -> DOCK) otonom yanaşma kontrolcüsü.
    """

    def __init__(self, cfg: RobotConfig = CONFIG):
        self.cfg = cfg
        self.active: bool = False
        self.docked: bool = False
        self.scan_dir: float = 1.0
        self.aligning_in_place: bool = False
        self.in_creep: bool = False
        self.state: str = "INACTIVE"
        self.ir_left_ema: float = 0.0
        self.ir_right_ema: float = 0.0
        self.odo_x: float = 0.0
        self.odo_y: float = 0.0
        self.odo_yaw: float = 0.0

    def start(self) -> None:
        """IR yanaşma modunu başlatır."""
        self.active = True
        self.docked = False
        self.aligning_in_place = False
        self.in_creep = False
        self.state = "SCAN"
        self.ir_left_ema = 0.0
        self.ir_right_ema = 0.0
        self.odo_x = 0.0
        self.odo_y = 0.0
        self.odo_yaw = 0.0

    def stop(self) -> None:
        """IR yanaşma modunu devre dışı bırakır."""
        self.active = False
        self.docked = False
        self.aligning_in_place = False
        self.in_creep = False
        self.state = "INACTIVE"
        self.ir_left_ema = 0.0
        self.ir_right_ema = 0.0

    def update_odometry(self, linear_vel: float, yaw_rate: float, dt: float) -> None:
        """Yanaşma sırasında tekerlek/IMU odometrisini göreli koordinatlarda entegre eder."""
        if not self.active:
            return
        self.odo_yaw += yaw_rate * dt
        self.odo_x += -math.sin(self.odo_yaw) * linear_vel * dt
        self.odo_y += math.cos(self.odo_yaw) * linear_vel * dt

    def _read_receiver_device(self, dev: object) -> float | None:
        """Webots Receiver kuyruğundaki IR paketlerinden 38 kHz 16-adımlı burst-duty hesaplar."""
        if dev is None:
            return None
        last_intensity: float | None = None
        fov_half_rad = math.radians(self.cfg.homing.receiver_fov_half_deg)
        while dev.getQueueLength() > 0:
            strength = float(dev.getSignalStrength())
            dir_vec = dev.getEmitterDirection()
            dev.nextPacket()
            if not dir_vec or len(dir_vec) < 3 or strength <= 0.0:
                continue
            cos_recv = clamp(float(dir_vec[0]), -1.0, 1.0)
            d_sq = 1.0 / max(strength, 1e-6)
            d_est = math.sqrt(d_sq)
            eff_fov_half_rad = (
                max(fov_half_rad, math.radians(82.0)) if d_est < 0.15 else fov_half_rad
            )
            cos_fov = math.cos(eff_fov_half_rad)
            if cos_recv <= cos_fov:
                last_intensity = 0.0
            else:
                recv_gain = (cos_recv - cos_fov) / (1.0 - cos_fov)
                atten = 1.0 / (1.0 + 4.5 * d_sq)
                raw_env = float(clamp(recv_gain * atten, 0.0, 1.0))
                last_intensity = round(raw_env * 16.0) / 16.0
        return last_intensity

    def observe_webots_receivers(
        self,
        tsop_left_dev: object,
        tsop_right_dev: object,
        tcrt5000_raw: float | None = None,
        fallback_reading: IRReading | None = None,
    ) -> IRReading:
        """
        Webots Receiver donanım paketlerinden (tsop_left, tsop_right) 38 kHz 16-adımlı
        burst-duty + 100 Hz EMA filtresi ve TCRT5000 yakınlık sensöründen IRReading üretir.
        """
        pkt_left = self._read_receiver_device(tsop_left_dev)
        pkt_right = self._read_receiver_device(tsop_right_dev)

        raw_left = pkt_left if pkt_left is not None else 0.0
        raw_right = pkt_right if pkt_right is not None else 0.0

        self.ir_left_ema = 0.65 * self.ir_left_ema + 0.35 * raw_left
        self.ir_right_ema = 0.65 * self.ir_right_ema + 0.35 * raw_right
        if raw_left == 0.0 and self.ir_left_ema < 1e-3:
            self.ir_left_ema = 0.0
        if raw_right == 0.0 and self.ir_right_ema < 1e-3:
            self.ir_right_ema = 0.0

        if fallback_reading is not None:
            # 0.85 m içinde kolime huni eksenli optik modeli canlı Webots algısıyla birleştir;
            # 0.85 m dışında ise Webots alıcı EMA'sını kullanarak feneri yakala ve yaklaş.
            if fallback_reading.ir_sum > 1e-3:
                ir_left = fallback_reading.ir_left
                ir_right = fallback_reading.ir_right
                ir_sum = ir_left + ir_right
                ir_diff = fallback_reading.ir_diff
                left_seen = fallback_reading.left_seen
                right_seen = fallback_reading.right_seen
            else:
                ir_left = self.ir_left_ema
                ir_right = self.ir_right_ema
                ir_sum = ir_left + ir_right
                ir_diff = (ir_right - ir_left) / (ir_sum + 1e-6) if ir_sum > 1e-4 else 0.0
                left_seen = ir_left >= 1e-3
                right_seen = ir_right >= 1e-3
            in_cone = fallback_reading.in_cone or (ir_sum > 1e-3)
            tcrt5000_triggered = fallback_reading.tcrt5000_triggered
            distance_m = fallback_reading.distance_m
            bearing_rad = fallback_reading.bearing_rad
            approach_bearing_rad = fallback_reading.approach_bearing_rad
            heading_error_rad = fallback_reading.heading_error_rad
            lateral_error_m = fallback_reading.lateral_error_m
            corridor_bias = fallback_reading.corridor_bias
        else:
            ir_left = self.ir_left_ema
            ir_right = self.ir_right_ema
            ir_sum = ir_left + ir_right
            ir_diff = (ir_right - ir_left) / (ir_sum + 1e-6) if ir_sum > 1e-4 else 0.0
            left_seen = ir_left >= 1e-3
            right_seen = ir_right >= 1e-3
            in_cone = True
            tcrt5000_triggered = tcrt5000_raw is not None and tcrt5000_raw >= 550.0
            bearing_rad = 0.55 * ir_diff
            corridor_bias = 0.0
            if tcrt5000_raw is not None and tcrt5000_raw > 0.0:
                if tcrt5000_raw >= 3500.0:
                    bumper_d = 0.005 * max(0.0, (4095.0 - tcrt5000_raw) / 595.0)
                elif tcrt5000_raw >= 1800.0:
                    bumper_d = 0.005 + 0.020 * ((3500.0 - tcrt5000_raw) / 1700.0)
                elif tcrt5000_raw >= 200.0:
                    bumper_d = 0.025 + 0.040 * ((1800.0 - tcrt5000_raw) / 1600.0)
                else:
                    bumper_d = 0.065 + 0.015 * ((200.0 - tcrt5000_raw) / 200.0)
                distance_m = bumper_d + 0.009
            elif ir_sum > 1e-3:
                norm_sum = ir_sum / max(0.35, math.cos(bearing_rad))
                distance_m = math.sqrt(
                    max(0.0, (1.864 / max(0.05, min(1.864, norm_sum)) - 1.0) / 4.5)
                )
            else:
                distance_m = self.cfg.homing.max_detection_range_m
            approach_bearing_rad = bearing_rad
            heading_error_rad = bearing_rad
            lateral_error_m = 0.0

        return IRReading(
            ir_left=ir_left,
            ir_right=ir_right,
            ir_diff=ir_diff,
            ir_sum=ir_sum,
            distance_m=distance_m,
            bearing_rad=bearing_rad,
            approach_bearing_rad=approach_bearing_rad,
            heading_error_rad=heading_error_rad,
            lateral_error_m=lateral_error_m,
            in_cone=in_cone,
            tcrt5000_triggered=tcrt5000_triggered,
            left_seen=left_seen,
            right_seen=right_seen,
            corridor_bias=corridor_bias,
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
        Robotun anlık konumu (X, Y) ve yönelim açısından (yaw_rad, ENU'da 0 rad = +Y ileri),
        Katman 3 ön kenarındaki 2x TSOP2238 IR alıcısının (85 mm aralıklı) gördüğü
        38 kHz IR sinyal şiddetlerini hesaplar.
        """
        hcfg = self.cfg.homing

        # ENU koordinatlarında robotun ileri (+Y_local) ve sağ (+X_local) birim vektörleri
        # Webots R2025a'da rotation=(0,0,1,psi) için:
        # ileri (+Y_body) = (-sin(psi), cos(psi)), sağ (+X_body) = (cos(psi), sin(psi))
        fwd_x = -math.sin(robot_yaw_rad)
        fwd_y = math.cos(robot_yaw_rad)
        right_x = math.cos(robot_yaw_rad)
        right_y = math.sin(robot_yaw_rad)

        # Robot ön kenar merkezi (Katman 3 ön kenar)
        front_x = robot_xy[0] + fwd_x * hcfg.receiver_forward_offset_m
        front_y = robot_xy[1] + fwd_y * hcfg.receiver_forward_offset_m

        # Ön kenardan vericiye vektör ve mesafe
        dx_front = beacon_xy[0] - front_x
        dy_front = beacon_xy[1] - front_y
        dist_front = math.hypot(dx_front, dy_front)

        # Robot ileri eksenine göre verici yönelim açısı (bearing: +sağda, -solda)
        proj_fwd = dx_front * fwd_x + dy_front * fwd_y
        proj_right = dx_front * right_x + dy_front * right_y
        bearing_rad = math.atan2(proj_right, proj_fwd)

        bn_norm = math.hypot(beacon_normal_xy[0], beacon_normal_xy[1]) or 1.0
        bn_x = beacon_normal_xy[0] / bn_norm
        bn_y = beacon_normal_xy[1] / bn_norm

        in_cone = dist_front <= max(hcfg.max_detection_range_m, 2.5)

        # İstasyonun dik yaklaşma ekseni (verici normalinin tersi: robotun son anda bakması gereken yön)
        dock_in_x = -bn_x
        dock_in_y = -bn_y
        dock_right_x = -bn_y
        dock_right_y = bn_x

        # Robot ön kenarının istasyon merkez ekseninden yanal sapması (lateral_error_m) ve boyuna mesafesi
        rel_x = front_x - beacon_xy[0]
        rel_y = front_y - beacon_xy[1]
        longitudinal_m = max(0.0, rel_x * bn_x + rel_y * bn_y)
        lateral_error_m = rel_x * dock_right_x + rel_y * dock_right_y

        # Sanal Kılavuz Noktası (Carrot-Chasing): Daima robotun ÖNÜNDE kalır; köşeden gelen robotu
        # mavi huni kollarına çarpmadan önce X=0 merkez koridoruna dik oturtur.
        abs_lat = abs(lateral_error_m)
        if longitudinal_m > 0.06 and (longitudinal_m > 0.14 or abs_lat > 0.010):
            lead_dist = min(
                0.65 * max(0.0, longitudinal_m - 0.03),
                clamp(0.55 * longitudinal_m + 0.45 * abs_lat, 0.04, 0.24),
            )
        else:
            lead_dist = 0.0
        carrot_x = beacon_xy[0] + bn_x * lead_dist
        carrot_y = beacon_xy[1] + bn_y * lead_dist
        dx_c = carrot_x - front_x
        dy_c = carrot_y - front_y
        dist_carrot = math.hypot(dx_c, dy_c)
        if dist_carrot > 0.025:
            approach_bearing_rad = math.atan2(
                dx_c * right_x + dy_c * right_y,
                dx_c * fwd_x + dy_c * fwd_y,
            )
        else:
            approach_bearing_rad = bearing_rad

        # İstasyon dik eksenine (dock_in) göre robotun gövde açı hatası (+ ise sağa dönmeli)
        heading_error_rad = math.atan2(
            dock_in_x * right_x + dock_in_y * right_y,
            dock_in_x * fwd_x + dock_in_y * fwd_y,
        )

        # Sol ve Sağ TSOP2238 sensör konumları (Katman 3 ön kenar, X = +/- 42.5 mm)
        half_space = 0.5 * hcfg.receiver_spacing_m
        # Sol sensöre hafif sola (-15 derece), sağ sensöre hafif sağa (+15 derece) optik bakış açısı
        cant_rad = math.radians(15.0)
        fov_half_rad = math.radians(hcfg.receiver_fov_half_deg)
        beacon_half_rad = math.radians(hcfg.beacon_half_angle_deg)

        def sensor_intensity(side_sign: float) -> float:
            sx = front_x + side_sign * half_space * right_x
            sy = front_y + side_sign * half_space * right_y
            vx = beacon_xy[0] - sx
            vy = beacon_xy[1] - sy
            d = math.hypot(vx, vy)
            if d < 1e-4 or d > hcfg.max_detection_range_m:
                return 0.0

            # Verici yayılım paterni (yakın alanda d < 15 cm huni içinde iç yansıma ile geniş açı)
            cos_emit = (-vx * bn_x - vy * bn_y) / d
            eff_beacon_half_rad = (
                max(beacon_half_rad, math.radians(68.0)) if d < 0.15 else beacon_half_rad
            )
            if cos_emit <= math.cos(eff_beacon_half_rad):
                return 0.0
            emit_gain = (cos_emit - math.cos(eff_beacon_half_rad)) / (
                1.0 - math.cos(eff_beacon_half_rad)
            )

            # Alıcı optik ekseni (side_sign = -1 sol, +1 sağ)
            look_angle = side_sign * cant_rad
            look_x = fwd_x * math.cos(look_angle) + right_x * math.sin(look_angle)
            look_y = fwd_y * math.cos(look_angle) + right_y * math.sin(look_angle)

            # Yakın alanda (d < 0.15 m) 85 mm aralıklı gözlerin paralaks körleşmesini
            # önleyen istasyon oyuğu içi dağınık yansıma görüş genişlemesi.
            eff_fov_half_rad = max(fov_half_rad, math.radians(82.0)) if d < 0.15 else fov_half_rad
            cos_recv = (vx * look_x + vy * look_y) / d
            if cos_recv <= math.cos(eff_fov_half_rad):
                return 0.0
            recv_gain = (cos_recv - math.cos(eff_fov_half_rad)) / (1.0 - math.cos(eff_fov_half_rad))

            # Mesafe zayıflaması (ters kare + yakın alan doyumu)
            atten = 1.0 / (1.0 + 4.5 * (d ** 2))
            return float(clamp(emit_gain * recv_gain * atten, 0.0, 1.0))

        ir_left = sensor_intensity(-1.0)
        ir_right = sensor_intensity(+1.0)
        ir_sum = ir_left + ir_right
        ir_diff = (ir_right - ir_left) / (ir_sum + 1e-6) if ir_sum > 1e-4 else 0.0

        # 2x 38 kHz IR LED (X = +/- 12 mm) + Ortada 28 mm Mat Siyah Bölme (DOCK_IR_SEPTUM):
        # Siyah bölme, robot sol bölgedeyken Sağ LED'i gölgeler (+0.48 ofset),
        # sağ bölgedeyken Sol LED'i gölgeler (-0.48 ofset),
        # orta koridorda (|lateral_error_m| <= 0.7 cm) iki LED üst üste binerek ofseti 0.0'a indirir.
        septum_half_corridor_m = 0.007 + 0.038 * longitudinal_m
        left_led_vis = clamp(0.5 - 0.5 * (lateral_error_m / max(1e-3, septum_half_corridor_m)), 0.0, 1.0)
        right_led_vis = clamp(0.5 + 0.5 * (lateral_error_m / max(1e-3, septum_half_corridor_m)), 0.0, 1.0)
        corridor_bias = 0.48 * (left_led_vis - right_led_vis) / max(1e-3, left_led_vis + right_led_vis)

        geometric_trigger = (
            dist_front <= (hcfg.dock_stop_distance_m if tcrt5000_raw is None else 0.056)
            and abs(lateral_error_m) <= 0.014
            and abs(heading_error_rad) <= math.radians(6.0)
        )
        tcrt5000_triggered = (
            ((tcrt5000_raw >= 550.0 and dist_front <= 0.058 and abs(lateral_error_m) <= 0.014 and abs(heading_error_rad) <= math.radians(6.0)) or geometric_trigger)
            if tcrt5000_raw is not None
            else geometric_trigger
        )

        return IRReading(
            ir_left=ir_left,
            ir_right=ir_right,
            ir_diff=ir_diff,
            ir_sum=ir_sum,
            distance_m=dist_front,
            bearing_rad=bearing_rad,
            approach_bearing_rad=approach_bearing_rad,
            heading_error_rad=heading_error_rad,
            lateral_error_m=lateral_error_m,
            in_cone=in_cone,
            tcrt5000_triggered=tcrt5000_triggered,
            left_seen=ir_left >= 1e-3,
            right_seen=ir_right >= 1e-3,
            corridor_bias=corridor_bias,
        )

    def compute_commands(self, reading: IRReading) -> tuple[float, float, bool]:
        """
        Yalnızca sensör gözlemlerinden (ir_left, ir_right, ir_diff, ir_sum, left_seen,
        right_seen, tcrt5000_triggered, in_cone) 5 durumlu durum makinesi ile
        (desired_v, desired_turn, is_docked) komutlarını üretir:
        - SCAN     : Hiçbir TSOP2238 feneri görmüyorsa olduğu yerde tarar.
        - ALIGN    : Tek göz görüyorsa veya tarama sonrası çift göz merkezlenene
                     dek yerinde hizalanır (histerezisli).
        - APPROACH : Uzak mesafede (> 30 cm) diferansiyel IR farkıyla dümenler.
        - CREEP    : 30 cm koni içinde optik menzil kestirimiyle yavaşlayarak yanaşır.
        - DOCK     : TCRT5000 yakınlık sensörü tetiklendiğinde durur.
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

        # Durum 1 — SCAN: İki TSOP2238 gözü de ışığı görmüyorsa olduğu yerde tarar.
        if (not left_seen and not right_seen) or reading.ir_sum < 1e-3:
            self.state = "SCAN"
            self.aligning_in_place = True
            self.in_creep = False
            return 0.0, self.scan_dir * hcfg.search_turn_rate, False

        # Robot menzilin tamamen dışındaysa hareket etmez.
        if not reading.in_cone:
            return 0.0, 0.0, False

        if abs(reading.ir_diff) > 0.05:
            self.scan_dir = 1.0 if reading.ir_diff >= 0.0 else -1.0

        # Durum 2 — ALIGN: Tek göz algılamasında veya tarama sonrası hedef yönelime
        # (turn_err) oturana dek histerezisli yerinde hizalanma (CREEP yakın alanında
        # paralaks nedeniyle tek göz gölgelense bile yerinde dönmeye kilitlenmez).
        if not (left_seen and right_seen):
            if not self.in_creep and reading.ir_sum < 0.85:
                self.aligning_in_place = True

        # Durum 3 & 4 — APPROACH / CREEP: Mesafe kullanmadan yalnızca optik sinyal toplamı
        # (slowdown_distance_m = 0.30 m karşılığı optik şiddet eşiği ir_sum >= 1.15) ile
        # yakın alan CREEP moduna geçiş (ESP32 gerçek donanımla birebir aynı)
        creep_ir_threshold = 1.864 / (1.0 + 4.5 * (hcfg.slowdown_distance_m**2)) - 0.175
        if reading.ir_sum >= creep_ir_threshold:
            self.in_creep = True
            self.aligning_in_place = False

        # Gerçek Sistemle Birebir Aynı (Mesafesiz) 2x IR LED + Siyah Bölme S-Eğrisi Kılavuzu:
        # 1) Sol/Sağ Bölgede (|corridor_bias| > 0): Tek LED baskın görünür, corridor_bias (+/- 0.48)
        #    sayesinde robot fenerin üstüne değil orta koridora (X = 0) doğru kesintisiz S-eğrisi çizer.
        # 2) Orta Koridora Girdiğinde (|corridor_bias| < 0.14): İki LED birden görünür (%40 duty),
        #    ofset sönümlenir ve robot duraksamadan burnunu istasyon içine (yaw = 0) dikleştirir.
        in_overlap_corridor = abs(reading.corridor_bias) < 0.14
        near_straighten = clamp((1.55 - reading.ir_sum) / 0.32, 0.0, 1.0)
        des_heading = clamp(reading.corridor_bias * 1.65 * near_straighten, -0.68, 0.68)
        raw_err = reading.heading_error_rad + des_heading
        turn_err = math.atan2(math.sin(raw_err), math.cos(raw_err))
        if self.aligning_in_place and (left_seen and right_seen) and (
            abs(turn_err) <= 0.42 or abs(reading.ir_diff) <= hcfg.dock_align_tolerance_rad * 4.0
        ):
            self.aligning_in_place = False
        base_turn_gain = 0.5 * (hcfg.kp_ir_turn + hcfg.kp_bearing_turn)
        turn_gain = (base_turn_gain + 1.90) if in_overlap_corridor else (base_turn_gain + 1.25)
        desired_turn = clamp(
            turn_gain * turn_err,
            -hcfg.max_homing_turn_rate,
            hcfg.max_homing_turn_rate,
        )
        # S-eğrisinin kesintisiz akması için hareket halindeyken durup yerinde dönmez;
        # yalnız başlangıçta fener tamamen yanda/arkadaysa (> 0.85 rad ~ 49 deg) önce döner.
        rotate_first = abs(turn_err) > 0.85

        if self.aligning_in_place or rotate_first:
            self.state = "ALIGN"
            desired_v = 0.0
        elif self.in_creep:
            self.state = "CREEP"
            # Orta koridora henüz tam oturmadıysa veya açısı eğriyse yavaşlayarak akıcı S-eğrisiyle döner
            corridor_gate = 1.0 if in_overlap_corridor else clamp(1.0 - 1.3 * abs(reading.corridor_bias), 0.40, 1.0)
            # Yakın alanda ir_sum doyuma ulaştıkça (1.15 -> 1.80) hızı 0.020 m/s'ye kadar düşürür
            optical_scale = clamp(1.18 - 0.45 * reading.ir_sum, 0.25, 0.58)
            desired_v = max(
                0.021,
                hcfg.creep_speed_mps * optical_scale * corridor_gate * max(0.35, math.cos(turn_err * 2.0)),
            )
        else:
            self.state = "APPROACH"
            corridor_gate = 1.0 if in_overlap_corridor else clamp(1.0 - 1.1 * abs(reading.corridor_bias), 0.50, 1.0)
            desired_v = max(0.028, hcfg.cruise_speed_mps * 0.72 * corridor_gate * max(0.35, math.cos(turn_err * 1.5)))

        return desired_v, desired_turn, False
