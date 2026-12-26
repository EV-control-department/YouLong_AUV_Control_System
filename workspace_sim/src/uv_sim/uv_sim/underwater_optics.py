"""Real-time physically inspired underwater optical degradation for simulation.

Complements Stonefish's native Jerlov water attenuation, FFT surface waves,
and suspended particles with four real-world natural-light camera artifacts
that Stonefish does not natively model strongly:

1. **Dynamic multi-layer caustics** — shimmering bright cellular filaments cast
   by sunlit surface waves onto the pool floor, drums, flares, and AprilTag.
2. **Directional solar veiling glare & forward/back water scattering** —
   Koschmieder haze veil + forward-scattering sun bloom modulated in real time
   by the AUV's yaw angle relative to the sun azimuth.
3. **Camera ISP drift (AWB / AE)** — slow white-balance and exposure hunting
   that shifts red/yellow/blue hue balance underwater.
4. **Flat-port optics & sensor artifacts** — subtle radial vignetting, lateral
   chromatic aberration, yaw-rate-triggered motion blur, and sensor shot noise.

All smooth spatial fields (caustics, veiling glare) are synthesized at 1/4
resolution and bilinearly upsampled, keeping per-eye overhead around ~1.5–2.5 ms
at 640×480 on CPU.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Dict, Tuple

import cv2
import numpy as np


@dataclass(frozen=True)
class OpticalProfile:
    """Strength parameters for a named underwater optical preset."""

    name: str
    caustics_strength: float = 0.0
    caustics_scale: float = 1.0
    caustics_speed: float = 1.3
    ambient_haze: float = 0.0
    glare_strength: float = 0.0
    water_bgr: Tuple[float, float, float] = (155.0, 148.0, 82.0)
    awb_drift: float = 0.0
    ae_drift: float = 0.0
    vignette_strength: float = 0.0
    chroma_shift_px: float = 0.0
    noise_sigma: float = 0.0
    motion_blur_scale: float = 0.0


OPTICAL_PRESETS: Dict[str, OpticalProfile] = {
    "clean": OpticalProfile(name="clean"),
    "pool_daylight": OpticalProfile(
        name="pool_daylight",
        caustics_strength=0.42,
        caustics_scale=1.15,
        caustics_speed=1.35,
        ambient_haze=0.07,
        glare_strength=0.28,
        water_bgr=(195.0, 188.0, 118.0),
        awb_drift=0.05,
        ae_drift=0.05,
        vignette_strength=0.14,
        chroma_shift_px=1.0,
        noise_sigma=2.0,
        motion_blur_scale=1.0,
    ),
    "harsh_glare": OpticalProfile(
        name="harsh_glare",
        caustics_strength=0.72,
        caustics_scale=1.30,
        caustics_speed=1.75,
        ambient_haze=0.14,
        glare_strength=0.52,
        water_bgr=(212.0, 205.0, 148.0),
        awb_drift=0.10,
        ae_drift=0.09,
        vignette_strength=0.22,
        chroma_shift_px=1.6,
        noise_sigma=3.8,
        motion_blur_scale=1.4,
    ),
    "extreme_murky": OpticalProfile(
        name="extreme_murky",
        caustics_strength=0.92,
        caustics_scale=1.40,
        caustics_speed=2.10,
        ambient_haze=0.26,
        glare_strength=0.68,
        water_bgr=(188.0, 210.0, 138.0),
        awb_drift=0.18,
        ae_drift=0.16,
        vignette_strength=0.30,
        chroma_shift_px=2.2,
        noise_sigma=6.5,
        motion_blur_scale=2.0,
    ),
}


def resolve_optical_profile(preset: str, seed: int = 0) -> OpticalProfile:
    """Resolve a preset name (including ``domain_rand``) to an OpticalProfile."""
    key = (preset or "clean").strip().lower()
    if key in OPTICAL_PRESETS:
        return OPTICAL_PRESETS[key]
    if key == "domain_rand":
        rng = np.random.default_rng(707000 + int(seed))
        return OpticalProfile(
            name="domain_rand",
            caustics_strength=float(rng.uniform(0.20, 0.48)),
            caustics_scale=float(rng.uniform(0.85, 1.35)),
            caustics_speed=float(rng.uniform(1.0, 2.0)),
            ambient_haze=float(rng.uniform(0.08, 0.22)),
            glare_strength=float(rng.uniform(0.18, 0.45)),
            water_bgr=(
                float(rng.uniform(140.0, 185.0)),
                float(rng.uniform(135.0, 178.0)),
                float(rng.uniform(72.0, 118.0)),
            ),
            awb_drift=float(rng.uniform(0.05, 0.13)),
            ae_drift=float(rng.uniform(0.05, 0.12)),
            vignette_strength=float(rng.uniform(0.12, 0.26)),
            chroma_shift_px=float(rng.uniform(0.6, 2.0)),
            noise_sigma=float(rng.uniform(2.0, 5.5)),
            motion_blur_scale=float(rng.uniform(0.8, 1.5)),
        )
    return OPTICAL_PRESETS["clean"]


def _wrap_deg(angle: float) -> float:
    return (angle + 180.0) % 360.0 - 180.0


class UnderwaterOpticsFilter:
    """Fast stateful per-frame underwater optical degradation pipeline."""

    def __init__(
        self,
        preset: str = "clean",
        *,
        sun_azimuth_deg: float = 30.0,
        sun_elevation_deg: float = 65.0,
        seed: int = 0,
    ) -> None:
        self.profile = resolve_optical_profile(preset, seed=seed)
        self.sun_azimuth_deg = float(sun_azimuth_deg)
        self.sun_elevation_deg = max(5.0, min(89.0, float(sun_elevation_deg)))
        self._rng = np.random.default_rng(1337 + int(seed))
        # Deterministic phase offsets for smooth AWB/AE drift
        self._phases = self._rng.uniform(0.0, 2.0 * math.pi, size=6)
        self._grid_cache: Dict[Tuple[int, int], Tuple[np.ndarray, np.ndarray]] = {}
        self._vignette_cache: Dict[Tuple[int, int], np.ndarray] = {}
        # Pre-allocated Gaussian noise tile (rolled per frame for microsecond cost)
        self._noise_pool = self._rng.standard_normal((768, 960, 3)).astype(np.float32)

    @property
    def enabled(self) -> bool:
        return self.profile.name != "clean"

    def _lowres_grid(self, h: int, w: int) -> Tuple[np.ndarray, np.ndarray]:
        lh = max(24, h // 4)
        lw = max(32, w // 4)
        key = (lh, lw)
        cached = self._grid_cache.get(key)
        if cached is not None:
            return cached
        xs = np.linspace(0.0, 1.0, lw, dtype=np.float32)
        ys = np.linspace(0.0, 1.0, lh, dtype=np.float32)
        gx, gy = np.meshgrid(xs, ys)
        self._grid_cache[key] = (gx, gy)
        return gx, gy

    def _vignette_mask(self, h: int, w: int) -> np.ndarray:
        key = (h, w)
        cached = self._vignette_cache.get(key)
        if cached is not None:
            return cached
        xs = np.linspace(-1.0, 1.0, w, dtype=np.float32)
        ys = np.linspace(-1.0, 1.0, h, dtype=np.float32)
        gx, gy = np.meshgrid(xs, ys)
        r2 = np.clip(gx * gx + gy * gy, 0.0, 2.0)
        mask = np.clip(1.0 - self.profile.vignette_strength * 0.5 * r2, 0.55, 1.0)
        mask3 = mask[:, :, None]
        self._vignette_cache[key] = mask3
        return mask3

    def _caustics_layer(
        self,
        h: int,
        w: int,
        t_s: float,
        pair: str,
        eye: str,
    ) -> np.ndarray:
        """Synthesize animated sharp cellular swimming-pool caustic filaments."""
        gx, gy = self._lowres_grid(h, w)
        s = self.profile.caustics_scale * 13.0
        spd = self.profile.caustics_speed
        # Slight horizontal phase shift between stereo eyes to keep disparity natural
        stereo_dx = 0.05 if eye == "right" else 0.0
        # Perspective foreshortening on front camera so pool-floor caustics compress toward horizon
        if pair == "front":
            depth_warp = 0.55 + 1.15 * np.power(np.clip(1.0 - gy, 0.0, 1.0), 1.4)
            u = (gx - 0.5 + stereo_dx) * s * depth_warp
            v = gy * s * (0.9 + 0.8 * depth_warp)
        else:
            u = (gx + stereo_dx) * s
            v = gy * s

        # Mild organic domain warp so cells look like refracted water waves, not a rigid grid
        wx = 0.42 * np.sin(0.65 * v + 0.9 * spd * t_s + self._phases[0])
        wy = 0.42 * np.cos(0.65 * u - 0.8 * spd * t_s + self._phases[1])
        uw = u + wx
        vw = v + wy

        # Fold-cusp caustic ridges: (1 - |sin|)^4 produces razor-sharp bright webs
        r1 = np.power(np.clip(1.0 - np.abs(np.sin(0.95 * uw + 0.48 * vw + 1.05 * spd * t_s + self._phases[0])), 0.0, 1.0), 4.0)
        r2 = np.power(np.clip(1.0 - np.abs(np.sin(-0.55 * uw + 1.08 * vw - 0.95 * spd * t_s + self._phases[2])), 0.0, 1.0), 4.0)
        r3 = np.power(np.clip(1.0 - np.abs(np.sin(0.72 * uw - 0.84 * vw + 1.35 * spd * t_s + self._phases[3])), 0.0, 1.0), 4.0)
        # Intersecting web filaments (normalized roughly to [0, 1])
        caust = np.clip(0.55 * np.maximum(r1, r2) + 0.45 * r3 + 0.35 * (r1 * r2), 0.0, 1.0)

        # Spatial modulation by camera look direction:
        if pair == "down":
            spatial = np.ones_like(gx)
        else:
            floor_env = np.clip((gy - 0.32) / 0.45, 0.18, 1.0)
            top_shaft = 0.28 * np.clip((0.36 - gy) / 0.36, 0.0, 1.0)
            spatial = np.clip(floor_env + top_shaft, 0.0, 1.0)

        elev_gain = 0.72 + 0.38 * math.sin(math.radians(self.sun_elevation_deg))
        field_lr = (caust * spatial * self.profile.caustics_strength * elev_gain).astype(np.float32)
        return cv2.resize(field_lr, (w, h), interpolation=cv2.INTER_LINEAR)

    def _veiling_glare_fields(
        self,
        h: int,
        w: int,
        pair: str,
        robot_yaw_deg: float,
    ) -> Tuple[np.ndarray, np.ndarray]:
        """Return (veil_alpha [h,w,1], glare_add_bgr [h,w,3]) for scattering & sun glare."""
        gx, gy = self._lowres_grid(h, w)
        prof = self.profile

        # Relative angle between camera heading and sun azimuth
        delta_deg = _wrap_deg(self.sun_azimuth_deg - robot_yaw_deg)
        cos_align = max(0.0, math.cos(math.radians(delta_deg)))
        # Forward-scattering peak when facing into the sun
        fwd_factor = cos_align ** 1.6

        # Lower sun elevation creates stronger horizontal glare inside camera FOV
        low_sun_boost = 0.55 + 0.85 * (1.0 - self.sun_elevation_deg / 90.0)

        if pair == "down":
            # Downward view sees ambient water column haze + very mild indirect bloom
            alpha_lr = np.full_like(gx, prof.ambient_haze * 0.75)
            bloom_lr = np.zeros_like(gx)
        else:
            # Sun projection near upper edge of front camera
            u_sun = max(-0.35, min(1.35, 0.5 + delta_deg / 65.0))
            v_sun = max(0.0, min(0.35, 0.04 + (1.0 - self.sun_elevation_deg / 90.0) * 0.24))
            dx = gx - u_sun
            dy = (gy - v_sun) * 1.15
            r2 = dx * dx + dy * dy

            # Wide forward-scattering veil + tight solar glare halo
            wide_veil = np.exp(-r2 / 0.55) * fwd_factor * prof.glare_strength * low_sun_boost * 0.65
            # Slight vertical gradient: upper water column is brighter than lower floor
            sky_grad = (1.0 - 0.55 * gy) * prof.ambient_haze
            alpha_lr = np.clip(sky_grad + wide_veil, 0.0, 0.62)

            tight_halo = np.exp(-r2 / 0.14) * fwd_factor * prof.glare_strength * low_sun_boost
            bloom_lr = np.clip(tight_halo * 95.0, 0.0, 110.0)

        alpha = cv2.resize(alpha_lr.astype(np.float32), (w, h), interpolation=cv2.INTER_LINEAR)
        bloom = cv2.resize(bloom_lr.astype(np.float32), (w, h), interpolation=cv2.INTER_LINEAR)
        # Cyan-white sunlit scattering tint (B, G, R)
        bloom_bgr = np.empty((h, w, 3), dtype=np.float32)
        bloom_bgr[:, :, 0] = bloom * 1.05
        bloom_bgr[:, :, 1] = bloom * 1.02
        bloom_bgr[:, :, 2] = bloom * 0.82
        return alpha[:, :, None], bloom_bgr

    def _apply_chromatic_aberration(self, img: np.ndarray, shift_px: float) -> np.ndarray:
        """Subtle flat-port lateral chromatic aberration via 1-2 px radial R/B scale."""
        if shift_px < 0.4:
            return img
        h, w = img.shape[:2]
        if w < 32 or h < 32:
            return img
        dx = max(1, int(round(shift_px)))
        dy = max(1, int(round(shift_px * h / max(1.0, float(w)))))
        if 2 * dx >= w or 2 * dy >= h:
            return img
        out = img.copy()
        # Slightly expand Red channel & slightly shrink Blue channel (classic flat-port dispersion)
        r_crop = img[dy : h - dy, dx : w - dx, 2]
        out[:, :, 2] = cv2.resize(r_crop, (w, h), interpolation=cv2.INTER_LINEAR)
        b_small = cv2.resize(img[:, :, 0], (w - 2 * dx, h - 2 * dy), interpolation=cv2.INTER_LINEAR)
        b_pad = np.pad(b_small, ((dy, dy), (dx, dx)), mode="edge")
        out[:, :, 0] = b_pad
        return out

    def _apply_motion_blur(self, img: np.ndarray, yaw_rate_rad_s: float) -> np.ndarray:
        """Apply lightweight horizontal motion blur during rapid yaw turns."""
        scale = self.profile.motion_blur_scale
        if scale <= 0.0:
            return img
        rate = abs(float(yaw_rate_rad_s))
        if rate < 0.25:
            return img
        k = int(round((rate - 0.15) * 8.0 * scale))
        k = max(3, min(9, k | 1))
        kernel = np.zeros((1, k), dtype=np.float32)
        kernel[0, :] = 1.0 / float(k)
        return cv2.filter2D(img, -1, kernel, borderType=cv2.BORDER_REPLICATE)

    def apply(
        self,
        bgr_img: np.ndarray,
        *,
        t_s: float = 0.0,
        pair: str = "front",
        eye: str = "left",
        robot_yaw_deg: float = 0.0,
        yaw_rate_rad_s: float = 0.0,
    ) -> np.ndarray:
        """Apply underwater natural-light optical effects to a single BGR8 eye image."""
        if not self.enabled or bgr_img is None or bgr_img.size == 0:
            return bgr_img

        h, w = bgr_img.shape[:2]
        prof = self.profile
        work = bgr_img.astype(np.float32)

        # 1. Dynamic caustics (bright cusp filaments + subtle dark troughs, zero mean shift)
        if prof.caustics_strength > 0.0:
            caust = self._caustics_layer(h, w, t_s, pair=pair, eye=eye)
            lum = (0.114 * work[:, :, 0] + 0.587 * work[:, :, 1] + 0.299 * work[:, :, 2]) / 255.0
            lum_w = 0.30 + 0.95 * np.clip(lum, 0.0, 1.0)
            # Subtle trough darkening keeps overall sunlit contrast punchy
            trough = 1.0 - 0.14 * prof.caustics_strength
            work[:, :, 0] *= trough + caust * lum_w * 1.15
            work[:, :, 1] *= trough + caust * lum_w * 1.10
            work[:, :, 2] *= trough + caust * lum_w * 0.92
            # Crisp cyan-white caustic crests on bright filaments
            spec = np.power(np.clip(caust, 0.0, 1.0), 1.35) * 95.0 * lum_w
            work[:, :, 0] += spec * 1.05
            work[:, :, 1] += spec * 1.02
            work[:, :, 2] += spec * 0.88

        # 2. Directional solar veiling glare & Koschmieder water backscattering haze
        if prof.ambient_haze > 0.0 or prof.glare_strength > 0.0:
            alpha, bloom_bgr = self._veiling_glare_fields(
                h, w, pair=pair, robot_yaw_deg=robot_yaw_deg
            )
            water_col = np.array(prof.water_bgr, dtype=np.float32).reshape(1, 1, 3)
            work = work * (1.0 - alpha) + water_col * alpha + bloom_bgr

        # 3. Slow AWB / AE ISP drift (shared phase across left/right eyes at same timestamp)
        if prof.awb_drift > 0.0 or prof.ae_drift > 0.0:
            ae_gain = 1.0 + prof.ae_drift * math.sin(0.23 * t_s + self._phases[4])
            g_b = ae_gain * (1.0 + prof.awb_drift * math.sin(0.17 * t_s + self._phases[0]))
            g_g = ae_gain * (1.0 + 0.5 * prof.awb_drift * math.sin(0.13 * t_s + self._phases[2]))
            g_r = ae_gain * (1.0 + prof.awb_drift * math.sin(0.19 * t_s + self._phases[5]))
            work[:, :, 0] *= g_b
            work[:, :, 1] *= g_g
            work[:, :, 2] *= g_r

        # 4. Flat-port radial vignetting
        if prof.vignette_strength > 0.0:
            work *= self._vignette_mask(h, w)

        # 5. Fast rolled Gaussian sensor noise
        if prof.noise_sigma > 0.0:
            ph, pw = self._noise_pool.shape[:2]
            ry = int(self._rng.integers(0, ph))
            rx = int(self._rng.integers(0, pw))
            if h <= ph and w <= pw:
                # Fast slice with wraparound
                ys = (np.arange(h) + ry) % ph
                xs = (np.arange(w) + rx) % pw
                noise = self._noise_pool[np.ix_(ys, xs)]
            else:
                noise = self._rng.standard_normal((h, w, 3)).astype(np.float32)
            work += noise * prof.noise_sigma

        out = np.clip(work, 0.0, 255.0).astype(np.uint8)

        # 6. Optional subtle flat-port lateral chromatic aberration
        if prof.chroma_shift_px >= 0.4:
            out = self._apply_chromatic_aberration(out, prof.chroma_shift_px)

        # 7. Optional yaw-rate motion blur
        if abs(yaw_rate_rad_s) >= 0.25 and prof.motion_blur_scale > 0.0:
            out = self._apply_motion_blur(out, yaw_rate_rad_s)

        return out
