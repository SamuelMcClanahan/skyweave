"""From a rendered picture to what the real camera would give ([X9]).

A renderer gives a clean picture at one instant. The real camera (bench
records of 2026-12-21, findings SIM-F24 to SIM-F26) adds its own behaviour.
This module holds the parts that need no renderer, so they are tested on any
machine:

- **Frame times.** The camera gives 80 frames per second; the physics runs
  at 1200 steps per second, so a frame is taken each 15th step.
  (The real intervals are 12.0 ms for 87 % of the frames and 16.1 ms for
  13 %. That mix is not modelled; the mean, 12.5 ms, is.)
- **Auto exposure.** The real camera holds the picture's mean level. Here a
  gain brings the mean to ``target_mean`` (98 of 255 on the bench scene),
  inside ``gain_range``.
- **Noise.** Normal noise on each pixel value: ``noise_dn`` counts (3 of 255)
  from dark grey to white and ``noise_black_dn`` (1.8) at black, with a
  straight line between black and ``noise_knee_dn``. The knee is an
  assumption; the bench gave the two ends.
- **Black cut and white cut.** Values end at 0 and 255, as the real camera
  cuts its black level at 0.

Not modelled: motion blur over the 9 ms exposure, rolling shutter (the real
sensor's kind is not recorded), colour processing, lens shading, and the
change of noise with gain. The lens and its distortion belong to the
renderer's camera (``isaac_world``).

The noise of frame ``k`` comes from ``default_rng([seed, k, STREAM])``, so a
frame does not depend on which frames were made before it.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

CAMERA_FPS = 80.0
_STREAM = 0x53454E53


def frame_every_steps(physics_hz: int, fps: float = CAMERA_FPS) -> int:
    """Physics steps from one frame to the next. Refuses a rate that does not divide."""
    steps = physics_hz / fps
    if abs(steps - round(steps)) > 1e-9 or steps < 1:
        raise ValueError(f"{physics_hz} physics steps per second is not a whole multiple of {fps}")
    return int(round(steps))


@dataclass(frozen=True, kw_only=True)
class SensorModel:
    auto_exposure: bool = True
    target_mean: float = 98.0
    gain_range: tuple[float, float] = (0.25, 16.0)
    noise_dn: float = 3.0
    noise_black_dn: float = 1.8
    noise_knee_dn: float = 32.0

    def __post_init__(self) -> None:
        lo, hi = self.gain_range
        if not 0.0 < lo <= hi:
            raise ValueError(f"gain_range must be (min, max), 0 < min <= max: {self.gain_range!r}")
        if not 0.0 < self.target_mean < 255.0:
            raise ValueError("target_mean must be inside (0, 255)")
        if min(self.noise_dn, self.noise_black_dn) < 0.0 or self.noise_knee_dn <= 0.0:
            raise ValueError("noise values must not be negative, and the knee must be > 0")

    def gain_for(self, image: np.ndarray) -> float:
        """The gain that auto exposure settles at for this picture (1.0 when off)."""
        if not self.auto_exposure:
            return 1.0
        mean = float(np.mean(image))
        if mean <= 0.0:
            return self.gain_range[1]
        return float(np.clip(self.target_mean / mean, *self.gain_range))

    def apply(self, image: np.ndarray, *, seed: int, frame: int) -> tuple[np.ndarray, float]:
        """``image`` is ``(height, width, 3)`` with values 0 to 255 (any number type).
        Returns the camera's picture as ``uint8`` and the gain that was used."""
        img = np.asarray(image, dtype=np.float32)
        if img.ndim != 3 or img.shape[2] != 3:
            raise ValueError(f"expected (height, width, 3), got {img.shape}")
        gain = self.gain_for(img)
        level = img * gain
        frac = np.clip(level / self.noise_knee_dn, 0.0, 1.0)
        sigma = self.noise_black_dn + (self.noise_dn - self.noise_black_dn) * frac
        rng = np.random.default_rng([seed, frame, _STREAM])
        noisy = level + sigma * rng.standard_normal(img.shape, dtype=np.float32)
        return np.clip(np.rint(noisy), 0, 255).astype(np.uint8), gain
