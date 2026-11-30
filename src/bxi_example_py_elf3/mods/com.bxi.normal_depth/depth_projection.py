"""Depth FOV projection and optional source-compatible hardware hole filling."""
from dataclasses import dataclass
import math

import numpy as np


@dataclass(frozen=True)
class ProjectionSpec:
    output_width: int
    output_height: int
    horizontal_fov_deg: float
    vertical_fov_deg: float
    minimum_m: float
    maximum_m: float

    def __post_init__(self):
        if self.output_width <= 0 or self.output_height <= 0:
            raise ValueError("Projection dimensions must be positive")
        if not 0. < self.horizontal_fov_deg < 180. or not 0. < self.vertical_fov_deg < 180.:
            raise ValueError("Projection FOV must be between 0 and 180 degrees")
        if (not np.isfinite([self.minimum_m, self.maximum_m]).all()
                or not 0. <= self.minimum_m < self.maximum_m):
            raise ValueError("Projection depth limits must be finite and increasing")


def _round_positive(value):
    return int(math.floor(value + .5))


def choose_fov_crop(width, height, fx, fy, spec):
    if width <= 0 or height <= 0 or not np.isfinite([fx, fy]).all() or fx <= 0. or fy <= 0.:
        raise ValueError("Image dimensions and focal lengths must be positive")
    horizontal = math.radians(spec.horizontal_fov_deg)
    vertical = math.radians(spec.vertical_fov_deg)
    ratio = float(spec.output_width) / spec.output_height
    target_width = _round_positive(2. * fx * math.tan(horizontal / 2.))
    target_height = _round_positive(2. * fy * math.tan(vertical / 2.))

    def clamp(w, h):
        return max(1, min(w, width)), max(1, min(h, height))

    width_a, height_a = clamp(_round_positive(target_height * ratio), target_height)
    width_b, height_b = clamp(target_width, _round_positive(target_width / ratio))

    def error(w, h):
        return (abs(2. * math.atan(w / (2. * fx)) - horizontal)
                + abs(2. * math.atan(h / (2. * fy)) - vertical))

    crop_width, crop_height = ((width_a, height_a)
                               if error(width_a, height_a) <= error(width_b, height_b)
                               else (width_b, height_b))
    return (width - crop_width) // 2, (height - crop_height) // 2, crop_width, crop_height


def resize_nearest(image, width, height):
    source_height, source_width = image.shape
    source_x = np.minimum(
        np.floor(np.arange(width) * (float(source_width) / width)).astype(np.intp),
        source_width - 1)
    source_y = np.minimum(
        np.floor(np.arange(height) * (float(source_height) / height)).astype(np.intp),
        source_height - 1)
    return np.ascontiguousarray(image[np.ix_(source_y, source_x)])


def project_depth(depth_meters, camera_info, spec, *, inpaint=False):
    """Project metres; optionally reproduce the source D435i publisher/receiver.

    Hardware fills holes on the small image, publishes millimetre-quantized
    pixels, then projects using the updated calibration before policy clipping.
    Simulation uses only the single projection and preserves invalid pixels.
    """
    if depth_meters.ndim != 2:
        raise ValueError("Depth image must be two-dimensional")
    height, width = depth_meters.shape
    if camera_info.width <= 0 or camera_info.height <= 0 or len(camera_info.k) != 9:
        raise ValueError("Invalid depth CameraInfo")
    fx = float(camera_info.k[0]) * (float(width) / camera_info.width)
    fy = float(camera_info.k[4]) * (float(height) / camera_info.height)
    crop = choose_fov_crop(width, height, fx, fy, spec)
    x, y, crop_width, crop_height = crop
    projected = resize_nearest(depth_meters[y:y+crop_height, x:x+crop_width],
                               spec.output_width, spec.output_height)
    if inpaint:
        import cv2

        invalid = projected < .2
        if np.all(invalid):
            projected = np.zeros_like(projected)
        elif np.any(invalid):
            try:
                projected = cv2.inpaint(projected, invalid.astype(np.uint8), 3., cv2.INPAINT_NS)
            except cv2.error as error:
                raise ValueError(f"Depth hole filling failed: {error}") from error
        # Preserve the source camera's 16UC1 publication, including rounding.
        millimetres = np.rint(np.clip(np.nan_to_num(projected, nan=0., posinf=0., neginf=0.)
                                     * 1000., 0., 65535.)).astype('<u2')
        projected = millimetres.astype(np.float32) * .001
        rx, ry, rw, rh = choose_fov_crop(
            spec.output_width, spec.output_height,
            fx * (float(spec.output_width) / crop_width),
            fy * (float(spec.output_height) / crop_height), spec)
        projected = resize_nearest(projected[ry:ry+rh, rx:rx+rw],
                                   spec.output_width, spec.output_height)
    valid = np.isfinite(projected) & (projected > 0.)
    projected[~valid] = 0.
    projected[valid] = np.clip(projected[valid], spec.minimum_m, spec.maximum_m)
    return projected, crop
