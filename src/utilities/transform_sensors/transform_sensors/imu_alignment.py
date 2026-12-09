## @file imu_alignment.py
# @brief IMU leveling from the stored static calibration, as one rotation for gyro and accel.
"""IMU leveling from the stored static calibration, as one rotation for gyro and accel.

The calibration file stores ``mean_static_acc - [0, 0, 9.81]`` in the frame after
the fixed 15.1 degree tilt. When that frame is not actually level, the horizontal
part is gravity, not sensor bias. Subtracting it as a constant is exact only in
the calibration posture; any later tilt d produces a false horizontal
acceleration of about |tilt residual| * g * d. A rotation is exact in every posture.
"""

import math

GRAVITY = 9.81


## @brief Construct the minimal rotation from the measured gravity direction to positive Z without
#   added yaw.
# @param u Three-vector whose orientation is aligned with the positive Z axis.
# @return Three-by-three minimal leveling rotation, identity for an already positive-Z vector, or
#   None for the degenerate opposing-Z case.
def _rotation_to_z(u):
    x, y, z = u
    s = math.hypot(x, y)
    if s < 1e-12:
        return ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)) if z > 0 else None
    # Rodrigues for the minimal rotation u -> e_z; no yaw is introduced.
    kx, ky = y / s, -x / s
    angle = math.atan2(s, z)
    c, si, t = math.cos(angle), math.sin(angle), 1 - math.cos(angle)
    return ((c + kx * kx * t, kx * ky * t, ky * si),
            (kx * ky * t, c + ky * ky * t, -kx * si),
            (-ky * si, kx * si, c))


## @brief Multiply a three-vector by the supplied rotation rows.
# @param r Three-by-three leveling rotation applied to the supplied original vector.
# @param v Vector/command values consumed by the existing transform or publishing helper.
# @return Tuple of three rotated vector components in the input vector's measurement units.
def _apply(r, v):
    return tuple(r[i][0] * v[0] + r[i][1] * v[1] + r[i][2] * v[2] for i in range(3))


## @brief Apply calibrated IMU bias removal and the configured leveling/yaw rotation.
class GravityAlignment:
    """Rotate the tilted IMU frame so measured static gravity is +z."""

    ## @brief Validate static IMU calibration and prepare leveling, yaw and gyro-bias corrections.
    # @param calibration Validated static acceleration/gyro biases and gravity/yaw correction
    #   settings.
    # @param max_tilt_deg Max tilt deg in degrees.
    # @param yaw_correction_deg Yaw correction deg in degrees.
    # @throws ValueError Raised with `'IMU yaw correction must be finite and within [-180, 180]
    #   degrees'`.
    # @throws ValueError Raised with `'Static calibration acceleration is not gravity-like'`.
    # @throws ValueError Raised with `'Calibration tilt %.1f deg exceeds %.1f deg' %
    #   (self.tilt_deg, max_tilt_deg)`.
    def __init__(self, calibration, max_tilt_deg=30.0, *, yaw_correction_deg=0.0):
        """Derive the rotation and residual biases from the eight-value calibration."""
        if (type(yaw_correction_deg) not in (int, float)
                or not math.isfinite(yaw_correction_deg)
                or not -180.0 <= yaw_correction_deg <= 180.0):
            raise ValueError('IMU yaw correction must be finite and within [-180, 180] degrees')
        self.yaw_correction_deg = float(yaw_correction_deg)
        mean = (calibration['acc_bias_x'], calibration['acc_bias_y'],
                calibration['acc_bias_z'] + GRAVITY)
        norm = math.sqrt(sum(v * v for v in mean))
        if not math.isfinite(norm) or not 0.8 * GRAVITY <= norm <= 1.2 * GRAVITY:
            raise ValueError('Static calibration acceleration is not gravity-like')
        up = tuple(v / norm for v in mean)
        self.tilt_deg = math.degrees(math.acos(max(-1.0, min(1.0, up[2]))))
        if self.tilt_deg > max_tilt_deg:
            raise ValueError(
                'Calibration tilt %.1f deg exceeds %.1f deg' % (self.tilt_deg, max_tilt_deg))
        level = _rotation_to_z(up)
        # Correction maps leveled IMU vectors into the cloud/body axes.
        # Apply yaw AFTER leveling; reversing the order changes the gravity axis.
        yaw = math.radians(self.yaw_correction_deg)
        c, s = math.cos(yaw), math.sin(yaw)
        self.rotation = (
            tuple(c * level[0][j] - s * level[1][j] for j in range(3)),
            tuple(s * level[0][j] + c * level[1][j] for j in range(3)),
            level[2],
        )
        self.gyro_bias = (
            calibration['ang_bias_x'], calibration['ang_bias_y'], calibration['ang_bias_z'])
        self.acc_z_bias = norm - GRAVITY
        spin = (-calibration['ang_z2x_proj'], -calibration['ang_z2y_proj'], 1.0)
        spin_norm = math.sqrt(sum(v * v for v in spin))
        leveled_spin = _apply(self.rotation, tuple(v / spin_norm for v in spin))
        # Independent check from the yaw spin: both must describe the same vertical.
        self.spin_residual_deg = math.degrees(math.acos(max(-1.0, min(1.0, leveled_spin[2]))))

    ## @brief Remove static gyro bias, then rotate into the leveled frame.
    # @param x X coordinate in the function declared geometric frame.
    # @param y Y coordinate in the function declared geometric frame.
    # @param z Z coordinate in the function declared geometric frame.
    # @return Result of `_apply(self.rotation, (x - b[0], y - b[1], z - b[2]))`.
    def gyro(self, x, y, z):
        """Remove static gyro bias, then rotate into the leveled frame."""
        b = self.gyro_bias
        return _apply(self.rotation, (x - b[0], y - b[1], z - b[2]))

    ## @brief Rotate into the leveled frame; only the gravity magnitude error remains as bias.
    # @param x X coordinate in the function declared geometric frame.
    # @param y Y coordinate in the function declared geometric frame.
    # @param z Z coordinate in the function declared geometric frame.
    # @return Tuple containing `ax`, `ay`, `az - self.acc_z_bias`.
    def accel(self, x, y, z):
        """Rotate into the leveled frame; only the gravity magnitude error remains as bias."""
        ax, ay, az = _apply(self.rotation, (x, y, z))
        return ax, ay, az - self.acc_z_bias
