from math import acos, atan, degrees, sin, sqrt

class Solver:
    """Inverse kinematics of the Arduino Braccio (cartesian mm -> servo angles)."""
    l0 = 71.5
    l1 = 125
    l2 = 125
    l3 = 60 + 132

    def move_to_position_cart(self, x: float, y: float, z: float) -> tuple[int, int, int, int]:
        """Return (base, shoulder, elbow, wrist) angles. Raises ValueError if the position is unreachable."""
        if y < 0:
            raise ValueError("y must be >= 0")

        r_compensation = 1.02  # add 2 percent
        z = z + 15  # compensation for backlash
        r_hor = sqrt(x ** 2 + y ** 2)
        r = sqrt(r_hor ** 2 + (z - self.l0) ** 2) * r_compensation

        if y == 0:
            theta_base = 180 if x <= 0 else 0
        else:
            theta_base = 90 - degrees(atan(x / y))

        # angles for level operation
        alpha1 = acos((r - self.l2) / (self.l1 + self.l3))
        theta_shoulder = degrees(alpha1)
        # compensate for the difference in arm length
        alpha3 = sin((sin(alpha1) * self.l3 - sin(alpha1) * self.l1) / self.l2)
        theta_elbow = (90 - degrees(alpha1)) + degrees(alpha3)
        theta_wrist = (90 - degrees(alpha1)) - degrees(alpha3)

        if theta_wrist <= 0:  # when arm length compensation results in negative values
            theta_shoulder = degrees(alpha1 + sin((self.l3 - self.l1) / r))
            theta_elbow = 90 - degrees(alpha1)
            theta_wrist = 90 - degrees(alpha1)

        # adjust shoulder angle to increase height
        if z != self.l0:
            theta_shoulder = theta_shoulder + degrees(atan((z - self.l0) / r))

        # compensation for bad line-up of servo with mount
        theta_elbow = theta_elbow + 5
        theta_wrist = theta_wrist + 5

        return round(theta_base), round(theta_shoulder), round(theta_elbow), round(theta_wrist)
