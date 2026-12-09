use std::f64::consts::PI;

#[derive(Debug, PartialEq, Clone, Copy)]
pub struct Pose2D {
    pub x: f64,
    pub y: f64,
    pub theta: f64,
}

#[derive(Debug, Clone, Copy)]
pub struct DifferentialDrive {
    pub pose: Pose2D,
    pub left_velocity: f64,
    pub right_velocity: f64,
    pub wheel_base: f64,
}

impl DifferentialDrive {
    pub fn new(x: f64, y: f64, wheel_base: f64) -> Self {
        assert!(wheel_base > 0.0);

        DifferentialDrive {
            pose: Pose2D { x, y, theta: 0.0 },
            left_velocity: 0.0,
            right_velocity: 0.0,
            wheel_base: wheel_base,
        }
    }

    pub fn set_wheel_speeds(&mut self, left: f64, right: f64) {
        self.left_velocity = left;
        self.right_velocity = right;
    }

    pub fn step(&mut self, dt: f64) {
        assert!(dt >= 0.0 && dt.is_finite());

        let liner_velocity = (self.right_velocity + self.left_velocity) / 2.0;

        let angular_velocity = (self.right_velocity - self.left_velocity) / self.wheel_base;

        self.pose.x += liner_velocity * self.pose.theta.cos() * dt;

        self.pose.y += liner_velocity * self.pose.theta.sin() * dt;

        self.pose.theta += angular_velocity * dt;
        // Keep orientation within -PI and PI.
        self.pose.theta = (self.pose.theta + PI).rem_euclid(2.0 * PI) - PI;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn robot_moves_forward() {
        let mut robot = DifferentialDrive::new(0.0, 0.0, 0.5);

        robot.set_wheel_speeds(1.0, 1.0);
        robot.step(1.0);

        assert!((robot.pose.x - 1.0).abs() < 1e-9);
        assert!(robot.pose.y.abs() < 1e-9);
    }

    #[test]
    fn robot_rotates_in_place() {
        let mut robot = DifferentialDrive::new(0.0, 0.0, 0.5);

        robot.set_wheel_speeds(-1.0, 1.0);
        robot.step(1.0);

        assert!(robot.pose.x.abs() < 1e-9);
        assert!(robot.pose.y.abs() < 1e-9);

        let expected_theta = 4.0 - 2.0 * PI;
        assert!((robot.pose.theta - expected_theta).abs() < 1e-9);
    }
    #[test]
    fn stationary_robot_does_not_move() {
        let mut robot = DifferentialDrive::new(2.0, 3.0, 0.5);

        robot.step(1.0);

        assert_eq!(robot.pose.x, 2.0);
        assert_eq!(robot.pose.y, 3.0);
        assert_eq!(robot.pose.theta, 0.0);
    }
}
