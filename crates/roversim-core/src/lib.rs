use std::f64::consts::PI;

use thiserror::Error;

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

#[derive(Debug, Clone)]
pub struct World {
    pub width: f64,
    pub height: f64,
    pub cell_resolution: f64,
    pub origin: WorldCoordinates,
}

#[derive(Debug, Error)]
pub enum WorldError {
    #[error("Position is outside the world boundaries")]
    OutOfBounds,

    #[error("Position contains invalid coordinates")]
    InvalidCoordinates,
}

#[derive(Debug, PartialEq, Clone, Copy)]
pub struct GridDimensions {
    pub columns: i64,
    pub rows: i64,
}

#[derive(Debug, PartialEq, Clone, Copy)]
pub struct GridCoordinates {
    pub column: i64,
    pub row: i64,
}

#[derive(Debug, PartialEq, Clone, Copy)]
pub struct WorldCoordinates {
    pub x: f64,
    pub y: f64,
}

impl DifferentialDrive {
    pub fn new(x: f64, y: f64, wheel_base: f64) -> Self {
        assert!(wheel_base > 0.0);

        DifferentialDrive {
            pose: Pose2D { x, y, theta: 0.0 },
            left_velocity: 0.0,
            right_velocity: 0.0,
            wheel_base,
        }
    }

    pub fn set_wheel_speeds(&mut self, left: f64, right: f64) {
        self.left_velocity = left;
        self.right_velocity = right;
    }

    pub fn step(&mut self, dt: f64) {
        assert!(dt >= 0.0 && dt.is_finite());

        let linear_velocity = (self.right_velocity + self.left_velocity) / 2.0;

        let angular_velocity = (self.right_velocity - self.left_velocity) / self.wheel_base;

        self.pose.x += linear_velocity * self.pose.theta.cos() * dt;

        self.pose.y += linear_velocity * self.pose.theta.sin() * dt;

        self.pose.theta += angular_velocity * dt;
        // Keep orientation within -PI and PI.
        self.pose.theta = (self.pose.theta + PI).rem_euclid(2.0 * PI) - PI;
    }
}

impl World {
    pub fn new(width: f64, height: f64, cell_resolution: f64, origin: WorldCoordinates) -> Self {
        assert!(width > 0.0 && height > 0.0 && cell_resolution > 0.0);

        World {
            width,
            height,
            cell_resolution,
            origin,
        }
    }

    pub fn world_to_grid(
        &self,
        current_position: WorldCoordinates,
    ) -> Result<GridCoordinates, WorldError> {
        let x_max = self.origin.x + self.width;

        let y_max = self.origin.y + self.height;

        if !current_position.x.is_finite() || !current_position.y.is_finite() {
            return Err(WorldError::InvalidCoordinates);
        }

        if current_position.x < self.origin.x || current_position.x >= x_max {
            return Err(WorldError::OutOfBounds);
        }

        if current_position.y < self.origin.y || current_position.y >= y_max {
            return Err(WorldError::OutOfBounds);
        }

        let column = (current_position.x - self.origin.x) / self.cell_resolution;
        let row = (current_position.y - self.origin.y) / self.cell_resolution;

        let grid_coordinates = GridCoordinates {
            column: column.floor() as i64,
            row: row.floor() as i64,
        };

        Ok(grid_coordinates)
    }

    pub fn grid_to_world(&self, col: i64, row: i64) -> Result<WorldCoordinates, WorldError> {
        if col < 0 || col >= self.grid_dimensions().columns {
            return Err(WorldError::OutOfBounds);
        }

        if row < 0 || row >= self.grid_dimensions().rows {
            return Err(WorldError::OutOfBounds);
        }

        let x = self.origin.x + ((col as f64) + 0.5) * self.cell_resolution;
        let y = self.origin.y + ((row as f64) + 0.5) * self.cell_resolution;

        let world_coordinates = WorldCoordinates { x, y };

        Ok(world_coordinates)
    }

    pub fn grid_dimensions(&self) -> GridDimensions {
        assert!(self.cell_resolution > 0.0);

        let columns = self.width / self.cell_resolution;
        let rows = self.height / self.cell_resolution;

        GridDimensions {
            columns: columns.floor() as i64,
            rows: rows.floor() as i64,
        }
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
