use crate::shared::types::{DriveCommand, Point2, VehicleSpec, VehicleState};

static I_MAX: f64 = 0.3;

static KP: f64 = 0.1;
static KI: f64 = 0.02;
static KD: f64 = 0.02;

pub struct Controller {
    pub vehicle: VehicleSpec,
    pub index: usize,
    prev_error: f64,
    integral: f64,
}

impl Controller {
    /// `vehicle` has the wheelbase and the speed and steering limits.
    pub fn new(vehicle: VehicleSpec) -> Self {
        Self { vehicle, index: 0, prev_error: 0.0, integral: 0.0 }
    }

    /// Attempts to find an intersection between the circle of radius `r` centered at `c` and the line between `u` and `v`.
    /// Returns `None` if no intersections are found.
    /// Returns the intersection point closest to `v` otherwise.
    pub fn circ_line_intersect(
        &self,
        u: &Point2,
        v: &Point2,
        c: &Point2,
        r: f64,
    ) -> Option<Point2> {
        let u_ = Point2 {
            x: u.x - c.x,
            y: u.y - c.y,
        };
        let v_ = Point2 {
            x: v.x - c.x,
            y: v.y - c.y,
        };

        let dy = v_.y - u_.y;
        let dx = v_.x - u_.x;
        let dist = dx.hypot(dy);

        let D = u_.x * v_.y - u_.y * v_.x;
        let discriminant = (r * r) * (dist * dist) - D * D;

        if discriminant < 0.0 {
            return None;
        }

        let sol1 = Point2 {
            x: (D * dy + dy.signum() * dx * discriminant.sqrt()) / (dist * dist) + c.x,
            y: (-D * dx + dy.abs() * discriminant.sqrt()) / (dist * dist) + c.y,
        };
        let sol2 = Point2 {
            x: (D * dy - dy.signum() * dx * discriminant.sqrt()) / (dist * dist) + c.x,
            y: (-D * dx - dy.abs() * discriminant.sqrt()) / (dist * dist) + c.y,
        };

        let min_x = u.x.min(v.x);
        let min_y = u.y.min(v.y);
        let max_x = u.x.max(v.x);
        let max_y = u.y.max(v.y);

        let sol1 = if min_x <= sol1.x && sol1.x <= max_x && min_y <= sol1.y && sol1.y <= max_y {
            Some(sol1)
        } else {
            None
        };
        let sol2 = if min_x <= sol2.x && sol2.x <= max_x && min_y <= sol2.y && sol2.y <= max_y {
            Some(sol2)
        } else {
            None
        };

        if sol1.is_none() && sol2.is_none() {
            Some(v_)
        } else if sol1.is_some() && sol2.is_none() {
            Some(sol1.expect("sol1 should exist"))
        } else if sol2.is_some() && sol1.is_none() {
            Some(sol2.expect("sol2 should exist"))
        } else if sol1.expect("sol1 should exist").distance(*v)
            < sol2.expect("sol2 should exist").distance(*v)
        {
            Some(sol1.expect("sol1 should exist"))
        } else {
            Some(sol2.expect("sol2 should exist"))
        }
    }

    fn pid(&mut self, error: f64, dt_s: f64) -> f64 {
        if dt_s.is_finite() && dt_s > 0.0 {
            self.integral = (self.integral + error * dt_s).clamp(-I_MAX, I_MAX);
            let derivative = (error - self.prev_error) / dt_s;
            self.prev_error = error;
            KP * error + KD * derivative + KI * self.integral
        } else {
            KP * error
        }
    }

    /// Speed and steering to follow `path`. Positive steering is a left turn.
    /// The numbers you return already have to sit inside the car's speed and steering caps.
    /// The node publishes them unchanged. `dt_s` is the time since the last call, in seconds.
    /// This starter always stops. See Controls in `docs/project.md`.
    pub fn command(&mut self, _state: &VehicleState, _path: &[Point2], _dt_s: f64) -> DriveCommand {
        let L = 0.5;

        if self.index >= _path.len() {
            println!("STOPPING {} {}", self.index, _path.len());
            return DriveCommand::STOP;
        }

        let goal_pt = if self.index == _path.len() - 1 {
            _path[self.index]
        } else {
            let mut i = self.index;
            let mut target = None;
            while i < _path.len() - 1 && target.is_none() {
                target =
                    self.circ_line_intersect(&_path[i], &_path[i + 1], &_state.pose.position, L);
                i = i + 1;
            }

            if let Some(target) = target {
                // println!("target");
                self.index = i;
                target
            } else {
                // println!("{}", self.index);
                _path[self.index]
            }
        };

        // println!("{} {}", goal_pt.x, goal_pt.y);

        // let global_ang =
        //     (goal_pt.y - _state.pose.position.y).atan2(goal_pt.x - _state.pose.position.x);
        // let local_ang = (global_ang - (_state.pose.yaw_rad + PI) % (2.0 * PI) - PI + 7.0 * PI)
        //     % (2.0 * PI)
        //     - PI;

        let Point2 { x, y } = _state.pose.inverse_transform(goal_pt);
        let l2 = x * x + y * y;
        let curvature = 2.0 * y / l2;
        let ff = (self.vehicle.wheelbase_m * curvature).atan();
        let error_rad = y.atan2(x);
        let steering_rad = ff + self.pid(error_rad, _dt_s);

        // println!("{}", steering_rad.to_degrees());
        // if steering_rad.abs() < (1.0 as f64).to_radians() {
        //     steering_rad = 0.0;
        // }

        // println!("{global_ang} {} {} {local_ang}", global_ang - _state.pose.yaw_rad, (global_ang - (_state.pose.yaw_rad + PI) % (2.0 * PI)) % (2.0 * PI));
        // println!("{}", local_ang);

        // DriveCommand {
        //     speed_mps: self.vehicle.max_speed_mps,
        //     steering_rad: 0.0,
        // }

        DriveCommand {
            // speed_mps: self.vehicle.max_speed_mps * (1.0 - (0.7 * steering_rad.abs().powi(3)) / (self.vehicle.max_steering_rad.powi(3))),
            speed_mps: self.vehicle.max_speed_mps,
            steering_rad: steering_rad.clamp(-self.vehicle.max_steering_rad, self.vehicle.max_steering_rad),
            // steering_rad: local_ang.clamp(-self.vehicle.max_steering_rad, self.vehicle.max_steering_rad),
        }
    }
}
