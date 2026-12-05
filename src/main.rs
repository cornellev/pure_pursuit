mod config;
mod unit;
mod loc;
mod pure_pursuit;

use prost::Message;

#[tokio::main]
async fn main() -> Result<(), Box<dyn std::error::Error + Send + Sync>> {
    println!("jaiden's shitty pure pursuit impl");
    println!("lookahead: {:?}", config::LOOKAHEAD.to_meters());
    println!("wheelbase: {:?}", config::wheelbase_m());

    println!("opening zenoh session...");

    let mut trajectory: Option<(Vec<loc::Pose>, Vec<f64>)> = None;

    let session = zenoh::open(zenoh::Config::default()).await.unwrap();

    let traj_sub = session.declare_subscriber(config::TRAJECTORY_KEY).await?;
    let pose_sub = session.declare_subscriber(config::POSE_KEY).await?;

    loop {
        tokio::select! {
            result = traj_sub.recv_async() => {
                let Ok(sample) = result else {
                    eprintln!("trajectory subscription error: {:?}", result);
                    break;
                };

                match path_from(&sample.payload().to_bytes()) {
                    Some(path) => trajectory = Some(path),
                    None => eprintln!("failed to decode path"),
                }
            }

            result = pose_sub.recv_async() => {
                let Ok(sample) = result else {
                    eprintln!("pose subscription error: {:?}", result);
                    break;
                };

                let Some((poses, speeds)) = trajectory.as_ref() else {
                    continue;
                };

                let Some(pose) = pose_from(&sample.payload().to_bytes()) else {
                    eprintln!("failed to decode pose");
                    continue;
                };

                let mut steering_angle = pure_pursuit::pure_pursuit(pose, poses.clone());
                steering_angle = steering_angle.clamp(-config::max_steering_rad(), config::max_steering_rad());
                let speed = speed_along(&pose, poses, speeds)
                    .clamp(-config::MAX_CAR_SPEED, config::MAX_CAR_SPEED);

                let payload = cev_interfaces::AckermannCommand {
                    header: Some(cev_interfaces::Header {
                        stamp_ns: now_ns(),
                        frame_id: "body".into(),
                        seq: 0,
                    }),
                    steering_angle_rad: steering_angle,
                    speed_mps: speed,
                }
                .encode_to_vec();
                session.put(config::ACKERMANN_KEY, payload).await.unwrap();
            }
        }
    }

    Ok(())
}

fn now_ns() -> u64 {
    std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map(|d| d.as_nanos() as u64)
        .unwrap_or(0)
}

fn path_from(bytes: &[u8]) -> Option<(Vec<loc::Pose>, Vec<f64>)> {
    let msg = cev_interfaces::Path::decode(bytes).ok()?;
    let mut poses = Vec::new();
    let mut speeds = Vec::new();
    for point in &msg.points {
        let pose = point.pose.as_ref()?;
        let position = pose.position.as_ref()?;
        poses.push(loc::Pose::new(position.x, position.y, pose.heading));
        speeds.push(point.speed_mps);
    }
    (!poses.is_empty()).then_some((poses, speeds))
}

fn pose_from(bytes: &[u8]) -> Option<loc::Pose> {
    let msg = cev_interfaces::Pose2Stamped::decode(bytes).ok()?;
    let pose = msg.pose.as_ref()?;
    let position = pose.position.as_ref()?;
    Some(loc::Pose::new(position.x, position.y, pose.heading))
}

/// Speed of the path point nearest the car. The planner puts 0 on the last point.
fn speed_along(pose: &loc::Pose, path: &[loc::Pose], speeds: &[f64]) -> f64 {
    let mut best = 0;
    let mut best_d = f64::MAX;
    for (i, point) in path.iter().enumerate() {
        let d = pose.distance_to(point);
        if d < best_d {
            best_d = d;
            best = i;
        }
    }
    speeds.get(best).copied().unwrap_or(0.0)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn speed_follows_the_nearest_point() {
        let path = vec![loc::Pose::new(0.0, 0.0, 0.0), loc::Pose::new(2.0, 0.0, 0.0)];
        let speeds = vec![0.8, 0.0];
        assert_eq!(speed_along(&loc::Pose::new(0.1, 0.0, 0.0), &path, &speeds), 0.8);
        assert_eq!(speed_along(&loc::Pose::new(1.9, 0.0, 0.0), &path, &speeds), 0.0);
    }
}
