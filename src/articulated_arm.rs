
use embassy_time::Timer;
use esp_idf_svc::hal::ledc::LedcDriver;

pub struct Joint {
    pub name: &'static str,
    pub min_angle: f32,
    pub max_angle: f32,
    pub ledc_driver: LedcDriver<'static>,
}

#[embassy_executor::task]
pub async fn robot_arm_pick_up(shoulder_joint: &'static mut Joint, elbow_joint: &'static mut Joint, claw_joint: &'static mut Joint, base_joint: &'static mut Joint) {
    log::info!("Starting pickup task");

    loop {
        open_claw(claw_joint);

        move_to_high_plane(shoulder_joint, elbow_joint).await;
        move_base_right(base_joint);
        move_to_ground_plane(shoulder_joint, elbow_joint).await;

        close_claw(claw_joint);
        
        move_to_high_plane(shoulder_joint, elbow_joint).await;
        move_base_left(base_joint);
        move_to_ground_plane(shoulder_joint, elbow_joint).await;

        // open_claw_and_move_base_right_at_the_same_time(claw_joint, base_joint).await;
        // close_claw_and_move_base_left_at_the_same_time(claw_joint, base_joint).await;
    }
}


async fn move_to_very_low_plane(shoulder_joint: &mut Joint, elbow_joint: &mut Joint) {
    move_joint_to_angle_slowly(elbow_joint, elbow_joint.min_angle, false);
    move_joint_to_angle_slowly(shoulder_joint, shoulder_joint.max_angle, false);
    Timer::after_millis(600).await;
}

async fn move_to_ground_plane(shoulder_joint: &mut Joint, elbow_joint: &mut Joint) {
    move_joint_to_angle_slowly(elbow_joint, elbow_joint.min_angle + 45.0, false);
    move_joint_to_angle_slowly(shoulder_joint, shoulder_joint.max_angle - 45.0, false);
    Timer::after_millis(600).await;
}

async fn move_to_high_plane(shoulder_joint: &mut Joint, elbow_joint: &mut Joint) {
    move_joint_to_angle_slowly(elbow_joint, elbow_joint.max_angle, false);
    move_joint_to_angle_slowly(shoulder_joint, shoulder_joint.min_angle, false);
    Timer::after_millis(600).await;
}

fn open_claw(claw_joint: &mut Joint) {
    move_joint_to_angle_slowly(claw_joint, claw_joint.min_angle, true);
}

fn close_claw(claw_joint: &mut Joint) {
    move_joint_to_angle_slowly(claw_joint, claw_joint.max_angle, true);
}

fn move_base_right(base_joint: &mut Joint) {
    move_joint_to_angle_slowly(base_joint, base_joint.min_angle, true);
}

fn move_base_left(base_joint: &mut Joint) {
    move_joint_to_angle_slowly(base_joint, base_joint.max_angle, true);
}

fn move_base_middle(base_joint: &mut Joint) {
    move_joint_to_angle_slowly(base_joint, base_joint.max_angle+base_joint.min_angle/2.0, true);
}

async fn open_claw_and_move_base_right_at_the_same_time(claw_joint: &mut Joint, base_joint: &mut Joint) {
    move_joint_to_angle_slowly(claw_joint, claw_joint.min_angle, false);
    move_joint_to_angle_slowly(base_joint, base_joint.min_angle, false);
    Timer::after_millis(600).await;
}

async fn close_claw_and_move_base_left_at_the_same_time(claw_joint: &mut Joint, base_joint: &mut Joint) {
    move_joint_to_angle_slowly(claw_joint, claw_joint.max_angle, false);
    move_joint_to_angle_slowly(base_joint, base_joint.max_angle, false);
    Timer::after_millis(600).await;
}

fn move_joint_to_angle(
    joint: &mut Joint,
    angle_to_move: f32,
) {
    log::info!("Setting {} to {angle_to_move} degrees", joint.name);
    joint.ledc_driver.set_duty(angle_to_duty(angle_to_move)).unwrap();
}

fn move_joint_to_angle_slowly(
    joint: &mut Joint,
    angle_to_move: f32,
    wait: bool,
) {
    log::info!("Setting {} to {angle_to_move} degrees", joint.name);
    joint.ledc_driver.fade_with_time(angle_to_duty(angle_to_move), 500, wait).unwrap();
}

fn angle_to_duty(angle: f32) -> u32 {
    let min_duty = 128_f32;
    let max_duty = 512_f32;
    let min_angle = -90_f32;
    let max_angle = 90_f32;

    ((angle - min_angle) * (max_duty - min_duty) / (max_angle - min_angle) + min_duty).round()
        as u32
}