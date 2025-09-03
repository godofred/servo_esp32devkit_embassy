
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
        move_to_high_plane(shoulder_joint, elbow_joint).await;
        Timer::after_millis(1000).await;
        close_claw(claw_joint);
        Timer::after_millis(500).await;
        move_base_right(base_joint);
        Timer::after_millis(1000).await;
        open_claw(claw_joint);
        Timer::after_millis(500).await;
        move_to_ground_plane(shoulder_joint, elbow_joint).await;
        Timer::after_millis(1000).await;
        close_claw(claw_joint);
        Timer::after_millis(500).await;
        move_to_high_plane(shoulder_joint, elbow_joint).await;
        Timer::after_millis(1000).await;
        move_base_left(base_joint);
        Timer::after_millis(1000).await;
        move_to_ground_plane(shoulder_joint, elbow_joint).await;
        Timer::after_millis(1000).await;
        open_claw(claw_joint);
        Timer::after_millis(500).await;
    }
}


async fn move_to_very_low_plane(shoulder_joint: &mut Joint, elbow_joint: &mut Joint) {
    move_joint_to_angle(elbow_joint, elbow_joint.min_angle);
    move_joint_to_angle(shoulder_joint, shoulder_joint.max_angle);
}

async fn move_to_ground_plane(shoulder_joint: &mut Joint, elbow_joint: &mut Joint) {
    move_joint_to_angle(elbow_joint, elbow_joint.min_angle + 45.0);
    move_joint_to_angle(shoulder_joint, shoulder_joint.max_angle - 38.0);
}

async fn move_to_high_plane(shoulder_joint: &mut Joint, elbow_joint: &mut Joint) {
    move_joint_to_angle(elbow_joint, elbow_joint.max_angle);
    move_joint_to_angle(shoulder_joint, shoulder_joint.min_angle);

}

fn open_claw(claw_joint: &mut Joint) {
    move_joint_to_angle(claw_joint, claw_joint.min_angle);
}

fn close_claw(claw_joint: &mut Joint) {
    move_joint_to_angle(claw_joint, claw_joint.max_angle);
}

fn move_base_right(base_joint: &mut Joint) {
    move_joint_to_angle(base_joint, base_joint.min_angle);
}

fn move_base_left(base_joint: &mut Joint) {
    move_joint_to_angle(base_joint, base_joint.max_angle);
}

fn move_base_middle(base_joint: &mut Joint) {
    move_joint_to_angle(base_joint, base_joint.max_angle+base_joint.min_angle/2.0);
}

fn move_joint_to_angle(
    joint: &mut Joint,
    angle_to_move: f32,
) {
    log::info!("Setting {} to {angle_to_move} degrees", joint.name);
    joint.ledc_driver.set_duty(angle_to_duty(angle_to_move)).unwrap();
}

fn angle_to_duty(angle: f32) -> u32 {
    let min_duty = 128_f32;
    let max_duty = 512_f32;
    let min_angle = -90_f32;
    let max_angle = 90_f32;

    ((angle - min_angle) * (max_duty - min_duty) / (max_angle - min_angle) + min_duty).round()
        as u32
}