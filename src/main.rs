use embassy_executor::Spawner;
use embassy_time::Timer;
use esp_idf_svc::hal::gpio::PinDriver;
use esp_idf_svc::hal::gpio::{self, OutputPin};
use esp_idf_svc::hal::peripherals;

use esp_idf_svc::hal::ledc::Resolution;
use esp_idf_svc::hal::ledc::{config::TimerConfig, LedcDriver, LedcTimerDriver};
use esp_idf_svc::hal::units::Hertz;

mod wifi_connection;
mod articulated_arm;

fn init() {
    let _ = esp_idf_svc::sys::link_patches();
    esp_idf_svc::log::EspLogger::initialize_default();
}

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    init();

    let peripherals = peripherals::Peripherals::take().unwrap();

    log::info!("Hello, world!");

    let led_gpio = peripherals.pins.gpio2.downgrade_output();
    let led_pin = gpio::PinDriver::output(led_gpio).unwrap();
    spawner.spawn(blink_task(led_pin)).unwrap();

    let _wifi = wifi_connection::async_connect_wifi(peripherals.modem).await;

    let ledc_timer_config = TimerConfig {
        frequency: Hertz(50),
        resolution: Resolution::Bits12,
    };
    let servo_timer = peripherals.ledc.timer0;
    let ledc_timer_driver = LedcTimerDriver::new(servo_timer, &ledc_timer_config).unwrap();

    let claw_ledc_channel = peripherals.ledc.channel0;
    let base_ledc_channel = peripherals.ledc.channel1;
    let shoulder_ledc_channel = peripherals.ledc.channel2;
    let elbow_ledc_channel = peripherals.ledc.channel3;

    let claw_pin = peripherals.pins.gpio26.downgrade_output(); // blue cable
    let base_pin = peripherals.pins.gpio32.downgrade_output(); // purple cable
    let shoulder_pin = peripherals.pins.gpio33.downgrade_output(); // green cable
    let elbow_pin = peripherals.pins.gpio25.downgrade_output(); // yellow cable

    let claw_ledc_driver =
        LedcDriver::new(claw_ledc_channel, &ledc_timer_driver, claw_pin).unwrap();
    let base_ledc_driver =
        LedcDriver::new(base_ledc_channel, &ledc_timer_driver, base_pin).unwrap();
    let shoulder_ledc_driver =
        LedcDriver::new(shoulder_ledc_channel, &ledc_timer_driver, shoulder_pin).unwrap();
    let elbow_ledc_driver =
        LedcDriver::new(elbow_ledc_channel, &ledc_timer_driver, elbow_pin).unwrap();

    let claw_joint = Box::leak(Box::new(articulated_arm::Joint {
        name: "claw",
        min_angle: -30.0, // open
        max_angle: 90.0, // closed
        ledc_driver: claw_ledc_driver,
    }));
    let base_joint = Box::leak(Box::new(articulated_arm::Joint {
        name: "base",
        min_angle: -90.0, // right
        max_angle: 90.0, // left
        ledc_driver: base_ledc_driver,
    }));
    let shoulder_joint = Box::leak(Box::new(articulated_arm::Joint {
        name: "shoulder",
        min_angle: -30.0, // up/retracted
        max_angle: 90.0, // down/extended
        ledc_driver: shoulder_ledc_driver,
    }));
    let elbow_joint = Box::leak(Box::new(articulated_arm::Joint {
        name: "elbow",
        min_angle: -10.0, // down
        max_angle: 90.0, // up
        ledc_driver: elbow_ledc_driver,
    }));

    spawner.spawn(articulated_arm::robot_arm_pick_up(shoulder_joint, elbow_joint, claw_joint, base_joint)).unwrap();
    std::mem::forget(_wifi);
}


#[embassy_executor::task(pool_size = 2)]
async fn blink_task(mut pin: PinDriver<'static, gpio::AnyOutputPin, gpio::Output>) {
    log::info!("Starting blink task on GPIO {}!", pin.pin());
    loop {
        pin.set_high().unwrap();
        Timer::after_millis(500).await;
        pin.set_low().unwrap();
        Timer::after_millis(500).await;
    }
}
