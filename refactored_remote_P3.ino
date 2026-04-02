/*
Code for the Super Stylus.
Takes in readings from the MPU6050 and translates them into BLE actions that are done on the PC.
Actions include:
    - Scrolling
    - Arrow Keys
    - Switching Tabs
Thurs-13, McMaster 2026
*/

#include <Adafruit_MPU6050.h>  // MPU6050 accelerometer/gyroscope driver
#include <Adafruit_Sensor.h>   // Unified sensor abstraction layer (required by MPU6050 library)
#include <Wire.h>              // I2C communication (used to talk to the MPU6050)
#include <BleCombo.h>          // BLE keyboard and mouse combo (sends keystrokes/scroll over Bluetooth)
#include <nvs_flash.h>         // Non-volatile storage (used to erase Bluetooth pairing data)

Adafruit_MPU6050 mpu;

// A quaternion describes rotation.
struct Quaternion {
    float w; // scalar part (represents how much rotation has occurred)
    float x; // x component of the rotation axis
    float y; // y component of the rotation axis
    float z; // z component of the rotation axis
};

// --- Electronic components ---
// Button/Switch
const int kButtonPin = 18;
bool button_pressed = false;

// Sampling time
const int kSampleIntervalMs = 20;
int last_sample_ms = 0;

// Initialize variables for accelerometer, gyroscope readings
float accel_x = 0;
float accel_y = 0;
float accel_z = 0;
float gyro_x = 0;
float gyro_y = 0;
float gyro_z = 0;

// --- Data Filtering ---
// Mahony filter variables
Quaternion q = { 1.0f, 0.0f, 0.0f, 0.0f }; // Mahony quaternion
const float kMahonyKi = 0.005f; // how fast the integral term grows
const float kMahonyKp = 2.0f; // how strongly to correct orientation based on current error (higher = snappier but noisier response)
// Integral accumulators that stores past errors
float integral_x = 0.0f;
float integral_y = 0.0f;
float integral_z = 0.0f;
const float kDt = kSampleIntervalMs / 1000.0f;

// Kalman filter variables
float accel_y_est = 0.0f;
float accel_y_err = 1.0f;
float accel_z_est = 0.0f;
float accel_z_err = 1.0f;
float gyro_z_est = 0.0f;
float gyro_z_err = 1.0f;

// Noise Tuning
// How much the real value is expected to change between samples (higher = tracks faster motion)
const float kProcessNoise = 0.01f; 
const float kMeasurementNoise = 0.10f; // (higher  = smoother but more lag)

// --- Gestures ---
// Gravity detection to check for o block position
const float kGravityDetectionThreshold = 6.0f;
const float kGravityValidTolerance = 2.0f;

// Values are assumed user is using their right hand
// Threshold: trigger values, upper bound and lower bound

// -- Arrow left/right --> neutral position, wrist rotating left/right (gyro Z) --
const float kArrowLeftThreshold = 1.5f;
const float kArrowRightThreshold = -1.5f;

// Arrow up/down --> neutral position, arm moving up/down (accel Z) --
const float kArrowUpThreshold = 1.0f;
const float kArrowDownThreshold = -1.0f;

// How long the button must be held after an arrow key gesture before repeating starts
const int kArrowHoldDelayMs = 1750; 
// How fast arrow keys once repeating is activated
const int kArrowRepeatIntervalMs = 300; 
// Records when the arrow gesture first fired
int arrow_hold_start_ms = 0; 
// Tracks the last time a repeat arrow was sent
int last_arrow_repeat_ms = 0;
// Track when last time arrow gesture was detected
int last_arrow_ms = 0;

// -- Tab switching --> o block position, arm moving left/right (accel Z) --
const float kTabNextThreshold = 1.2f;
const float kTabBackThreshold = -1.0f;

// How long the button must be held after an tab gesture before repeating starts
const int kTabHoldDelayMs = 1750;
// How fast tabs switch once repeating is activated
const int kTabRepeatIntervalMs = 500;
// Records when the tab gesture first fired
int tab_hold_start_ms = 0; 
// Tracks the last time a repeat tab was sent
int last_tab_repeat_ms = 0; 
// Records when the button was released after a tab gesture
int tab_release_ms = 0;
// Tracks when last time tab gesture was detected
int last_tab_ms = 0;
int last_tab_dir = 0; // direction of last tab gesture: +1 = next tab, -1 = prev tab, 0 = none
// Prevent cross-gesture with wrist
const int kArrowTabBlockMs = 300;
const int kDecelSuppressMs = 750; // how long to block the opposite tab direction after a gesture (prevents accidental reverse-tab from wrist deceleration)

// -- Scroll up/down --> o block position, wrist up/down (gyro z) --
const float kScrollUpThresholdWrist = 1.5f;
const float kScrollDownThresholdWrist = -1.5f;

// Prevents the detection block from spamming direction changes faster than the action can trigger
const int kScrollCooldownMs = 200;
// How often scroll happens once repeating is activated
const int kScrollRepeatIntervalMs = 150;
// Tracks the last time a scroll was sent
int last_scroll_repeat_ms = 0;
// Tracks the last time scroll was detected
int last_scroll_ms = 0;

// Keeps track of the current active gesture being triggered
enum ActiveGesture {
    kGestureNone,
    kGestureArrowLeft,
    kGestureArrowRight,
    kGestureArrowUp,
    kGestureArrowDown,
    kGestureTabNext,
    kGestureTabPrev,
    kGestureScrollUp,
    kGestureScrollDown
};

// Keeps track of the current active type of gesture being triggered
enum ActiveFamily {
    kFamilyNone,
    kFamilyArrow,
    kFamilyTab,
    kFamilyScroll
};

// Initialize variables to store active gesture and type of gesture
ActiveGesture active_gesture = kGestureNone;
ActiveFamily active_family = kFamilyNone;

// --- Mahony Filter ---
void mahonyFilter(float new_gyro_x, float new_gyro_y, float new_gyro_z, float new_accel_x, float new_accel_y, float new_accel_z) {
    /* 
    Estimates the sensor's 3D orientation as a quaternion (w, x, y, z) 
    based on accelerometer and gyroscope data.

    Counteracts the "drifting" over the MPU6050's gyroscope over time.

    Reference: https://forum.arduino.cc/t/low-pass-filter-for-accelerometer-high-pass-for-gyroscope/668130/2
    */

    // Calculate normal of acceleration vectors
    float norm = sqrtf(new_accel_x * new_accel_x + new_accel_y * new_accel_y + new_accel_z * new_accel_z);
    if (norm < 0.001f) {
        // if magnitude is ~0, sensor could be in free-fall or gave a bad reading --> skip this filter
        return; 
    }

    // Normalize acceleration vectors --> acceleration unit vectors (x, y, z)
    new_accel_x /= norm;
    new_accel_y /= norm;
    new_accel_z /= norm;

    // Estimate where gravity is pointing down, based on the current orientation quaternion.
    // Extract the "third column" of the rotation matrix built from the quaternion.
    // The "third column" represnets the world's z-axis (gravity direction) expressed based on the orientation of MPU6050.
    float estimated_gravity_x = 2.0f * (q.x * q.z - q.w * q.y);
    float estimated_gravity_y = 2.0f * (q.w * q.x + q.y * q.z);
    float estimated_gravity_z = q.w * q.w - q.x * q.x - q.y * q.y + q.z * q.z;

    // Compute the error between measure gravity and estimated gravity vectors.
    // Cross product is perpendicular to both vectors and its magnitude is proportional to how far apart they are.
    // Error vector indicates which axis to rotate around and by how much to align the estimated gravity with the measure gravity.
    float error_x = new_accel_y * estimated_gravity_z - new_accel_z * estimated_gravity_y;
    float error_y = new_accel_z * estimated_gravity_x - new_accel_x * estimated_gravity_z;
    float error_z = new_accel_x * estimated_gravity_y - new_accel_y * estimated_gravity_x;

    // Integral correction - accumulates small errors over time.
    // Slowly builds a bias correction that combats long-term gyro drift.
    integral_x += kMahonyKi * error_x * kDt;
    integral_y += kMahonyKi * error_y * kDt;
    integral_z += kMahonyKi * error_z * kDt;

    // Apply both proportional (immediate) and integral (accumulated) corrections to the gyro rates.
    // Proportional correction: kMahonyKp * error.
    // Creates the best estimate of true angular velocity.
    new_gyro_x += kMahonyKp * error_x + integral_x;
    new_gyro_y += kMahonyKp * error_y + integral_y;
    new_gyro_z += kMahonyKp * error_z + integral_z;

    // Calculate dq components that represent how fast that part of the quaternion is changing.
    // Quaternion derivative formulat: dq/dt = 0.5 * (cross product of q and angular velocity).
    // Angular velocity as a quaternion is [0, gyro_x, gyro_y, gyro_z].
    Quaternion dq = {
        0.5f * (-q.x * new_gyro_x - q.y * new_gyro_y - q.z * new_gyro_z),
        0.5f * (q.w * new_gyro_x + q.y * new_gyro_z - q.z * new_gyro_y),
        0.5f * (q.w * new_gyro_y - q.x * new_gyro_z + q.z * new_gyro_x),
        0.5f * (q.w * new_gyro_z + q.x * new_gyro_y - q.y * new_gyro_x)
    };
    
    // Integrate the corrected gyro rates into the quaternion
    // Euler integration: q = q_0 + (rate of change * time step)
    q.w += dq.w * kDt;
    q.x += dq.x * kDt;
    q.y += dq.y * kDt;
    q.z += dq.z * kDt;
    
    // Re-normalize quaternion to keep as a unit quaternion.
    norm = sqrtf(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
    q.w /= norm;
    q.x /= norm;
    q.y /= norm;
    q.z /= norm;
}

// --- Gravity Subtraction ---
void subtractGravity(float new_accel_x, float new_accel_y, float new_accel_z, float &d_accel_x, float &d_accel_y, float &d_accel_z) {
    /* 
    Removes the gravity component from the accelerometer reading,
    leaving only "linear acceleration" (acceleration caused by actual motion)

    Reference: https://forum.arduino.cc/t/removing-gravity-from-mpu6050-data/977167
    */
    
    const float kGrav = 9.81f; // Earth's gravity constant
    
    // Uses world-frame gravity vector [0, 0, 9.81] into the MPU6050's local frame
    // using the current orientation quaternion from the Mahony filter.
    // Similar to estimate_gravity in the mahonyFilter --> derived from the "third column" of rotation matrix
    // Scaled by gravity instead of being normalized
    // How much gravity appears on each sensor axis given current tilt
    float grav_x = 2.0f * kGrav * (q.x * q.z - q.w * q.y);
    float grav_y = 2.0f * kGrav * (q.w * q.x + q.y * q.z);
    float grav_z = kGrav * (q.w * q.w - q.x * q.x - q.y * q.y + q.z * q.z);

    // Subtract the estimated gravity from the raw accelerometer reading.
    d_accel_x = accel_x - grav_x;
    d_accel_y = accel_y - grav_y;
    d_accel_z = accel_z - grav_z;
}

// --- Kalman Filter (1D) ---
float kalmanFilter(float measurement, float &estimate, float &error) {
    /*
    Smooths out a single noisy sensor value like acceleration or angular velocity by
    blending the previous estimate with the new measurement.

    Counteracts the jittering values from the MPU6050.

    References: https://www.instructables.com/Guide-to-gyro-and-accelerometer-with-Arduino-inclu/
                https://github.com/TKJElectronics/Example-Sketch-for-IMU-including-Kalman-filter/blob/master/IMU/MPU6050/Kalman.h
                https://forum.arduino.cc/t/low-pass-filter-for-accelerometer-high-pass-for-gyroscope/668130/2
    */

    // Increase uncertainty since true value might have changed from last sample.
    error += kProcessNoise;

    // Compute the kalman gain: how much weight to give the new measurement (0 to 1)
    // If error is large relative to measurement noise (K is close to 1): trust measurement
    // Otherwise, trust estimate (K is close to 0)
    float kalman_gain = error/(error + kMeasurementNoise);

    // Blend the new measurement into the estimate
    estimate += kalman_gain * (measurement - estimate);

    // Shrink the uncertainty since new information was incorporated.
    // Higher kalman gain, the more the uncertainty drops.
    error *= (1.0f - kalman_gain);

    return estimate;
}

// --- BLE Actions ---
// Sends a single left arrow keypress over BLE
void sendArrowLeft() {
    Keyboard.write(KEY_LEFT_ARROW);
}
// Sends a single right arrow keypress over BLE
void sendArrowRight() {
    Keyboard.write(KEY_RIGHT_ARROW);
}
// Sends a single up arrow keypress over BLE
void sendArrowUp() {
    Keyboard.write(KEY_UP_ARROW);
}
// Sends a single down arrow keypress over BLE
void sendArrowDown() {
    Keyboard.write(KEY_DOWN_ARROW);
}
// Sends Ctrl+Tab over BLE to switch to the next browser/app tab
void sendNextTab() {
    Keyboard.press(KEY_LEFT_CTRL);
    Keyboard.press(KEY_TAB);
    delay(10);
    Keyboard.releaseAll();
}
// Sends Ctrl+Shift+Tab over BLE to switch to the previous browser/app tab
void sendPrevTab() {
    Keyboard.press(KEY_LEFT_CTRL);
    Keyboard.press(KEY_LEFT_SHIFT);
    Keyboard.press(KEY_TAB);
    delay(10);
    Keyboard.releaseAll();
}

// Scrolls the mouse wheel by wheelSteps (positive = up, negative = down)
void doScroll(int8_t wheelSteps) {
  Mouse.move(0, 0, wheelSteps);
}

// Main Program
// Runs once at power-on: initializes serial, I2C, MPU6050, and BLE keyboard/mouse
void setup() {
    Serial.begin(115200);
    Wire.begin(21, 22);
    pinMode(kButtonPin, INPUT_PULLUP); // LOW = pressed, HIGH = not pressed

    // If the button is held at power-on, clear all stored Bluetooth pairing data.
    // Pair to a new device without re-uploading code.
    if (digitalRead(kButtonPin) == LOW) {
    Serial.println("Button held at boot — clearing Bluetooth bonds...");
    nvs_flash_erase(); // wipe all stored pairing/bond data
    nvs_flash_init();  // re-initialize NVS so the ESP32 can use it again
    Serial.println("Bonds cleared. Ready to pair with a new device.");
    delay(1000);
    }

    while (!mpu.begin()) {
        Serial.println("MPU6050 not connected!");
        delay(1000);
    }

    mpu.setAccelerometerRange(MPU6050_RANGE_8_G);
    mpu.setGyroRange(MPU6050_RANGE_500_DEG);
    mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);

    Serial.println("MPU6050 Ready");

    Keyboard.begin();
    Mouse.begin();

    Serial.println("Device ready...");
    last_sample_ms = millis();
}

// Runs repeatedly: reads sensors, filters data, detects gestures, and sends BLE actions
void loop() {
    int now = millis();
    if (now - last_sample_ms < kSampleIntervalMs) {
        return;
    }
    last_sample_ms = now;

    sensors_event_t a, g, temp;
    mpu.getEvent(&a, &g, &temp);

    accel_x = a.acceleration.x;
    accel_y = a.acceleration.y;
    accel_z = a.acceleration.z;
    gyro_x = g.gyro.x;
    gyro_y = g.gyro.y;
    gyro_z = g.gyro.z;

    // Estimate the 3D orientation of the MPU6050 (to be used for gravity subtraction)
    mahonyFilter(gyro_x, gyro_y, gyro_z, accel_x, accel_y, accel_z);

    button_pressed = (digitalRead(kButtonPin) == LOW);
    if (!button_pressed) {
        if (active_family == kFamilyTab) {
            // Record the tab release time so the suppress window carries across button presses
            tab_release_ms = now;
        }
        
        // Reset the active gestures and type of gestures
        active_gesture = kGestureNone;
        active_family = kFamilyNone;
        
        // Reset the last fired gestures
        last_tab_ms = 0;
        last_tab_dir = 0;
        last_arrow_ms = 0;
        last_scroll_ms = 0;
        last_scroll_repeat_ms = 0;

        // Reset the Kalman filter
        accel_y_est = 0.0f;
        accel_y_err = 1.0f;
        accel_z_est = 0.0f;
        accel_z_err = 1.0f;
        gyro_z_est = 0.0f;
        gyro_z_err = 1.0f;
        
        return;
    }

    // Store the acceleration vectors with gravity subtraction
    float d_accel_x;
    float d_accel_y;
    float d_accel_z;
    subtractGravity(accel_x, accel_y, accel_z, d_accel_x, d_accel_y, d_accel_z);

    // Filter necessary acceleration and gyroscope readings (with gravity subtraction)
    float accel_y_filtered = kalmanFilter(d_accel_y, accel_y_est, accel_y_err);
    float accel_z_filtered = kalmanFilter(d_accel_z, accel_z_est, accel_z_err);
    float gyro_z_filtered = kalmanFilter(gyro_z, gyro_z_est, gyro_z_err);

    // --- Debug ---
    Serial.print("az_raw: ");
    Serial.print(accel_z);
    Serial.print(" az_f: ");
    Serial.print(accel_z_filtered);
    Serial.print(" | ay_raw: ");
    Serial.print(accel_y);
    Serial.print(" ay_f: ");
    Serial.print(accel_y_filtered);
    Serial.print(" | gz_raw: ");
    Serial.print(gyro_z);
    Serial.print(" gz_f: ");
    Serial.println(gyro_z_filtered);

    if (!Keyboard.isConnected()) {
        // If bluetooth is not connected, do nothing.
        return;
    }

    // --- Differentiating between gravity and flicking/whipping ---
    // Estimate how much gravity is acting on the y-axis using Mahony quaternion.
    float grav_y_est = 2.0f * 9.81f * (q.w * q.x + q.y * q.z);

    // Check that the total accelerometer magnitude is close to 9.81.
    float accel_magnitude = sqrtf(accel_x * accel_x + accel_y * accel_y + accel_z * accel_z);
    bool gravity_valid = (fabsf(accel_magnitude - 9.81f) < kGravityValidTolerance);

    // --- Handle Position ---
    bool handle_oblock = gravity_valid && (accel_y > kGravityDetectionThreshold || accel_y < -kGravityDetectionThreshold); // horizontal position
    bool accel_y_flipped = (accel_y < -kGravityDetectionThreshold); // user switches to using left hand
    
    // --- Arrow Left/Right (Wrist Left/Right, Neutral) ---
    // Blocks wrist gestures when the handle is in O-block position (to prevent cross-triggering with tab/scroll)
    bool wrist_allowed = !(grav_y_est > kGravityDetectionThreshold || grav_y_est < -kGravityDetectionThreshold);
    if (wrist_allowed && active_family == kFamilyNone) {
        if (gyro_z_filtered > kArrowLeftThreshold) {
            active_family = kFamilyArrow;
            active_gesture = kGestureArrowLeft;
            last_arrow_ms = now;
            arrow_hold_start_ms = now;
            last_arrow_repeat_ms = now;
            sendArrowLeft();
        }
        else if (gyro_z_filtered < kArrowRightThreshold) {
            active_family = kFamilyArrow;
            active_gesture = kGestureArrowRight;
            last_arrow_ms = now;
            arrow_hold_start_ms = now;
            last_arrow_repeat_ms = now;
            sendArrowRight();
        }
    }

    // --- Arrow Up/Down (Arm Up/Down, Neutral) --- 
    if (gravity_valid && !handle_oblock && active_family == kFamilyNone) {
        if (accel_z_filtered > kArrowUpThreshold) {
            active_family = kFamilyArrow;
            active_gesture = kGestureArrowUp;
            arrow_hold_start_ms = now;
            last_arrow_repeat_ms = now;
            sendArrowUp();
        }
        else if (accel_z_filtered < kArrowDownThreshold) {
            active_family = kFamilyArrow;
            active_gesture = kGestureArrowDown;
            arrow_hold_start_ms = now;
            last_arrow_repeat_ms = now;
            sendArrowDown();
        }
    }

    // --- Tab Switching (Arm Left/Right, O'Block) ---
    bool wrist_recent = (now - last_arrow_ms) < kArrowTabBlockMs;
    if (!wrist_recent && handle_oblock && active_family == kFamilyNone) {
        // True if we're inside a suppress window (either mid-gesture or just after release) to block a bounce-back in the opposite direction
        bool in_suppress ((now - last_tab_ms < kDecelSuppressMs) || (now - tab_release_ms) < kDecelSuppressMs);

        if (accel_z_filtered > kTabNextThreshold && !(in_suppress && last_tab_dir == -1)) {
            active_family = kFamilyTab;
            active_gesture = kGestureTabNext;
            last_tab_ms = now;
            tab_hold_start_ms = now;
            last_tab_ms = now;
            if (accel_y_flipped) {
                sendNextTab();
                last_tab_dir = +1;
            } else {
                sendPrevTab();
                last_tab_dir = -1;
            }
        }
        else if (accel_z_filtered < kTabBackThreshold && !(in_suppress && last_tab_dir == +1)) {
            active_family = kFamilyTab;
            active_gesture = kGestureTabPrev;
            last_tab_ms = now;
            tab_hold_start_ms = now;
            last_tab_ms = now;
            if (accel_y_flipped) {
                sendPrevTab();
                last_tab_dir = -1;
            } else {
                sendNextTab();
                last_tab_dir = +1;
            }
        }
    }

    // --- Scrolling Up/Down (Arm Up/Down or Wrist Left/Right, O'Block) ---
    if (handle_oblock && (active_family == kFamilyNone || active_family == kFamilyScroll)) {
        if (now - last_scroll_ms >= kScrollCooldownMs) {
            if (gyro_z_filtered > kScrollUpThresholdWrist) {
                active_family = kFamilyScroll;
                active_gesture = accel_y_flipped ? kGestureScrollDown : kGestureScrollUp;
                last_scroll_ms = now;
            }
            else if (gyro_z_filtered < kScrollDownThresholdWrist) {
                active_family = kFamilyScroll;
                active_gesture = accel_y_flipped ? kGestureScrollUp : kGestureScrollDown;
                last_scroll_ms = now;
            }
        }
    }

    // --- Repeating Gestures ---
    switch (active_gesture) {
        case kGestureArrowLeft:
            if (now - arrow_hold_start_ms >= kArrowHoldDelayMs) {
                if (now - last_arrow_repeat_ms >= kArrowRepeatIntervalMs) {
                    last_arrow_repeat_ms = now;
                    sendArrowLeft();
                }
            }
            break;
        case kGestureArrowRight:
            if (now - arrow_hold_start_ms >= kArrowHoldDelayMs) {
                    if (now - last_arrow_repeat_ms >= kArrowRepeatIntervalMs) {
                        last_arrow_repeat_ms = now;
                        sendArrowRight();
                    }
                }
            break;
        case kGestureArrowUp:
            if (now - arrow_hold_start_ms >= kArrowHoldDelayMs) {
                if (now - last_arrow_repeat_ms >= kArrowRepeatIntervalMs) {
                    last_arrow_repeat_ms = now;
                    sendArrowUp();
                }
            }
            break;
        case kGestureArrowDown:
            if (now - arrow_hold_start_ms >= kArrowHoldDelayMs) {
                if (now - last_arrow_repeat_ms >= kArrowRepeatIntervalMs) {
                    last_arrow_repeat_ms = now;
                    sendArrowDown();
                }
            }
            break;
        case kGestureTabNext:
            if (now - tab_hold_start_ms >= kTabHoldDelayMs) {
                if (now - last_tab_repeat_ms >= kTabRepeatIntervalMs) {
                    last_tab_repeat_ms = now;
                    (accel_y < -kGravityDetectionThreshold) ? sendNextTab() : sendPrevTab();
                }
            }
            break;
        case kGestureTabPrev:
            if (now - tab_hold_start_ms >= kTabHoldDelayMs) {
                if (now - last_tab_repeat_ms >= kTabRepeatIntervalMs) {
                    last_tab_repeat_ms = now;
                    (accel_y < -kGravityDetectionThreshold) ? sendPrevTab() : sendNextTab();
                }
            }
            break;
        case kGestureScrollUp:
            if (now - last_scroll_repeat_ms >= kScrollRepeatIntervalMs) {
                last_scroll_repeat_ms = now;
                doScroll(+1);
            }
            break;
        case kGestureScrollDown:
            if (now - last_scroll_repeat_ms >= kScrollRepeatIntervalMs) {
                last_scroll_repeat_ms = now;
                doScroll(-1);
            }
            break;
        default: break; // kGestureNone
    }
}