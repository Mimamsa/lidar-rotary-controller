/*
 * ============================================================
 * HT4310 BLDC Motor Controller
 * ============================================================
 *
 * Application:
 *   LiDAR rotating platform
 *
 * Hardware:
 *   ESP32
 *   HT4310 BLDC Motor
 *   3PWM BLDC Driver
 *
 * Library:
 *   SimpleFOC 2.4.x
 *
 * Features:
 *   - Open-loop velocity control
 *   - Sinusoidal PWM
 *   - Acceleration and deceleration
 *   - Startup and running voltage control
 *   - Motor disable when stopped
 *   - Wi-Fi access point
 *   - Web-based motor control
 *   - FreeRTOS task separation
 *   - Runtime monitoring
 *
 * ============================================================
 */

#include <Arduino.h>
#include <SimpleFOC.h>
#include <WiFi.h>
#include <WebServer.h>

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>


// ============================================================
// 1. Wi-Fi configuration
// ============================================================

const char* WIFI_SSID = "SCANNER_BLDC_CONTROL";
const char* WIFI_PASSWORD = "12345678";

IPAddress local_IP(192, 168, 10, 1);
IPAddress gateway(192, 168, 10, 1);
IPAddress subnet(255, 255, 255, 0);

WebServer server(80);


// ============================================================
// 2. Motor hardware configuration
// ============================================================

// HT4310 motor parameters
constexpr int MOTOR_POLE_PAIRS = 14;

// Driver GPIO
constexpr int PIN_PWM_U = 16;
constexpr int PIN_PWM_V = 17;
constexpr int PIN_PWM_W = 5;
constexpr int PIN_ENABLE = 4;

// Driver parameters
constexpr float SUPPLY_VOLTAGE = 24.0f;
constexpr float DRIVER_VOLTAGE_LIMIT = 12.0f;

constexpr long PWM_FREQUENCY = 25000;


// ============================================================
// 3. Motor control parameters
// ============================================================

// Automatically start motor after power on
constexpr bool AUTO_START = true;

// Mechanical rotation period [seconds/revolution]
constexpr float ROTATION_PERIOD = 3.0f;

// Mechanical angular velocity [rad/s]
constexpr float TARGET_VELOCITY =
    TWO_PI / ROTATION_PERIOD;

// Mechanical rotation speed [rpm]
constexpr float TARGET_RPM =
    60.0f / ROTATION_PERIOD;

// Acceleration time [s]
constexpr float ACCELERATION_TIME = 1.5f;

// Deceleration time [s]
constexpr float DECELERATION_TIME = 1.5f;

// Angular acceleration [rad/s^2]
constexpr float ACCELERATION =
    TARGET_VELOCITY / ACCELERATION_TIME;

// Angular deceleration [rad/s^2]
constexpr float DECELERATION =
    TARGET_VELOCITY / DECELERATION_TIME;

// Motor voltage during acceleration [V]
constexpr float STARTUP_VOLTAGE = 4.0f;

// Motor voltage during constant-speed operation [V]
constexpr float RUNNING_VOLTAGE = 4.0f;

// Motor voltage during deceleration [V]
constexpr float STOPPING_VOLTAGE = 4.0f;

// Voltage adjustment rate [V/s]
constexpr float VOLTAGE_RAMP_RATE = 3.0f;

// Maximum ramp calculation interval [s]
constexpr float MAX_DELTA_TIME = 0.01f;

// Status update interval [ms]
constexpr uint32_t STATUS_INTERVAL = 200;


// ============================================================
// 4. SimpleFOC motor and driver
// ============================================================

// Pure voltage-based open-loop control
BLDCMotor motor(MOTOR_POLE_PAIRS);

BLDCDriver3PWM driver(
    PIN_PWM_U,
    PIN_PWM_V,
    PIN_PWM_W,
    PIN_ENABLE
);


// ============================================================
// 5. Motor state definition
// ============================================================

enum class MotorState : uint8_t {

    STOPPED,
    ACCELERATING,
    RUNNING,
    DECELERATING

};

struct MotorStatus {

    MotorState state;

    float velocity;
    float rpm;
    float voltage;

    uint32_t runtime;
    uint32_t loopFrequency;
    uint32_t maxLoopTime;

};


// ============================================================
// 6. FreeRTOS communication
// ============================================================

// Web server -> Motor controller
QueueHandle_t commandQueue = nullptr;

// Motor controller -> Web server
QueueHandle_t statusQueue = nullptr;


// ============================================================
// 7. Motor control variables
// ============================================================

MotorState motorState = MotorState::STOPPED;

bool motorRequested = AUTO_START;
bool motorEnabled = false;

float currentVelocity = 0.0f;
float currentVoltage = 0.0f;

uint32_t previousTimeUs = 0;
uint32_t startTimeMs = 0;
uint32_t runtimeMs = 0;

uint32_t lastStatusTimeMs = 0;

uint32_t loopCounter = 0;
uint32_t loopFrequency = 0;
uint32_t maxLoopTimeUs = 0;


// ============================================================
// 8. Web interface
// ============================================================

const char INDEX_HTML[] PROGMEM = R"rawliteral(

<!DOCTYPE html>

<html lang="zh-Hant">

<head>

    <meta charset="UTF-8">

    <meta name="viewport"
          content="width=device-width, initial-scale=1.0">

    <title>LiDAR Motor Controller</title>

    <style>

        * {
            box-sizing: border-box;
        }

        body {
            margin: 0;
            padding: 20px;
            background: #10151d;
            color: #e6edf3;
            font-family: Arial, sans-serif;
        }

        .container {
            max-width: 460px;
            margin: auto;
        }

        h1 {
            font-size: 28px;
            margin-bottom: 6px;
        }

        .subtitle {
            color: #8b949e;
            margin-bottom: 25px;
        }

        .card {
            background: #1b2330;
            padding: 20px;
            border-radius: 16px;
            margin-bottom: 16px;
        }

        .label {
            color: #8b949e;
            font-size: 14px;
        }

        .status {
            font-size: 26px;
            font-weight: bold;
            margin-top: 10px;
        }

        .speed {
            font-size: 54px;
            font-weight: bold;
            margin-top: 10px;
        }

        .unit {
            font-size: 18px;
            color: #8b949e;
        }

        .row {
            display: flex;
            justify-content: space-between;
            margin: 15px 0;
        }

        button {
            width: 100%;
            height: 76px;
            border: none;
            border-radius: 14px;
            font-size: 24px;
            font-weight: bold;
            color: white;
            margin-bottom: 14px;
            cursor: pointer;
        }

        button:active {
            transform: scale(0.97);
        }

        .start {
            background: #238636;
        }

        .stop {
            background: #da3633;
        }

        #connection {
            font-size: 13px;
            text-align: center;
            color: #8b949e;
        }

    </style>

</head>

<body>

    <div class="container">

        <h1>HT4310</h1>

        <div class="subtitle">
            LiDAR Rotation Controller
        </div>

        <div class="card">

            <div class="label">
                運轉狀態
            </div>

            <div class="status" id="state">
                連線中
            </div>

        </div>

        <div class="card">

            <div class="label">
                指令轉速
            </div>

            <div class="speed">

                <span id="rpm">0.0</span>

                <span class="unit">RPM</span>

            </div>

            <div class="row">
                <span>旋轉週期</span>
                <span id="period">--</span>
            </div>

            <div class="row">
                <span>指令電壓</span>
                <span id="voltage">0.00 V</span>
            </div>

            <div class="row">
                <span>運轉時間</span>
                <span id="runtime">00:00:00</span>
            </div>

        </div>

        <button class="start"
                onclick="sendCommand('on')">

            START

        </button>

        <button class="stop"
                onclick="sendCommand('off')">

            STOP

        </button>

        <div class="card">

            <div class="label">
                系統監測
            </div>

            <div class="row">
                <span>控制迴圈頻率</span>
                <span id="frequency">0 Hz</span>
            </div>

            <div class="row">
                <span>最大迴圈間隔</span>
                <span id="maxloop">0 us</span>
            </div>

        </div>

        <div id="connection">
            Connecting...
        </div>

    </div>

    <script>

        const stateText = [
            "已停止",
            "加速中",
            "等速運轉",
            "減速中"
        ];

        const stateColor = [
            "#8b949e",
            "#e3b341",
            "#3fb950",
            "#f0883e"
        ];

        function formatTime(seconds) {

            let h = Math.floor(seconds / 3600);
            let m = Math.floor((seconds % 3600) / 60);
            let s = seconds % 60;

            return [h, m, s]
                .map(v => String(v).padStart(2, "0"))
                .join(":");

        }

        async function sendCommand(command) {

            try {

                const response = await fetch(
                    "/motor/" + command,
                    {
                        method: "POST"
                    }
                );

                if (!response.ok)
                    throw new Error();

            } catch (error) {

                document.getElementById(
                    "connection"
                ).textContent = "指令傳送失敗";

            }

        }

        async function updateStatus() {

            try {

                const response = await fetch(
                    "/motor/status",
                    {
                        cache: "no-store"
                    }
                );

                if (!response.ok)
                    throw new Error();

                const data = await response.json();

                const state =
                    document.getElementById("state");

                state.textContent =
                    stateText[data.state];

                state.style.color =
                    stateColor[data.state];

                document.getElementById(
                    "rpm"
                ).textContent =
                    data.rpm.toFixed(2);

                document.getElementById(
                    "voltage"
                ).textContent =
                    data.voltage.toFixed(2) + " V";

                document.getElementById(
                    "period"
                ).textContent =
                    data.rpm > 0.01
                    ? (60 / data.rpm).toFixed(2)
                        + " 秒／圈"
                    : "--";

                document.getElementById(
                    "runtime"
                ).textContent =
                    formatTime(data.runtime);

                document.getElementById(
                    "frequency"
                ).textContent =
                    data.frequency + " Hz";

                document.getElementById(
                    "maxloop"
                ).textContent =
                    data.maxloop + " us";

                document.getElementById(
                    "connection"
                ).textContent =
                    "ESP32 Connected";

            } catch (error) {

                document.getElementById(
                    "connection"
                ).textContent =
                    "Connection Lost";

            } finally {

                setTimeout(updateStatus, 500);

            }

        }

        updateStatus();

    </script>

</body>

</html>

)rawliteral";


// ============================================================
// 9. Error handling
// ============================================================

void fatalError(const char* message) {

    Serial.println();
    Serial.println("[ERROR]");
    Serial.println(message);

    while (true) {

        delay(1000);

    }

}


// ============================================================
// 10. Ramp function
// ============================================================

float rampValue(
    float current,
    float target,
    float rate,
    float dt
) {

    float step = rate * dt;

    if (current < target) {

        return min(current + step, target);

    }

    if (current > target) {

        return max(current - step, target);

    }

    return target;

}


// ============================================================
// 11. HTTP request handlers
// ============================================================

void handleRoot() {

    server.send_P(
        200,
        "text/html",
        INDEX_HTML
    );

}


void handleMotorOn() {

    bool command = true;

    xQueueOverwrite(
        commandQueue,
        &command
    );

    server.send(
        200,
        "text/plain",
        "START command accepted"
    );

}


void handleMotorOff() {

    bool command = false;

    xQueueOverwrite(
        commandQueue,
        &command
    );

    server.send(
        200,
        "text/plain",
        "STOP command accepted"
    );

}


void handleMotorStatus() {

    MotorStatus status;

    if (xQueuePeek(
            statusQueue,
            &status,
            0
        ) != pdTRUE) {

        server.send(
            503,
            "application/json",
            "{\"error\":\"Status unavailable\"}"
        );

        return;

    }

    char json[256];

    snprintf(
        json,
        sizeof(json),

        "{"
        "\"state\":%u,"
        "\"rpm\":%.3f,"
        "\"velocity\":%.4f,"
        "\"voltage\":%.3f,"
        "\"runtime\":%lu,"
        "\"frequency\":%lu,"
        "\"maxloop\":%lu"
        "}",

        static_cast<unsigned int>(status.state),

        status.rpm,
        status.velocity,
        status.voltage,

        static_cast<unsigned long>(status.runtime),
        static_cast<unsigned long>(status.loopFrequency),
        static_cast<unsigned long>(status.maxLoopTime)

    );

    server.sendHeader(
        "Cache-Control",
        "no-store"
    );

    server.send(
        200,
        "application/json",
        json
    );

}


void handleNotFound() {

    server.send(
        404,
        "application/json",
        "{\"error\":\"Endpoint not found\"}"
    );

}


// ============================================================
// 12. Web server task
// ============================================================

void webServerTask(void* parameter) {

    // Initialize Wi-Fi independently
    initWiFi();

    server.begin();

    Serial.println("[WiFi] Web server started");

    for (;;) {

        server.handleClient();

        vTaskDelay(1);

    }

}


// ============================================================
// 13. Motor initialization
// ============================================================

void initMotor() {

    Serial.println("[Motor] Initializing driver");

    // Driver configuration
    driver.voltage_power_supply =
        SUPPLY_VOLTAGE;

    driver.voltage_limit =
        DRIVER_VOLTAGE_LIMIT;

    driver.pwm_frequency =
        PWM_FREQUENCY;

    // Initialize driver
    if (!driver.init()) {

        fatalError(
            "Driver initialization failed"
        );

    }

    // Link motor and driver
    motor.linkDriver(&driver);

    // Open-loop velocity control
    motor.controller =
        MotionControlType::velocity_openloop;

    // Voltage torque control
    motor.torque_controller =
        TorqueControlType::voltage;

    // Sinusoidal PWM
    motor.foc_modulation =
        FOCModulationType::SinePWM;

    // Initial voltage limit
    motor.voltage_limit =
        STARTUP_VOLTAGE;

    // Velocity limit
    motor.velocity_limit =
        TARGET_VELOCITY;

    // Initial target velocity
    motor.target = 0.0f;

    // Initialize motor
    if (!motor.init()) {

        driver.disable();

        fatalError(
            "Motor initialization failed"
        );

    }

    // Initialize FOC
    if (!motor.initFOC()) {

        motor.disable();

        fatalError(
            "FOC initialization failed"
        );

    }

    // Motor disabled at startup
    motor.disable();

    motorEnabled = false;

    motorState = MotorState::STOPPED;

    Serial.println("[Motor] Initialization complete");

}


// ============================================================
// 14. Wi-Fi initialization
// ============================================================

void initWiFi() {

    Serial.println("[WiFi] Initializing");

    WiFi.mode(WIFI_AP);

    if (!WiFi.softAPConfig(
            local_IP,
            gateway,
            subnet
        )) {

        fatalError(
            "Wi-Fi AP configuration failed"
        );

    }

    if (!WiFi.softAP(
            WIFI_SSID,
            WIFI_PASSWORD
        )) {

        fatalError(
            "Wi-Fi AP initialization failed"
        );

    }

    Serial.print("[WiFi] SSID: ");
    Serial.println(WIFI_SSID);

    Serial.print("[WiFi] IP: ");
    Serial.println(WiFi.softAPIP());

    // HTTP routes
    server.on(
        "/",
        HTTP_GET,
        handleRoot
    );

    server.on(
        "/motor/on",
        HTTP_POST,
        handleMotorOn
    );

    server.on(
        "/motor/off",
        HTTP_POST,
        handleMotorOff
    );

    server.on(
        "/motor/status",
        HTTP_GET,
        handleMotorStatus
    );

    server.onNotFound(
        handleNotFound
    );

}


// ============================================================
// 15. Motor enable
// ============================================================

void enableMotor() {

    currentVelocity = 0.0f;

    currentVoltage =
        STARTUP_VOLTAGE;

    motor.target = 0.0f;

    motor.updateVoltageLimit(
        currentVoltage
    );

    motor.enable();

    motorEnabled = true;

    motorState =
        MotorState::ACCELERATING;

    startTimeMs = millis();

    runtimeMs = 0;

    previousTimeUs = micros();

    loopCounter = 0;

    maxLoopTimeUs = 0;

    lastStatusTimeMs = millis();

}


// ============================================================
// 16. Motor disable
// ============================================================

void disableMotor() {

    runtimeMs = millis() - startTimeMs;

    motor.target = 0.0f;

    motor.disable();

    motorEnabled = false;

    currentVelocity = 0.0f;

    currentVoltage = 0.0f;

    motorState =
        MotorState::STOPPED;

    loopCounter = 0;

    loopFrequency = 0;

    maxLoopTimeUs = 0;

}


// ============================================================
// 17. Receive command from web server
// ============================================================

void processMotorCommand() {

    bool command;

    if (xQueueReceive(
            commandQueue,
            &command,
            0
        ) == pdTRUE) {

        motorRequested = command;

    }

    // Start motor
    if (motorRequested && !motorEnabled) {

        enableMotor();

    }

}


// ============================================================
// 18. Motor state machine
// ============================================================

void updateMotorState(float dt) {

    float targetVoltage;

    if (motorRequested) {

        // --------------------------------------------
        // Accelerating
        // --------------------------------------------

        if (currentVelocity < TARGET_VELOCITY) {

            motorState =
                MotorState::ACCELERATING;

            currentVelocity = rampValue(
                currentVelocity,
                TARGET_VELOCITY,
                ACCELERATION,
                dt
            );

            targetVoltage =
                STARTUP_VOLTAGE;

        }

        // --------------------------------------------
        // Constant speed
        // --------------------------------------------

        else {

            motorState =
                MotorState::RUNNING;

            targetVoltage =
                RUNNING_VOLTAGE;

        }

    }

    // --------------------------------------------
    // Decelerating
    // --------------------------------------------

    else {

        motorState =
            MotorState::DECELERATING;

        currentVelocity = rampValue(
            currentVelocity,
            0.0f,
            DECELERATION,
            dt
        );

        targetVoltage =
            STOPPING_VOLTAGE;

        if (currentVelocity <= 0.0f) {

            disableMotor();

            return;

        }

    }

    // --------------------------------------------
    // Smooth voltage adjustment
    // --------------------------------------------

    float newVoltage = rampValue(
        currentVoltage,
        targetVoltage,
        VOLTAGE_RAMP_RATE,
        dt
    );

    if (newVoltage != currentVoltage) {

        currentVoltage = newVoltage;

        motor.updateVoltageLimit(
            currentVoltage
        );

    }

}


// ============================================================
// 19. Status monitoring
// ============================================================

void updateMotorStatus() {

    uint32_t now = millis();

    uint32_t elapsed =
        now - lastStatusTimeMs;

    if (elapsed < STATUS_INTERVAL) {

        return;

    }

    if (motorEnabled) {

        runtimeMs = now - startTimeMs;

        loopFrequency =
            static_cast<uint32_t>(
                loopCounter * 1000.0f / elapsed
            );

    }

    else {

        loopFrequency = 0;

    }

    MotorStatus status;

    status.state = motorState;

    status.velocity = currentVelocity;

    status.rpm =
        currentVelocity * 60.0f / TWO_PI;

    status.voltage = currentVoltage;

    status.runtime = runtimeMs / 1000;

    status.loopFrequency = loopFrequency;

    status.maxLoopTime = maxLoopTimeUs;

    xQueueOverwrite(
        statusQueue,
        &status
    );

    loopCounter = 0;

    maxLoopTimeUs = 0;

    lastStatusTimeMs = now;

}


// ============================================================
// 20. Arduino setup
// ============================================================

void setup() {

    Serial.begin(115200);

    Serial.println();
    Serial.println("==============================");
    Serial.println("HT4310 Motor Controller");
    Serial.println("==============================");

    SimpleFOCDebug::enable(&Serial);

    // Initialize motor
    initMotor();

    // Create command queue
    commandQueue = xQueueCreate(
        1,
        sizeof(bool)
    );

    // Create status queue
    statusQueue = xQueueCreate(
        1,
        sizeof(MotorStatus)
    );

    if (commandQueue == nullptr ||
        statusQueue == nullptr) {

        fatalError(
            "FreeRTOS queue creation failed"
        );

    }

    // Initial status
    MotorStatus initialStatus = {};

    initialStatus.state =
        MotorState::STOPPED;

    xQueueOverwrite(
        statusQueue,
        &initialStatus
    );

    // Create web server task on Core 0
    BaseType_t result =
        xTaskCreatePinnedToCore(
            webServerTask,
            "WebServer",
            8192,
            nullptr,
            1,
            nullptr,
            0
        );

    if (result != pdPASS) {

        fatalError(
            "Web server task creation failed"
        );

    }

    previousTimeUs = micros();

    lastStatusTimeMs = millis();

    Serial.println();

    Serial.print("Target velocity: ");
    Serial.print(TARGET_VELOCITY, 4);
    Serial.println(" rad/s");

    Serial.print("Target speed: ");
    Serial.print(TARGET_RPM, 2);
    Serial.println(" rpm");

    Serial.print("Rotation period: ");
    Serial.print(ROTATION_PERIOD, 2);
    Serial.println(" s");

    Serial.print("Startup voltage: ");
    Serial.print(STARTUP_VOLTAGE, 2);
    Serial.println(" V");

    Serial.print("Running voltage: ");
    Serial.print(RUNNING_VOLTAGE, 2);
    Serial.println(" V");

    Serial.println();

    Serial.println("System ready");
    Serial.println("Waiting for START command");

}


// ============================================================
// 21. Arduino main loop
// ============================================================

void loop() {

    // --------------------------------------------------------
    // Receive motor command
    // --------------------------------------------------------

    processMotorCommand();

    // --------------------------------------------------------
    // Idle state
    // --------------------------------------------------------

    if (!motorEnabled) {

        updateMotorStatus();

        delay(1);

        return;

    }

    // --------------------------------------------------------
    // Calculate delta time
    // --------------------------------------------------------

    uint32_t nowUs = micros();

    uint32_t elapsedUs =
        nowUs - previousTimeUs;

    previousTimeUs = nowUs;

    float dt = elapsedUs * 1e-6f;

    dt = min(dt, MAX_DELTA_TIME);

    // --------------------------------------------------------
    // Monitor loop timing
    // --------------------------------------------------------

    loopCounter++;

    if (elapsedUs > maxLoopTimeUs) {

        maxLoopTimeUs = elapsedUs;

    }

    // --------------------------------------------------------
    // Update motor state
    // --------------------------------------------------------

    updateMotorState(dt);

    // --------------------------------------------------------
    // SimpleFOC control
    // --------------------------------------------------------

    if (motorEnabled) {

        motor.loopFOC();

        motor.move(currentVelocity);

    }

    // --------------------------------------------------------
    // Update status
    // --------------------------------------------------------

    updateMotorStatus();

}