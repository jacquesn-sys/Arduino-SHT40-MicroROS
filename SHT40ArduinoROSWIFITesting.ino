/*
Header Inclusion: Includes the necessary libraries for Arduino functionality, Wi-Fi communication, micro-ROS setup, and the SHT40 sensor driver.
*/
#include <Arduino.h>
#include <WiFi.h>
#include <micro_ros_arduino.h>

#include <stdio.h>
#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>

#include <std_msgs/msg/float32.h>
#include <Adafruit_SHT4x.h>

/*
ssid and password are your Wi-Fi network credentials.
agent_ip is the IP address of your Raspberry Pi running the micro-ROS Agent.
agent_port is the port the agent is listening on, typically 8888 for UDP.
*/

// -------------------- Wi-Fi & Agent (mutable C strings for older API) --------------------
char WIFI_SSID[]     = "CheWiFi";
char WIFI_PASSWORD[] = "thingsarehappening";
char AGENT_IP[]      = "10.1.100.40";   // Pi's IP as STRING
uint16_t AGENT_PORT  = 8888;

// -------------------- Node & Topics --------------------
const char *NODE_NAME       = "sht40_sensor_1";
const char *TEMP_TOPIC_NAME = "sht40_sensor_1/temperature";
const char *HUM_TOPIC_NAME  = "sht40_sensor_1/humidity";


// -------------------- Objects --------------------
Adafruit_SHT4x sht40;
rcl_publisher_t temp_pub, hum_pub;
std_msgs__msg__Float32 temp_msg, hum_msg;

rclc_support_t support;
rcl_allocator_t allocator;
rcl_node_t node;
rcl_timer_t timer;
rclc_executor_t executor;

/*Error Handling: The RCCHECK macro and error_loop function provide a simple 
way to halt execution if a critical micro-ROS function fails, indicated by a flashing LED.*/

// -------------------- Error helpers --------------------
#define RCCHECK(fn)      do { rcl_ret_t rc = (fn); if (rc != RCL_RET_OK) error_loop(); } while (0)
#define RCSOFTCHECK(fn)  do { (void)(fn); } while (0)

void error_loop() {
  pinMode(LED_BUILTIN, OUTPUT);
  while (1) {
    digitalWrite(LED_BUILTIN, HIGH); delay(100);
    digitalWrite(LED_BUILTIN, LOW);  delay(100);
  }
}


/*Timer Callback Function:
Read Sensor: Reads the temperature and humidity data from the SHT40 sensor.
Publish Data: Creates Float32 messages with the sensor data and publishes them to the /sht40_sensor_1/temperature and /sht40_sensor_1/humidity topics.*/
// -------------------- Timer callback --------------------
void timer_cb(rcl_timer_t *timer, int64_t /*last_call_time*/) {
  if (!timer) return;

  sensors_event_t humidity, temp;
  if (sht40.getEvent(&humidity, &temp)) {
    temp_msg.data = temp.temperature;
    hum_msg.data  = humidity.relative_humidity;
    RCSOFTCHECK(rcl_publish(&temp_pub, &temp_msg, NULL));
    RCSOFTCHECK(rcl_publish(&hum_pub,  &hum_msg,  NULL));
  } else {
    Serial.println("Error reading SHT40 sensor!");
  }
}

/*
Setup Function:
Wi-Fi Connection: It connects the ESP32 to your local Wi-Fi network.
micro-ROS Transport: The set_microros_wifi_transports function configures micro-ROS to use UDP over Wi-Fi, telling the ESP32 where to find the micro-ROS Agent.
Node and Publisher Initialization: The code creates the ROS 2 node and two publishers—one for temperature and one for humidity.
Timer: A timer is initialized to trigger the timer_callback function at a regular interval (e.g., every 1000 ms).
*/
void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("\nBooting...");

  // ---- Wi-Fi ----
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  Serial.print("Connecting to Wi-Fi");
  while (WiFi.status() != WL_CONNECTED) { delay(300); Serial.print("."); }
  Serial.print("\nWi-Fi connected, ESP32 IP: "); Serial.println(WiFi.localIP());

  // ---- Sensor ----
  Wire.begin();
  if (!sht40.begin()) {
    Serial.println("Couldn't find SHT40 sensor!");
    error_loop();
  }
  Serial.println("Found SHT40 sensor!");

  // ---- micro-ROS transport (older API uses strings) ----
  set_microros_wifi_transports(WIFI_SSID, WIFI_PASSWORD, AGENT_IP, AGENT_PORT);

  // ---- Wait for the agent (up to ~10 seconds) ----
  bool agent_ok = false;
  for (int i = 0; i < 10; ++i) {
    if (RMW_RET_OK == rmw_uros_ping_agent(1000, 1)) {  // 1 s timeout
      agent_ok = true;
      break;
    }
    Serial.println("Waiting for micro-ROS agent...");
    delay(1000);
  }
  if (!agent_ok) {
    Serial.println("Agent not reachable yet; continuing (will retry internally).");
  } else {
    Serial.println("micro-ROS agent reachable.");
  }

  // ---- micro-ROS init ----
  allocator = rcl_get_default_allocator();

  RCCHECK(rclc_support_init(&support, 0, NULL, &allocator));
  RCCHECK(rclc_node_init_default(&node, NODE_NAME, "", &support));

  RCCHECK(rclc_publisher_init_default(
      &temp_pub, &node,
      ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32),
      TEMP_TOPIC_NAME));

  RCCHECK(rclc_publisher_init_default(
      &hum_pub, &node,
      ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32),
      HUM_TOPIC_NAME));

  const unsigned int period_ms = 1000;
  RCCHECK(rclc_timer_init_default(
      &timer, &support, RCL_MS_TO_NS(period_ms), timer_cb));

  RCCHECK(rclc_executor_init(&executor, &support.context, 1, &allocator));
  RCCHECK(rclc_executor_add_timer(&executor, &timer));

  Serial.println("micro-ROS node ready.");
}

/*Loop Function: The rclc_executor_spin_some function runs continuously to process all pending micro-ROS events, including the timer that publishes the sensor data.*/
// -- Arduino Loop function --
void loop() {
  RCSOFTCHECK(rclc_executor_spin_some(&executor, RCL_MS_TO_NS(100)));
}
