/*
  RAT-IN-A-MAZE: Autonomous Path Solver Robot
  - Platform: Arduino (UNO/MEGA-compatible)
  - Sensors: IR (left/front/right), Ultrasonic (front, NewPing), PIR (motion)
  - Algorithm: Optimized BFS with Manhattan-distance pruning + live sensor updates
  - Fusion: Simple 1D Kalman filter (IR + Ultrasonic)
  - Actuation: Differential drive with generic H-bridge (e.g., L298N/L293D)

  HOW TO ADAPT:
  1) Update pin assignments (IR, ultrasonic trig/echo, PIR, motor pins).
  2) Calibrate: distance thresholds, speed, and timing constants for one-cell move and 90° turns.
  3) Adjust grid size to maze scale and memory limits (UNO users: keep small).
  4) Set GOAL_X/GOAL_Y for the test maze. If using an exit-detection scheme, replace the goal condition.

  NOTE:
  - This sketch is structured for clarity and extensibility rather than minimal size.
  - Comments are verbose to aid readability and further customization.
*/

#include <Arduino.h>
#include <NewPing.h> // Install Library: "NewPing" by Tim Eckel

/************ USER CONFIGURATION ************/
// Grid (keep small on UNO)
static const uint8_t GRID_W = 12;
static const uint8_t GRID_H = 12;

// Define the start pose (grid coordinates and orientation)
static const uint8_t START_X = 0;
static const uint8_t START_Y = 0;

// Define the goal cell (change for the test maze)
static const uint8_t GOAL_X = 10;
static const uint8_t GOAL_Y = 10;

// Orientation enumeration
enum Heading : uint8_t
{
  NORTH = 0,
  EAST = 1,
  SOUTH = 2,
  WEST = 3
};

// Sensor pins (adjust to wiring)
static const uint8_t IR_LEFT_PIN = A0;  // Analog IR proximity (left)
static const uint8_t IR_FRONT_PIN = A1; // Analog IR proximity (front)
static const uint8_t IR_RIGHT_PIN = A2; // Analog IR proximity (right)

static const uint8_t US_TRIG_PIN = 9; // Ultrasonic trigger
static const uint8_t US_ECHO_PIN = 8; // Ultrasonic echo
static const uint8_t US_MAX_CM = 200; // Max range for NewPing (cm)

static const uint8_t PIR_PIN = 7; // PIR motion sensor (digital)

// Motor driver pins (example for L298N-style)
static const uint8_t ENA = 5; // PWM Left
static const uint8_t IN1 = 2;
static const uint8_t IN2 = 3;

static const uint8_t ENB = 6; // PWM Right
static const uint8_t IN3 = 4;
static const uint8_t IN4 = 12;

// Motion tuning (requires calibration for chassis/battery/surface)
static const uint8_t BASE_SPEED_PWM = 160;    // Nominal PWM
static const uint16_t MOVE_ONE_CELL_MS = 650; // Time to advance one cell
static const uint16_t TURN_90_MS = 350;       // Time to rotate ~90 degrees
static const uint16_t BRAKE_MS = 120;         // Brief brake to stabilize

// Distance thresholds (tune per sensors/environment)
static const float SAFE_WALL_CM = 18.0f;      // Consider obstacle if closer than this
static const int IR_WALL_RAW_THRESHOLD = 300; // If analog IR > threshold => close obstacle

// Fusion tuning for Kalman filter (process and measurement noise)
static const float KF_Q = 0.6f; // Process noise variance
static const float KF_R = 8.0f; // Measurement noise variance (per update)

/************ GLOBAL STATE ************/
NewPing sonar(US_TRIG_PIN, US_ECHO_PIN, US_MAX_CM);

// Occupancy/grid structures
// 0 = unknown, 1 = free, 2 = blocked
uint8_t occupancy[GRID_W][GRID_H];

// Visited/came-from for BFS
bool visited[GRID_W][GRID_H];
int8_t parentX[GRID_W][GRID_H];
int8_t parentY[GRID_W][GRID_H];

// Current robot pose in the grid
uint8_t curX = START_X;
uint8_t curY = START_Y;
Heading curH = NORTH;

// A simple queue for BFS (fixed-size arrays)
struct Cell
{
  int8_t x, y;
};
Cell queueBuf[GRID_W * GRID_H];
int qHead = 0, qTail = 0;

// Planned path buffer from BFS
Cell pathBuf[GRID_W * GRID_H];
int pathLen = 0;
int pathIdx = 0; // next waypoint index to execute

// Flag for motion stop when PIR detects movement
volatile bool motionDetected = false;

/************ UTILS ************/
inline bool inBounds(int x, int y)
{
  return x >= 0 && y >= 0 && x < GRID_W && y < GRID_H;
}

inline int manhattan(int x1, int y1, int x2, int y2)
{
  return abs(x1 - x2) + abs(y1 - y2);
}

void resetQueue() { qHead = qTail = 0; }
bool qEmpty() { return qHead == qTail; }
bool qPush(Cell c)
{
  int next = (qTail + 1);
  if (next >= (int)(GRID_W * GRID_H))
    return false;
  queueBuf[qTail] = c;
  qTail = next;
  return true;
}
Cell qPop()
{
  Cell c = queueBuf[qHead];
  qHead++;
  return c;
}

/************ 1D KALMAN FILTER FOR DISTANCE ************/
struct Kalman1D
{
  float x; // estimate
  float P; // estimate covariance
  float Q; // process noise
  float R; // measurement noise
  Kalman1D() : x(100.0f), P(50.0f), Q(KF_Q), R(KF_R) {}
  void setNoise(float q, float r)
  {
    Q = q;
    R = r;
  }
  float update(float z)
  {
    // Predict
    float x_pred = x;
    float P_pred = P + Q;

    // Update
    float K = P_pred / (P_pred + R);
    x = x_pred + K * (z - x_pred);
    P = (1.0f - K) * P_pred;
    return x;
  }
} kfFront;

/************ SENSOR READS ************/
// Convert IR analog reading to a rough distance estimate (cm).
// Form is highly sensor-specific; this is a generic inverse model.
// Calibrate for the specific IR module used.
float irAnalogToCm(int raw)
{
  // Avoid div by zero; clamp raw to a minimum
  int r = max(raw, 1);
  // Simple empirical mapping: distance ≈ k / raw + b
  // Tune k and b by measuring known distances vs raw values.
  const float k = 10000.0f;
  const float b = 0.0f;
  float cm = (k / (float)r) + b;
  cm = constrain(cm, 4.0f, (float)US_MAX_CM);
  return cm;
}

// Read ultrasonic distance (cm) using NewPing
float readUl
