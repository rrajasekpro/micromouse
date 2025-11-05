/*
 * Complete Micromouse System with Flood Fill Algorithm
 * For Arduino-based micromouse with classic 16x16 maze
 * 
 * Hardware Requirements:
 * - 4 IR distance sensors (front, left, right, back optional)
 * - 2 DC motors with encoders
 * - Motor driver (L298N or similar)
 * - Arduino Mega or similar
 */

#include <Arduino.h>

// ==================== HARDWARE PIN DEFINITIONS ====================
// Motor pins
#define MOTOR_LEFT_PWM 5
#define MOTOR_LEFT_DIR1 22
#define MOTOR_LEFT_DIR2 23
#define MOTOR_RIGHT_PWM 6
#define MOTOR_RIGHT_DIR1 24
#define MOTOR_RIGHT_DIR2 25

// Encoder pins
#define ENCODER_LEFT_A 2
#define ENCODER_LEFT_B 3
#define ENCODER_RIGHT_A 18
#define ENCODER_RIGHT_B 19

// IR Sensor pins
#define SENSOR_FRONT A0
#define SENSOR_LEFT A1
#define SENSOR_RIGHT A2
#define SENSOR_FRONT_LEFT A3
#define SENSOR_FRONT_RIGHT A4

// ==================== CONSTANTS ====================
#define MAZE_SIZE 16
#define CELL_SIZE 180  // mm
#define WALL_THRESHOLD 400  // ADC value threshold for wall detection

// Motor control constants
#define BASE_SPEED 150
#define MAX_SPEED 255
#define TURN_SPEED 120
#define ENCODER_COUNTS_PER_CELL 500  // Adjust based on your wheel/encoder
#define WHEEL_BASE 95  // Distance between wheels in mm

// PID constants
#define KP 2.0
#define KI 0.01
#define KD 1.0

// ==================== GLOBAL VARIABLES ====================
volatile long leftEncoderCount = 0;
volatile long rightEncoderCount = 0;

// Direction enums
enum Direction { NORTH = 0, EAST = 1, SOUTH = 2, WEST = 3 };
Direction currentDirection = NORTH;

// Position tracking
int currentX = 0;
int currentY = 0;

// Maze representation
uint8_t walls[MAZE_SIZE][MAZE_SIZE];  // Bit flags: 1=North, 2=East, 4=South, 8=West
int floodFillValues[MAZE_SIZE][MAZE_SIZE];
bool visited[MAZE_SIZE][MAZE_SIZE];

// Goal coordinates (center of maze)
const int goalX[] = {7, 7, 8, 8};
const int goalY[] = {7, 8, 7, 8};
const int numGoals = 4;

// ==================== ENCODER INTERRUPTS ====================
void leftEncoderISR() {
  if (digitalRead(ENCODER_LEFT_B)) leftEncoderCount++;
  else leftEncoderCount--;
}

void rightEncoderISR() {
  if (digitalRead(ENCODER_RIGHT_B)) rightEncoderCount++;
  else rightEncoderCount--;
}

// ==================== SENSOR FUNCTIONS ====================
class Sensors {
public:
  static void init() {
    pinMode(SENSOR_FRONT, INPUT);
    pinMode(SENSOR_LEFT, INPUT);
    pinMode(SENSOR_RIGHT, INPUT);
    pinMode(SENSOR_FRONT_LEFT, INPUT);
    pinMode(SENSOR_FRONT_RIGHT, INPUT);
  }

  static bool hasWallFront() {
    return analogRead(SENSOR_FRONT) > WALL_THRESHOLD;
  }

  static bool hasWallLeft() {
    return analogRead(SENSOR_LEFT) > WALL_THRESHOLD;
  }

  static bool hasWallRight() {
    return analogRead(SENSOR_RIGHT) > WALL_THRESHOLD;
  }

  static int getFrontDistance() {
    return analogRead(SENSOR_FRONT);
  }

  static int getLeftDistance() {
    return analogRead(SENSOR_LEFT);
  }

  static int getRightDistance() {
    return analogRead(SENSOR_RIGHT);
  }
};

// ==================== MOTOR CONTROL ====================
class Motors {
private:
  static float lastError;
  static float integral;

public:
  static void init() {
    pinMode(MOTOR_LEFT_PWM, OUTPUT);
    pinMode(MOTOR_LEFT_DIR1, OUTPUT);
    pinMode(MOTOR_LEFT_DIR2, OUTPUT);
    pinMode(MOTOR_RIGHT_PWM, OUTPUT);
    pinMode(MOTOR_RIGHT_DIR1, OUTPUT);
    pinMode(MOTOR_RIGHT_DIR2, OUTPUT);
    
    pinMode(ENCODER_LEFT_A, INPUT_PULLUP);
    pinMode(ENCODER_LEFT_B, INPUT_PULLUP);
    pinMode(ENCODER_RIGHT_A, INPUT_PULLUP);
    pinMode(ENCODER_RIGHT_B, INPUT_PULLUP);
    
    attachInterrupt(digitalPinToInterrupt(ENCODER_LEFT_A), leftEncoderISR, RISING);
    attachInterrupt(digitalPinToInterrupt(ENCODER_RIGHT_A), rightEncoderISR, RISING);
  }

  static void setLeftMotor(int speed) {
    if (speed > 0) {
      digitalWrite(MOTOR_LEFT_DIR1, HIGH);
      digitalWrite(MOTOR_LEFT_DIR2, LOW);
      analogWrite(MOTOR_LEFT_PWM, constrain(speed, 0, MAX_SPEED));
    } else {
      digitalWrite(MOTOR_LEFT_DIR1, LOW);
      digitalWrite(MOTOR_LEFT_DIR2, HIGH);
      analogWrite(MOTOR_LEFT_PWM, constrain(-speed, 0, MAX_SPEED));
    }
  }

  static void setRightMotor(int speed) {
    if (speed > 0) {
      digitalWrite(MOTOR_RIGHT_DIR1, HIGH);
      digitalWrite(MOTOR_RIGHT_DIR2, LOW);
      analogWrite(MOTOR_RIGHT_PWM, constrain(speed, 0, MAX_SPEED));
    } else {
      digitalWrite(MOTOR_RIGHT_DIR1, LOW);
      digitalWrite(MOTOR_RIGHT_DIR2, HIGH);
      analogWrite(MOTOR_RIGHT_PWM, constrain(-speed, 0, MAX_SPEED));
    }
  }

  static void stop() {
    setLeftMotor(0);
    setRightMotor(0);
  }

  static void moveForwardOneCell() {
    leftEncoderCount = 0;
    rightEncoderCount = 0;
    
    while (leftEncoderCount < ENCODER_COUNTS_PER_CELL || 
           rightEncoderCount < ENCODER_COUNTS_PER_CELL) {
      
      // Wall following for straight movement
      int leftWall = Sensors::getLeftDistance();
      int rightWall = Sensors::getRightDistance();
      
      float error = 0;
      if (Sensors::hasWallLeft() && Sensors::hasWallRight()) {
        error = rightWall - leftWall;
      } else if (Sensors::hasWallLeft()) {
        error = leftWall - 300;  // Target distance from left wall
      } else if (Sensors::hasWallRight()) {
        error = 300 - rightWall;  // Target distance from right wall
      }
      
      integral += error;
      float derivative = error - lastError;
      float correction = KP * error + KI * integral + KD * derivative;
      lastError = error;
      
      int leftSpeed = BASE_SPEED - correction;
      int rightSpeed = BASE_SPEED + correction;
      
      setLeftMotor(constrain(leftSpeed, 0, MAX_SPEED));
      setRightMotor(constrain(rightSpeed, 0, MAX_SPEED));
      
      delay(10);
    }
    
    stop();
    delay(100);
    integral = 0;
    lastError = 0;
  }

  static void turnLeft() {
    leftEncoderCount = 0;
    rightEncoderCount = 0;
    long turnCounts = ENCODER_COUNTS_PER_CELL / 4;
    
    while (leftEncoderCount < turnCounts) {
      setLeftMotor(-TURN_SPEED);
      setRightMotor(TURN_SPEED);
      delay(10);
    }
    
    stop();
    delay(100);
  }

  static void turnRight() {
    leftEncoderCount = 0;
    rightEncoderCount = 0;
    long turnCounts = ENCODER_COUNTS_PER_CELL / 4;
    
    while (leftEncoderCount < turnCounts) {
      setLeftMotor(TURN_SPEED);
      setRightMotor(-TURN_SPEED);
      delay(10);
    }
    
    stop();
    delay(100);
  }

  static void turnAround() {
    turnRight();
    delay(50);
    turnRight();
  }
};

float Motors::lastError = 0;
float Motors::integral = 0;

// ==================== MAZE MANAGEMENT ====================
class Maze {
public:
  static void init() {
    // Initialize maze with boundary walls
    memset(walls, 0, sizeof(walls));
    memset(visited, false, sizeof(visited));
    
    // Add boundary walls
    for (int i = 0; i < MAZE_SIZE; i++) {
      walls[i][0] |= 8;  // West wall
      walls[i][MAZE_SIZE-1] |= 2;  // East wall
      walls[0][i] |= 4;  // South wall
      walls[MAZE_SIZE-1][i] |= 1;  // North wall
    }
  }

  static void updateWalls(int x, int y, Direction dir) {
    bool front = Sensors::hasWallFront();
    bool left = Sensors::hasWallLeft();
    bool right = Sensors::hasWallRight();
    
    // Convert sensor readings to absolute directions
    if (front) addWall(x, y, dir);
    if (left) addWall(x, y, (Direction)((dir + 3) % 4));
    if (right) addWall(x, y, (Direction)((dir + 1) % 4));
  }

  static void addWall(int x, int y, Direction dir) {
    walls[x][y] |= (1 << dir);
    
    // Add corresponding wall to adjacent cell
    int nx = x, ny = y;
    getNextCell(x, y, dir, nx, ny);
    if (isValid(nx, ny)) {
      walls[nx][ny] |= (1 << ((dir + 2) % 4));
    }
  }

  static bool hasWall(int x, int y, Direction dir) {
    return (walls[x][y] & (1 << dir)) != 0;
  }

  static bool isValid(int x, int y) {
    return x >= 0 && x < MAZE_SIZE && y >= 0 && y < MAZE_SIZE;
  }

  static void getNextCell(int x, int y, Direction dir, int &nx, int &ny) {
    nx = x;
    ny = y;
    switch(dir) {
      case NORTH: ny++; break;
      case EAST: nx++; break;
      case SOUTH: ny--; break;
      case WEST: nx--; break;
    }
  }

  static bool isGoal(int x, int y) {
    for (int i = 0; i < numGoals; i++) {
      if (x == goalX[i] && y == goalY[i]) return true;
    }
    return false;
  }
};

// ==================== FLOOD FILL ALGORITHM ====================
class FloodFill {
public:
  static void calculate() {
    // Initialize all cells to max value
    for (int i = 0; i < MAZE_SIZE; i++) {
      for (int j = 0; j < MAZE_SIZE; j++) {
        floodFillValues[i][j] = 255;
      }
    }
    
    // Set goal cells to 0
    for (int i = 0; i < numGoals; i++) {
      floodFillValues[goalX[i]][goalY[i]] = 0;
    }
    
    // Queue for BFS
    int queueX[MAZE_SIZE * MAZE_SIZE];
    int queueY[MAZE_SIZE * MAZE_SIZE];
    int front = 0, rear = 0;
    
    // Add goal cells to queue
    for (int i = 0; i < numGoals; i++) {
      queueX[rear] = goalX[i];
      queueY[rear] = goalY[i];
      rear++;
    }
    
    // BFS flood fill
    while (front < rear) {
      int x = queueX[front];
      int y = queueY[front];
      front++;
      
      int currentVal = floodFillValues[x][y];
      
      // Check all four directions
      for (int dir = 0; dir < 4; dir++) {
        if (!Maze::hasWall(x, y, (Direction)dir)) {
          int nx, ny;
          Maze::getNextCell(x, y, (Direction)dir, nx, ny);
          
          if (Maze::isValid(nx, ny) && floodFillValues[nx][ny] > currentVal + 1) {
            floodFillValues[nx][ny] = currentVal + 1;
            queueX[rear] = nx;
            queueY[rear] = ny;
            rear++;
          }
        }
      }
    }
  }

  static Direction getBestDirection(int x, int y, Direction currentDir) {
    int minVal = 255;
    Direction bestDir = currentDir;
    
    // Check all accessible directions
    for (int dir = 0; dir < 4; dir++) {
      if (!Maze::hasWall(x, y, (Direction)dir)) {
        int nx, ny;
        Maze::getNextCell(x, y, (Direction)dir, nx, ny);
        
        if (Maze::isValid(nx, ny) && floodFillValues[nx][ny] < minVal) {
          minVal = floodFillValues[nx][ny];
          bestDir = (Direction)dir;
        }
      }
    }
    
    return bestDir;
  }
};

// ==================== NAVIGATION ====================
class Navigation {
public:
  static void turnToDirection(Direction target) {
    int diff = (target - currentDirection + 4) % 4;
    
    switch(diff) {
      case 1:  // Turn right
        Motors::turnRight();
        break;
      case 2:  // Turn around
        Motors::turnAround();
        break;
      case 3:  // Turn left
        Motors::turnLeft();
        break;
      default:  // Already facing correct direction
        break;
    }
    
    currentDirection = target;
  }

  static void moveForward() {
    Motors::moveForwardOneCell();
    
    // Update position
    switch(currentDirection) {
      case NORTH: currentY++; break;
      case EAST: currentX++; break;
      case SOUTH: currentY--; break;
      case WEST: currentX--; break;
    }
  }

  static void exploreMaze() {
    while (!Maze::isGoal(currentX, currentY)) {
      // Update walls based on current sensors
      Maze::updateWalls(currentX, currentY, currentDirection);
      visited[currentX][currentY] = true;
      
      // Recalculate flood fill
      FloodFill::calculate();
      
      // Get best direction
      Direction bestDir = FloodFill::getBestDirection(currentX, currentY, currentDirection);
      
      // Turn and move
      turnToDirection(bestDir);
      moveForward();
      
      delay(100);
    }
    
    // Reached goal
    Motors::stop();
  }

  static void speedRun() {
    // After exploration, run optimally to goal
    currentX = 0;
    currentY = 0;
    currentDirection = NORTH;
    
    while (!Maze::isGoal(currentX, currentY)) {
      Direction bestDir = FloodFill::getBestDirection(currentX, currentY, currentDirection);
      turnToDirection(bestDir);
      moveForward();
    }
    
    Motors::stop();
  }
};

// ==================== SETUP AND MAIN LOOP ====================
void setup() {
  Serial.begin(115200);
  Serial.println("Micromouse Initializing...");
  
  Motors::init();
  Sensors::init();
  Maze::init();
  
  Serial.println("Ready! Press button to start...");
  
  // Wait for start button (connect a button to pin 7 to ground)
  pinMode(7, INPUT_PULLUP);
  while(digitalRead(7) == HIGH) {
    delay(100);
  }
  
  delay(2000);  // Give time to place mouse
  
  Serial.println("Starting exploration...");
  
  // Exploration run
  Navigation::exploreMaze();
  
  delay(3000);
  
  Serial.println("Speed run!");
  
  // Speed run back to start
  currentX = goalX[0];
  currentY = goalY[0];
  FloodFill::calculate();
  
  // Return to start
  while (currentX != 0 || currentY != 0) {
    Direction bestDir = FloodFill::getBestDirection(currentX, currentY, currentDirection);
    Navigation::turnToDirection(bestDir);
    Navigation::moveForward();
  }
  
  delay(2000);
  
  // Final speed run to goal
  Navigation::speedRun();
  
  Serial.println("Finished!");
}

void loop() {
  // Main loop does nothing - all action in setup
  delay(1000);
}