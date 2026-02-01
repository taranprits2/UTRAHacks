// --- PIN MAPPING ---
const int ENA = 2; const int IN1 = 4; const int IN2 = 5;
const int ENB = 3; const int IN3 = 6; const int IN4 = 7;
const int S2 = 10; const int S3 = 11; const int colorOut = 8;
const int trigPin = 12;
const int echoPin = 13;

// --- SETTINGS ---
int driveSpeed = 80;
int searchSpeed = 100;
int initialSweepTime = 250;    // Start with ~15 degrees (ADJUST)
int maxSweepTime = 6000;       // Max ~100 degrees (ADJUST)
int sweepIncrement = 250;      // Increase angle by ~10 degrees each failure
int turn90Time = 1500;         // Time (ms) to turn 90 degrees
int passTime = 3000;           // Time (ms) to drive past the object
int backUpTime = 500;          // Small backward movement before turning
int overrotatePercent = 100;   // Overrotation when path is found
int backupThreshold = 2;       // Number of failed searches before backing up
int resetThreshold = 10;

// --- AVOIDANCE SETTINGS (add these to your settings section) ---
int avoidBackupTime = 250;          // Time to backup when detecting obstacle
int avoidTurnTime = 2500;           // Time for 90-degree turn during avoidance
int avoidForwardTime1 = 2500;       // Time to move forward after first turn
int avoidForwardTime2 = 5000;       // Time to move forward after second turn
int avoidForwardSpeed = 80;         // Speed during avoidance maneuvers
int avoidBackupSpeed = 80;          // Speed for backing up
int avoidTurnSpeed = 100;            // Speed for turning during avoidance
int avoidSearchTimeout = 10000;      // Time to search for path after avoidance

// --- MOTOR CALIBRATION ---
float leftMotorFactor = 1.0;   // Multiply speed by this for left motor (0.8-1.2)
float rightMotorFactor = 1.0;  // Multiply speed by this for right motor (0.8-1.2)
int leftMotorOffset = 0;       // Add to left motor speed (-20 to 20)
int rightMotorOffset = 0;      // Add to right motor speed (-20 to 20)

// --- SEARCH STATE VARIABLES ---
int currentSweepTime = initialSweepTime;
int searchDirection = 1; // 1 = right, -1 = left
bool searchPhase = false;
int consecutiveFailures = 0;

void setup() {
  pinMode(trigPin, OUTPUT);
  pinMode(echoPin, INPUT);
  
  pinMode(ENA, OUTPUT); pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(ENB, OUTPUT); pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  pinMode(S2, OUTPUT); pinMode(S3, OUTPUT); pinMode(colorOut, INPUT);
  
  Serial.begin(9600);
  Serial.println("Robot initialized");
}

void loop() {
  // 1. Check Distance
  long distance = getDistance();

  // 2. Obstacle Logic
  if (distance > 0 && distance <= 15) {
    Serial.println("OBSTACLE! Starting Detour...");
    resetSearchState();
    avoidObstacle();
  } 
  else {
    // 3. Normal Path Logic
    String color = getPathColor();
    if (color != "OFF-PATH") {
      resetSearchState();
      driveForward(driveSpeed);
    } else {
      if (!searchPhase) {
        // First time losing path
        searchPhase = true;
        consecutiveFailures = 0;
        currentSweepTime = initialSweepTime;
        Serial.println("Lost path - starting search");
      }
      performAdaptiveSearch();
    }
  }
}

// --- RESET SEARCH STATE ---
void resetSearchState() {
  if (searchPhase) {
    Serial.println("Resetting search state");
    searchPhase = false;
  }
  consecutiveFailures = 0;
  currentSweepTime = initialSweepTime;
  searchDirection = 1;
}

// --- ADAPTIVE SEARCH FUNCTION ---
void performAdaptiveSearch() {
  Serial.print("Searching - Failures: ");
  Serial.print(consecutiveFailures);
  Serial.print("/"); Serial.print(resetThreshold);
  Serial.print(", Angle: ");
  Serial.print(currentSweepTime);
  Serial.print("ms, Direction: ");
  Serial.println(searchDirection == 1 ? "RIGHT" : "LEFT");
  
  // Check if we need to do a 180-degree reset
  if (consecutiveFailures >= resetThreshold) {
    Serial.println("Too many failures! Performing 180-degree reset...");
    perform180DegreeReset();
    return;
  }
  
  // Try searching with current parameters
  bool found = searchWithOverturn(currentSweepTime, searchDirection);
  
  if (found) {
    // Success - reset for next time
    Serial.println("Path found!");
    resetSearchState();
  } else {
    // Failure - update parameters for next attempt
    consecutiveFailures++;
    
    // Increase angle for next search, capped at maxSweepTime (~100 degrees)
    currentSweepTime = min(initialSweepTime + (consecutiveFailures * sweepIncrement), maxSweepTime);
    
    // Alternate direction for next attempt
    searchDirection = -searchDirection;
    
    // If we've tried both directions at max angle, do a full 360 scan
    if (currentSweepTime >= maxSweepTime && consecutiveFailures % 2 == 0) {
      performFullCircleScan();
    }
  }
}

// --- 180-DEGREE RESET FUNCTION ---
void perform180DegreeReset() {
  Serial.println("Performing 180-degree course correction...");
  
  // 1. Backup first
  driveBackward(driveSpeed);
  delay(backUpTime * 2);
  stopMotors();
  
  // 2. Turn 180 degrees in place
  if (searchDirection == 1) {
    turnLeft(driveSpeed); // Turn left for 180
  } else {
    turnRight(driveSpeed); // Turn right for 180
  }
  delay(turn90Time * 2);
  stopMotors();
  
  // 3. Reset all search parameters
  resetSearchState();
  searchPhase = true; // Keep in search phase
  
  Serial.println("180-degree reset complete. Starting fresh search.");
}

// --- SEARCH WITH OVERTURN (BACKUP ONLY AFTER 2 FAILURES) ---
bool searchWithOverturn(int sweepDuration, int direction) {
  // Check if we should backup (after 2 failed searches)
  bool shouldBackup = (consecutiveFailures >= backupThreshold);
  
  if (shouldBackup) {
    Serial.println("Backing up before search (2+ failures)");
    // 1. Small backward movement before turning
    driveBackward(driveSpeed);
    delay(backUpTime);
    stopMotors();
  }
  
  // 2. Start turning
  unsigned long turnStartTime = millis();
  bool pathFound = false;
  unsigned long foundTime = 0;
  
  if (direction == 1) {
    turnRight(searchSpeed);
  } else {
    turnLeft(searchSpeed);
  }
  
  // 3. Sweep while monitoring for path
  while (millis() - turnStartTime < sweepDuration) {
    if (getPathColor() != "OFF-PATH") {
      pathFound = true;
      foundTime = millis() - turnStartTime;
      break;
    }
  }
  
  if (pathFound) {
    // 4. Apply overrotation (100% of the remaining turn time based on your setting)
    int remainingTime = sweepDuration - foundTime;
    int overrotateTime = remainingTime * overrotatePercent / 100;
    
    Serial.print("Path found! Overrotating ");
    Serial.print(overrotateTime);
    Serial.println("ms");
    
    unsigned long overrotateStart = millis();
    while (millis() - overrotateStart < overrotateTime) {
      // Continue turning - no delay needed
    }
    
    stopMotors();
    return true;
  }
  
  stopMotors();
  return false;
}

// --- FULL CIRCLE SCAN (when very lost) ---
void performFullCircleScan() {
  Serial.println("Performing full circle scan...");
  
  // Always backup before full circle scan
  driveBackward(driveSpeed);
  delay(backUpTime * 2);
  stopMotors();
  
  // Turn 360 degrees slowly while scanning
  turnRight(searchSpeed * 0.7);
  unsigned long scanStart = millis();
  unsigned long scanDuration = maxSweepTime * 4; // Time for ~360 degrees
  
  while (millis() - scanStart < scanDuration) {
    if (getPathColor() != "OFF-PATH") {
      // Found path - apply small overrotation
      stopMotors();
      
      // Small overrotation in same direction
      turnRight(searchSpeed * 0.7);
      delay(100);
      stopMotors();
      
      resetSearchState();
      return;
    }
  }
  
  stopMotors();
  
  // If still not found, reset to initial state
  resetSearchState();
  currentSweepTime = initialSweepTime;
}

// --- AVOIDANCE LOGIC ---
void avoidObstacle() {
  stopMotors();
  Serial.println("=== OBSTACLE AVOIDANCE STARTED ===");
  
  // Step 1: Backup from obstacle
  Serial.print("Backing up for ");
  Serial.print(avoidBackupTime);
  Serial.println("ms");
  driveBackward(avoidBackupSpeed);
  delay(avoidBackupTime);
  stopMotors();
  
  // Step 2: Turn Right 90 degrees to move around obstacle
  Serial.print("Turning right 90 degrees for ");
  Serial.print(avoidTurnTime);
  Serial.println("ms");
  turnRight(avoidTurnSpeed);
  delay(avoidTurnTime);
  stopMotors();
  
  // Step 3: Move forward to clear the side of obstacle
  Serial.print("Moving forward to clear side for ");
  Serial.print(avoidForwardTime1);
  Serial.println("ms");
  driveForward(avoidForwardSpeed);
  delay(avoidForwardTime1);
  stopMotors();
  
  // Step 4: Turn Left 90 degrees (now parallel to path)
  Serial.print("Turning left 90 degrees for ");
  Serial.print(avoidTurnTime);
  Serial.println("ms");
  turnLeft(avoidTurnSpeed);
  delay(avoidTurnTime);
  stopMotors();
  
  // Step 5: Move forward to pass the object
  Serial.print("Moving forward to pass object for ");
  Serial.print(avoidForwardTime2);
  Serial.println("ms");
  driveForward(avoidForwardSpeed);
  delay(avoidForwardTime2);
  stopMotors();
  
  // Step 6: Turn Left 90 degrees (heading back toward path)
  Serial.print("Turning left 90 degrees back toward path for ");
  Serial.print(avoidTurnTime);
  Serial.println("ms");
  turnLeft(avoidTurnSpeed);
  delay(avoidTurnTime);
  stopMotors();
  
  // Step 7: Backup slightly before searching
  Serial.print("Backing up slightly for ");
  Serial.print(avoidBackupTime/2);
  Serial.println("ms");
  driveBackward(avoidBackupSpeed);
  delay(avoidBackupTime/2);
  stopMotors();
  
  // Step 8: Drive forward while searching for path
  Serial.println("Searching for path...");
  driveForward(avoidForwardSpeed);
  
  unsigned long searchStart = millis();
  bool pathFound = false;
  
  while (millis() - searchStart < avoidSearchTimeout) {
    if (getPathColor() != "OFF-PATH") {
      pathFound = true;
      Serial.println("Path found!");
      break;
    }
  }
  
  stopMotors();
  
  if (!pathFound) {
    Serial.println("Path not found after avoidance!");
    // Could add recovery behavior here
  }
  
  Serial.println("=== OBSTACLE AVOIDANCE COMPLETE ===");
}

// --- DISTANCE FUNCTION ---
long getDistance() {
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);
  
  long duration = pulseIn(echoPin, HIGH, 25000); 
  long cm = duration * 0.034 / 2;
  return cm;
}

// --- COLOR SENSING ---
String getPathColor() {
  int red = getFreq(LOW, LOW);
  int green = getFreq(HIGH, HIGH);

  if (red <= 35 && green <= 35) return "OFF-PATH";
  if (green < 60 && green < red) return "GREEN";  
  if (red < 150 && red < green) return "RED";      
  if (red > 150 || green > 150) return "BLACK";    
  return "OFF-PATH";
}

int getFreq(int s2, int s3) {
  digitalWrite(S2, s2); digitalWrite(S3, s3);
  return pulseIn(colorOut, LOW);
}

// --- MOTOR CONTROL FUNCTIONS WITH CALIBRATION ---
void driveForward(int speed) {
  int leftSpeed = constrain((speed * leftMotorFactor) + leftMotorOffset, 0, 255);
  int rightSpeed = constrain((speed * rightMotorFactor) + rightMotorOffset, 0, 255);
  
  analogWrite(ENA, leftSpeed); 
  digitalWrite(IN1, LOW); 
  digitalWrite(IN2, HIGH);
  
  analogWrite(ENB, rightSpeed); 
  digitalWrite(IN3, LOW); 
  digitalWrite(IN4, HIGH);
}

void driveBackward(int speed) {
  int leftSpeed = constrain((speed * leftMotorFactor) + leftMotorOffset, 0, 255);
  int rightSpeed = constrain((speed * rightMotorFactor) + rightMotorOffset, 0, 255);
  
  analogWrite(ENA, leftSpeed); 
  digitalWrite(IN1, HIGH); 
  digitalWrite(IN2, LOW);
  
  analogWrite(ENB, rightSpeed); 
  digitalWrite(IN3, HIGH); 
  digitalWrite(IN4, LOW);
}

void turnLeft(int speed) {
  int leftSpeed = constrain((speed * leftMotorFactor) + leftMotorOffset, 0, 255);
  int rightSpeed = constrain((speed * rightMotorFactor) + rightMotorOffset, 0, 255);
  
  // Left motor backward, right motor forward
  analogWrite(ENA, leftSpeed); 
  digitalWrite(IN1, HIGH); 
  digitalWrite(IN2, LOW);
  
  analogWrite(ENB, rightSpeed); 
  digitalWrite(IN3, LOW); 
  digitalWrite(IN4, HIGH);
}

void turnRight(int speed) {
  int leftSpeed = constrain((speed * leftMotorFactor) + leftMotorOffset, 0, 255);
  int rightSpeed = constrain((speed * rightMotorFactor) + rightMotorOffset, 0, 255);
  
  // Left motor forward, right motor backward
  analogWrite(ENA, leftSpeed); 
  digitalWrite(IN1, LOW); 
  digitalWrite(IN2, HIGH);
  
  analogWrite(ENB, rightSpeed); 
  digitalWrite(IN3, HIGH); 
  digitalWrite(IN4, LOW);
}

void stopMotors() {
  analogWrite(ENA, 0); analogWrite(ENB, 0);
  digitalWrite(IN1, LOW); digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW); digitalWrite(IN4, LOW);
}