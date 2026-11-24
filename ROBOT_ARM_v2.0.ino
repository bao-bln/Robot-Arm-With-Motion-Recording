
#include <Servo.h>

// ==================================================
// 1. CONFIGURATION
// ==================================================

#define N_SERVO 4
#define NMAX 140

const uint8_t joystickPin[N_SERVO] = {
  A0, A1, A2, A3
};

const uint8_t servoPin[N_SERVO] = {
  3, 5, 6, 9
};

const int CENTER = 512;
const int ZONE = 10;

const float MAX_SPEED = 180;  // Degree/second

const uint16_t SAMPLE_TIME = 10;    // ms
const uint16_t MAX_INTERVAL = 500;  // ms
const uint8_t THRESHOLD = 2;        // Degree

// ==================================================
// 2. DATA STRUCTURE
// ==================================================

struct Keyframe {
  uint16_t dt;       // Time since previous keyframe, unit: 10 ms
  uint8_t angle[4];  // Four servo angles
};

Keyframe motion[NMAX];

Servo servos[N_SERVO];

float servoDegree[N_SERVO] = {
  90, 90, 90, 90
};

uint8_t previousAngle[N_SERVO];

uint8_t frameCount = 0;

// ==================================================
// 3. SYSTEM STATES
// ==================================================

bool manualEnabled = false;
bool recording = false;
bool playing = false;

unsigned long lastUpdateTime = 0;
unsigned long lastKeyTime = 0;
unsigned long playStartTime = 0;

// ==================================================
// 4. JOYSTICK CONTROL
// ==================================================

float joystickSpeed(int value) {

  int offset = value - CENTER;

  if (abs(offset) < ZONE) {
    return 0;
  }

  float speed = float(offset) / (512 - ZONE);

  if (speed < -1) return -1;
  if (speed > 1) return 1;

  return speed;
}


float updateDegree(float angle, int input, float dt) {

  float speed = joystickSpeed(input) * MAX_SPEED;

  angle += speed * dt;

  if (angle < 10) return 10;
  if (angle > 170) return 170;

  return angle;
}


// ==================================================
// 5. READ JOYSTICKS AND CONTROL SERVOS
// ==================================================

void manualControl(float dt) {

  for (uint8_t i = 0; i < N_SERVO; i++) {

    int input = analogRead(joystickPin[i]);

    servoDegree[i] = updateDegree(
      servoDegree[i],
      input,
      dt
    );

    servos[i].write(round(servoDegree[i]));
  }
}


// ==================================================
// 6. KEYFRAME RECORDING
// ==================================================

void saveKeyframe(unsigned long now) {

  if (frameCount >= NMAX) {

    recording = false;

    Serial.println("MEMORY FULL - RECORD STOPPED");

    return;
  }

  uint16_t dt = 0;

  if (frameCount > 0) {
    dt = (now - lastKeyTime) / 10;
  }

  motion[frameCount].dt = dt;

  for (uint8_t i = 0; i < N_SERVO; i++) {

    uint8_t angle = constrain(
      round(servoDegree[i]),
      10,
      170
    );

    motion[frameCount].angle[i] = angle;

    previousAngle[i] = angle;
  }

  frameCount++;

  lastKeyTime = now;
}


void startRecord() {

  if (!manualEnabled || playing || recording) {
    Serial.println("CANNOT START RECORD");
    return;
  }

  frameCount = 0;

  unsigned long now = millis();

  lastKeyTime = now;

  recording = true;

  saveKeyframe(now);

  Serial.println("RECORDING STARTED");
}


void recordProcess(unsigned long now) {

  bool changed = false;

  for (uint8_t i = 0; i < N_SERVO; i++) {

    uint8_t angle = round(servoDegree[i]);

    int difference = abs(
      (int)angle - (int)previousAngle[i]
    );

    if (difference >= THRESHOLD) {
      changed = true;
    }
  }

  bool timeout = now - lastKeyTime >= MAX_INTERVAL;

  if (changed || timeout) {
    saveKeyframe(now);
  }
}


void stopRecord() {

  if (!recording) {
    Serial.println("NOT RECORDING");
    return;
  }

  recording = false;

  Serial.print("RECORDING FINISHED: ");
  Serial.print(frameCount);
  Serial.println(" KEYFRAMES");
}


// ==================================================
// 7. PLAYBACK
// ==================================================

void startPlayback() {

  if (recording) {
    Serial.println("STOP RECORD FIRST (x)");
    return;
  }

  if (frameCount < 2) {
    Serial.println("NOT ENOUGH KEYFRAMES");
    return;
  }

  manualEnabled = false;
  playing = true;

  playStartTime = millis();

  for (uint8_t i = 0; i < N_SERVO; i++) {

    servoDegree[i] = motion[0].angle[i];

    servos[i].write(motion[0].angle[i]);
  }

  Serial.println("PLAYBACK STARTED");
}


void playbackProcess() {

  unsigned long elapsed = millis() - playStartTime;

  uint32_t intervalStart = 0;
  uint32_t intervalEnd = 0;

  uint8_t index = 1;

  // Find the current interval

  while (index < frameCount) {

    intervalEnd = intervalStart +
                  (uint32_t)motion[index].dt * 10;

    if (elapsed <= intervalEnd) {
      break;
    }

    intervalStart = intervalEnd;

    index++;
  }

  // Playback finished

  if (index >= frameCount) {

    for (uint8_t i = 0; i < N_SERVO; i++) {

      servoDegree[i] = motion[frameCount - 1].angle[i];

      servos[i].write(
        motion[frameCount - 1].angle[i]
      );
    }

    playing = false;

    Serial.println("PLAYBACK FINISHED");

    return;
  }

  // Calculate interpolation coefficient

  uint32_t duration = intervalEnd - intervalStart;

  float alpha = 0;

  if (duration > 0) {

    alpha = float(elapsed - intervalStart) / duration;
  }

  // Interpolate all four servos

  for (uint8_t i = 0; i < N_SERVO; i++) {

    float startAngle = motion[index - 1].angle[i];

    float endAngle = motion[index].angle[i];

    float result = startAngle +
                   alpha * (endAngle - startAngle);

    servoDegree[i] = result;

    servos[i].write(round(result));
  }
}


// ==================================================
// 8. SERIAL COMMANDS
// ==================================================

void processCommand(char cmd) {

  switch (cmd) {

    case 's':

      if (!playing) {

        manualEnabled = true;

        lastUpdateTime = millis();

        Serial.println("MANUAL CONTROL ON");
      }

      break;


    case 'p':

      manualEnabled = false;

      Serial.println("MANUAL CONTROL OFF");

      break;


    case 'r':

      startRecord();

      break;


    case 'x':

      stopRecord();

      break;


    case 'b':

      if (!playing) {
        startPlayback();
      }

      break;
  }
}


// ==================================================
// 9. SETUP
// ==================================================

void setup() {

  Serial.begin(9600);

  for (uint8_t i = 0; i < N_SERVO; i++) {

    servos[i].attach(servoPin[i]);

    servos[i].write(90);
  }

  lastUpdateTime = millis();

  Serial.println("ROBOT READY");
}


// ==================================================
// 10. MAIN LOOP
// ==================================================

void loop() {

  // Read serial commands

  while (Serial.available()) {

    char cmd = Serial.read();

    processCommand(cmd);
  }

  unsigned long now = millis();

  // Manual control + recording

  if (now - lastUpdateTime >= SAMPLE_TIME) {

    float dt = (now - lastUpdateTime) / 1000.0;

    lastUpdateTime = now;

    if (manualEnabled) {
      manualControl(dt);
    }

    if (recording) {
      recordProcess(now);
    }
  }

  // Playback

  if (playing) {
    playbackProcess();
  }
}
