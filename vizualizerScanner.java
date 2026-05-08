import processing.serial.*;
import peasy.*;

PeasyCam cam;
Serial myPort;

final int NUM_PIXELS = 64;
final int GRID = 8;

// More history = more complete scan visible
final int HISTORY = 600;

int[][] distanceHistory = new int[HISTORY][NUM_PIXELS];

// baseAngle, targetTilt, pitch, roll, ax, ay, az
float[][] frameData = new float[HISTORY][7];

int currentFrame = 0;
int frameCountReceived = 0;

boolean dataReceived = false;

float baseAngle, targetTilt, realPitch, realRoll, ax, ay, az;

// VL53L5CX approximate FoV
final float FOV_X = 45.0;
final float FOV_Y = 45.0;

// Distance limits in mm
final int MIN_DISTANCE = 40;
final int MAX_DISTANCE = 3500;

// Visual options
boolean showBeams = false;
boolean showFloor = true;
boolean showAxes = true;

void setup() {
  size(1400, 900, P3D);

  cam = new PeasyCam(this, 2200);
  cam.setMinimumDistance(100);
  cam.setMaximumDistance(10000);

  printArray(Serial.list());

  try {
    // Change index if needed
    myPort = new Serial(this, Serial.list()[2], 115200);
    myPort.bufferUntil('\n');
  } catch (Exception e) {
    println("Serial error - check port index");
  }

  textSize(14);
}

void draw() {
  background(5, 10, 20);

  if (showFloor) drawFloor();
  if (showAxes) drawAxes();

  if (dataReceived) {
    drawPointCloud();
  }

  drawHUD();
}

// ================================================================
// POINT CLOUD
// Coordinate system:
// X = left/right
// Y = vertical
// Z = depth
//
// Base rotation rotates around Y axis.
// Pitch rotates around X axis.
// Roll rotates around Z axis.
// ================================================================
void drawPointCloud() {
  int framesToDraw = min(frameCountReceived, HISTORY);

  for (int age = framesToDraw - 1; age >= 0; age--) {
    int f = (currentFrame - age + HISTORY) % HISTORY;

    float fBase  = frameData[f][0];
    float fPitch = frameData[f][2];
    float fRoll  = frameData[f][3];

    float baseRad  = radians(fBase - 90.0); // center 90° as forward
    float pitchRad = radians(fPitch);
    float rollRad  = radians(fRoll);

    float alpha = map(age, framesToDraw - 1, 0, 30, 255);

    for (int i = 0; i < NUM_PIXELS; i++) {
      float d = distanceHistory[f][i];

      if (d < MIN_DISTANCE || d > MAX_DISTANCE) continue;

      int row = i / GRID;
      int col = i % GRID;

      // Convert pixel location to local angular direction
      float hAngle = map(col, 0, GRID - 1, -FOV_X / 2.0, FOV_X / 2.0);
      float vAngle = map(row, 0, GRID - 1,  FOV_Y / 2.0, -FOV_Y / 2.0);

      float hRad = radians(hAngle);
      float vRad = radians(vAngle);

      // Local sensor coordinates
      float localX = d * tan(hRad);
      float localY = d * tan(vRad);
      float localZ = d;

      PVector p = new PVector(localX, localY, localZ);

      // Apply sensor orientation
      p = rotateX(p, pitchRad);
      p = rotateZ(p, rollRad);

      // Apply base rotation around vertical axis
      p = rotateY(p, baseRad);

      if (showBeams) {
        stroke(100, 120, 255, alpha * 0.18);
        strokeWeight(1);
        line(0, 0, 0, p.x, p.y, p.z);
      }

      colorMode(HSB, 255);
      stroke(map(d, MIN_DISTANCE, MAX_DISTANCE, 180, 0), 220, 255, alpha);
      strokeWeight(map(d, MIN_DISTANCE, MAX_DISTANCE, 7, 2));
      point(p.x, p.y, p.z);
      colorMode(RGB, 255);
    }
  }
}

// ================================================================
// ROTATION HELPERS
// ================================================================
PVector rotateX(PVector v, float a) {
  float y = v.y * cos(a) - v.z * sin(a);
  float z = v.y * sin(a) + v.z * cos(a);
  return new PVector(v.x, y, z);
}

PVector rotateY(PVector v, float a) {
  float x =  v.x * cos(a) + v.z * sin(a);
  float z = -v.x * sin(a) + v.z * cos(a);
  return new PVector(x, v.y, z);
}

PVector rotateZ(PVector v, float a) {
  float x = v.x * cos(a) - v.y * sin(a);
  float y = v.x * sin(a) + v.y * cos(a);
  return new PVector(x, y, v.z);
}

// ================================================================
// SERIAL PARSING
// Expected:
// SCAN,baseAngle,targetTilt,realPitch,realRoll,ax,ay,az,d0..d63
//
// After removing "SCAN,", there should be:
// 7 values + 64 distances = 71 fields
// ================================================================
void serialEvent(Serial p) {
  String inString = p.readStringUntil('\n');
  if (inString == null) return;

  inString = trim(inString);

  if (!inString.startsWith("SCAN,")) {
    println("[ESP32] " + inString);
    return;
  }

  String[] tok = split(inString.substring(5), ',');

  if (tok.length != 71) {
    println("Bad packet, got " + tok.length + " fields");
    println(inString);
    return;
  }

  try {
    currentFrame = (currentFrame + 1) % HISTORY;
    frameCountReceived++;

    baseAngle  = float(tok[0]);
    targetTilt = float(tok[1]);
    realPitch  = float(tok[2]);
    realRoll   = float(tok[3]);
    ax         = float(tok[4]);
    ay         = float(tok[5]);
    az         = float(tok[6]);

    frameData[currentFrame][0] = baseAngle;
    frameData[currentFrame][1] = targetTilt;
    frameData[currentFrame][2] = realPitch;
    frameData[currentFrame][3] = realRoll;
    frameData[currentFrame][4] = ax;
    frameData[currentFrame][5] = ay;
    frameData[currentFrame][6] = az;

    for (int i = 0; i < NUM_PIXELS; i++) {
      distanceHistory[currentFrame][i] = int(float(tok[7 + i]));
    }

    dataReceived = true;

  } catch (Exception e) {
    println("Parse error:");
    println(inString);
  }
}

// ================================================================
// HUD
// ================================================================
void drawHUD() {
  cam.beginHUD();

  fill(255);
  textAlign(LEFT);
  textSize(14);

  text("8x8 VL53L5CX 3D Scanner", 20, 30);

  if (!dataReceived) {
    text("Waiting for SCAN packets...", 20, 60);
    cam.endHUD();
    return;
  }

  text("Frames:       " + frameCountReceived, 20, 65);
  text("Base angle:   " + nf(baseAngle, 1, 1) + "°", 20, 90);
  text("Target tilt:  " + nf(targetTilt, 1, 1) + "°", 20, 110);
  text("Real pitch:   " + nf(realPitch, 1, 2) + "°", 20, 130);
  text("Real roll:    " + nf(realRoll, 1, 2) + "°", 20, 150);

  text("Accel X:      " + nf(ax, 1, 2), 20, 180);
  text("Accel Y:      " + nf(ay, 1, 2), 20, 200);
  text("Accel Z:      " + nf(az, 1, 2), 20, 220);

  text("Keys:", 20, 260);
  text("B - toggle beams", 20, 280);
  text("F - toggle floor", 20, 300);
  text("A - toggle axes", 20, 320);
  text("C - clear scan", 20, 340);

  drawMiniGrid(width - 380, 35);

  cam.endHUD();
}

void drawMiniGrid(int startX, int startY) {
  int cell = 42;

  fill(230);
  textAlign(LEFT);
  textSize(14);
  text("Live 8x8 frame", startX, startY - 15);

  textAlign(CENTER, CENTER);

  for (int i = 0; i < NUM_PIXELS; i++) {
    int row = i / GRID;
    int col = i % GRID;
    int d = distanceHistory[currentFrame][i];

    if (d < MIN_DISTANCE || d > MAX_DISTANCE) {
      fill(30);
    } else {
      float b = map(d, MIN_DISTANCE, MAX_DISTANCE, 255, 40);
      fill(0, constrain(b, 40, 255), constrain(b, 40, 255));
    }

    stroke(80);
    rect(startX + col * cell, startY + row * cell, cell, cell);

    fill(255);
    textSize(9);

    if (d < MIN_DISTANCE || d > MAX_DISTANCE) {
      text("---", startX + col * cell + cell / 2, startY + row * cell + cell / 2);
    } else {
      text(str(d), startX + col * cell + cell / 2, startY + row * cell + cell / 2);
    }
  }

  textAlign(LEFT);
  textSize(14);
}

// ================================================================
// SCENE
// ================================================================
void drawFloor() {
  stroke(30, 50, 70);
  strokeWeight(1);

  // Floor is XZ plane at Y = 0
  for (int i = -20; i <= 20; i++) {
    line(i * 150, 0, -3000, i * 150, 0, 3000);
    line(-3000, 0, i * 150, 3000, 0, i * 150);
  }
}

void drawAxes() {
  strokeWeight(4);

  stroke(255, 50, 50);
  line(0, 0, 0, 400, 0, 0); // X red

  stroke(50, 255, 50);
  line(0, 0, 0, 0, 400, 0); // Y green, vertical

  stroke(50, 50, 255);
  line(0, 0, 0, 0, 0, 400); // Z blue
}

// ================================================================
// KEYBOARD CONTROLS
// ================================================================
void keyPressed() {
  if (key == 'b' || key == 'B') {
    showBeams = !showBeams;
  }

  if (key == 'f' || key == 'F') {
    showFloor = !showFloor;
  }

  if (key == 'a' || key == 'A') {
    showAxes = !showAxes;
  }

  if (key == 'c' || key == 'C') {
    clearScan();
  }
}

void clearScan() {
  for (int f = 0; f < HISTORY; f++) {
    for (int i = 0; i < NUM_PIXELS; i++) {
      distanceHistory[f][i] = 0;
    }
  }

  frameCountReceived = 0;
  currentFrame = 0;

  println("Scan cleared");
}

// Add interpolation for smoother transitions
PVector interpolate(PVector start, PVector end, float factor) {
  return PVector.lerp(start, end, factor);
}