import processing.serial.*;
import peasy.*;

PeasyCam cam;
Serial myPort;

final int NUM_PIXELS = 64;
final int GRID = 8;
final int HISTORY = 10;

int[][] distanceHistory = new int[HISTORY][NUM_PIXELS];
float[][] imuHistory = new float[HISTORY][3];

int currentFrame = 0;
boolean dataReceived = false;

// Latest IMU value
float ax, ay, az;
float pitchDeg, rollDeg;

void setup() {
  size(1200, 900, P3D);

  cam = new PeasyCam(this, 1500);
  cam.setMinimumDistance(200);
  cam.setMaximumDistance(5000);

  printArray(Serial.list());

  try {
    myPort = new Serial(this, Serial.list()[2], 115200);
    myPort.bufferUntil('\n');
  } catch (Exception e) {
    println("Serial error - check port index");
  }

  textSize(14);
}

void draw() {
  background(5, 10, 20);

  drawFloor();
  drawAxes();

  if (dataReceived) {
    drawPointCloud();
  }

  drawHUD();
}

void drawPointCloud() {

  for (int age = HISTORY - 1; age >= 0; age--) {

    int f = (currentFrame - age + HISTORY) % HISTORY;

    float ax = imuHistory[f][0];
    float ay = imuHistory[f][1];
    float az = imuHistory[f][2];

    float roll  = atan2(ay, az);
    float pitch = atan2(-ax, sqrt(ay * ay + az * az));

    float alpha = map(age, HISTORY - 1, 0, 40, 255);

    for (int i = 0; i < NUM_PIXELS; i++) {

      float d = distanceHistory[f][i];
      if (d < 40 || d > 3500) continue;

      int row = i / GRID;
      int col = i % GRID;

      float hAngle = map(col, 0, 7, -radians(22.5), radians(22.5));
      float vAngle = map(row, 0, 7, -radians(22.5), radians(22.5));

      //FIXED PROJECTION (flat surfaces look correct) correction for the fish eye effect on planar surfaces
      float sX = d * tan(hAngle);
      float sY = d * tan(vAngle);
      float sZ = d;

      PVector world = sensorToWorld(sX, sY, sZ, pitch, roll);

      // Beam
      stroke(100, 120, 255, alpha * 0.25);
      strokeWeight(1);
      line(0, 0, 0, world.x, world.y, world.z);

      // Point
      colorMode(HSB, 255);
      stroke(map(d, 40, 3500, 180, 0), 220, 255, alpha);
      strokeWeight(map(d, 40, 3500, 12, 4));
      point(world.x, world.y, world.z);
      colorMode(RGB, 255);
    }
  }
}

PVector sensorToWorld(float sX, float sY, float sZ, float pitch, float roll) {

  // Roll (X axis)
  float ry = sY * cos(roll) - sZ * sin(roll);
  float rz = sY * sin(roll) + sZ * cos(roll);

  // Pitch (Y axis)
  float wx = sX * cos(pitch) + rz * sin(pitch);
  float wz = -sX * sin(pitch) + rz * cos(pitch);
  float wy = ry;

  return new PVector(wx, wy, wz);
}

void drawFloor() {
  stroke(40, 60, 80);
  strokeWeight(1);

  for (int i = -15; i <= 15; i++) {
    line(i * 100, -1500, 0, i * 100, 1500, 0);
    line(-1500, i * 100, 0, 1500, i * 100, 0);
  }
}

void drawAxes() {
  strokeWeight(4);

  stroke(255, 50, 50); line(0, 0, 0, 200, 0, 0);
  stroke(50, 255, 50); line(0, 0, 0, 0, 200, 0);
  stroke(50, 50, 255); line(0, 0, 0, 0, 0, 200);
}

void drawHUD() {
  cam.beginHUD();

  fill(255);
  textAlign(LEFT);

  text("8x8 ToF Point Cloud", 20, 30);

  if (!dataReceived) {
    text("Waiting for data...", 20, 60);
    cam.endHUD();
    return;
  }

  text("IMU Raw:", 20, 80);
  text("AX: " + nf(ax, 1, 2), 20, 100);
  text("AY: " + nf(ay, 1, 2), 20, 120);
  text("AZ: " + nf(az, 1, 2), 20, 140);

  text("Orientation:", 20, 180);
  text("Pitch: " + nf(pitchDeg, 1, 2) + "°", 20, 200);
  text("Roll:  " + nf(rollDeg, 1, 2) + "°", 20, 220);

  drawMiniGrid(width - 380, 60);

  cam.endHUD();
}

void drawMiniGrid(int startX, int startY) {
  int cell = 40;

  fill(255);
  text("Distance Grid", startX, startY - 15);

  textAlign(CENTER, CENTER);

  for (int i = 0; i < NUM_PIXELS; i++) {
    int row = i / GRID;
    int col = i % GRID;

    int d = distanceHistory[currentFrame][i];

    float b = map(d, 40, 3500, 255, 40);
    b = constrain(b, 40, 255);

    if (d < 40 || d > 3500) fill(30);
    else fill(0, b, b);

    stroke(80);
    rect(startX + col * cell, startY + row * cell, cell, cell);

    fill(255);
    textSize(10);
    text(d, startX + col * cell + cell / 2, startY + row * cell + cell / 2);
  }

  textSize(14);
}

void serialEvent(Serial p) {

  String inString = p.readStringUntil('\n');
  if (inString == null) return;

  String[] list = split(trim(inString), ',');

  if (list.length != 67) {
    println("Bad packet: " + list.length);
    return;
  }

  try {
    currentFrame = (currentFrame + 1) % HISTORY;

    ax = float(list[0]);
    ay = float(list[1]);
    az = float(list[2]);

    rollDeg  = degrees(atan2(ay, az));
    pitchDeg = degrees(atan2(-ax, sqrt(ay * ay + az * az)));

    imuHistory[currentFrame][0] = ax;
    imuHistory[currentFrame][1] = ay;
    imuHistory[currentFrame][2] = az;

    for (int i = 0; i < NUM_PIXELS; i++) {
      distanceHistory[currentFrame][i] = int(list[i + 3]);
    }

    dataReceived = true;

  } catch (Exception e) {
    println("Parse error");
  }
}