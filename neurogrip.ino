#include <Wire.h>
#include <Servo.h>
#include <math.h>

// ---------------- HARDWARE CONFIGURATION ----------------

#define TCA9548A_ADDR  0x70
#define MPU6050_ADDR   0x68

#define NUM_SENSORS    5

// Arduino UNO servo pins
const int servoPins[NUM_SENSORS] = {
  3, 5, 6, 9, 10
};

// Servo positions: adjust according to mechanical assembly
const int SERVO_OPEN[NUM_SENSORS] = {
  0, 0, 0, 0, 0
};

const int SERVO_CLOSED[NUM_SENSORS] = {
  180, 180, 180, 180, 180
};

// ---------------- SENSOR DATA ----------------

struct IMUData
{
  float angle;
  float gyroBias;
  unsigned long lastTime;
  bool initialized;
};

IMUData imu[NUM_SENSORS];

Servo fingerServo[NUM_SENSORS];

// Calibration values
float openAngle[NUM_SENSORS];
float closedAngle[NUM_SENSORS];

bool openCalibrated = false;
bool closedCalibrated = false;

// Complementary filter coefficient
const float ALPHA = 0.98;

// MPU6050 gyroscope sensitivity
const float GYRO_SCALE = 131.0;

// ---------------- MULTIPLEXER ----------------

void selectSensor(uint8_t channel)
{
  if (channel >= NUM_SENSORS)
    return;

  Wire.beginTransmission(TCA9548A_ADDR);
  Wire.write(1 << channel);
  Wire.endTransmission();
}

// ---------------- MPU6050 INITIALIZATION ----------------

void initializeSensor(uint8_t channel)
{
  selectSensor(channel);

  // Wake up MPU6050
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(0x6B);
  Wire.write(0x00);
  Wire.endTransmission();

  delay(100);

  // Set accelerometer range to +/- 2g
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(0x1C);
  Wire.write(0x00);
  Wire.endTransmission();

  // Set gyroscope range to +/- 250 degrees/sec
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(0x1B);
  Wire.write(0x00);
  Wire.endTransmission();
}

// ---------------- READ IMU DATA ----------------

bool readIMU(uint8_t channel,
             int16_t &ax,
             int16_t &ay,
             int16_t &az,
             int16_t &gx,
             int16_t &gy,
             int16_t &gz)
{
  selectSensor(channel);

  // Start reading at accelerometer X register
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(0x3B);

  if (Wire.endTransmission(false) != 0)
    return false;

  // Read 14 bytes: accelerometer, temperature, gyroscope
  uint8_t count = Wire.requestFrom(
    (uint8_t)MPU6050_ADDR,
    (uint8_t)14,
    (uint8_t)true
  );

  if (count != 14)
    return false;

  ax = (int16_t)((Wire.read() << 8) | Wire.read());
  ay = (int16_t)((Wire.read() << 8) | Wire.read());
  az = (int16_t)((Wire.read() << 8) | Wire.read());

  // Skip temperature registers
  Wire.read();
  Wire.read();

  gx = (int16_t)((Wire.read() << 8) | Wire.read());
  gy = (int16_t)((Wire.read() << 8) | Wire.read());
  gz = (int16_t)((Wire.read() << 8) | Wire.read());

  return true;
}

// ---------------- GYROSCOPE CALIBRATION ----------------

void calibrateGyroscope(uint8_t channel)
{
  long gyroSum = 0;
  int validSamples = 0;

  int16_t ax, ay, az;
  int16_t gx, gy, gz;

  Serial.print("Calibrating gyro ");
  Serial.println(channel);

  // Keep all sensors stationary during calibration
  for (int i = 0; i < 100; i++)
  {
    if (readIMU(channel, ax, ay, az, gx, gy, gz))
    {
      gyroSum += gy;
      validSamples++;
    }

    delay(5);
  }

  if (validSamples > 0)
  {
    imu[channel].gyroBias =
      ((float)gyroSum / validSamples) / GYRO_SCALE;
  }
  else
  {
    imu[channel].gyroBias = 0;
    Serial.println("Gyro calibration failed!");
  }

  imu[channel].initialized = false;
}

// ---------------- ANGLE ESTIMATION ----------------

void updateSensorAngle(uint8_t channel)
{
  int16_t ax, ay, az;
  int16_t gx, gy, gz;

  if (!readIMU(channel, ax, ay, az, gx, gy, gz))
  {
    return;
  }

  // Accelerometer angle around Y axis
  float accelAngle =
    atan2((float)ax, (float)az) * 180.0 / PI;

  // Gyroscope angular velocity around Y axis
  float gyroRate =
    ((float)gy / GYRO_SCALE) - imu[channel].gyroBias;

  unsigned long currentTime = micros();

  if (!imu[channel].initialized)
  {
    imu[channel].angle = accelAngle;
    imu[channel].lastTime = currentTime;
    imu[channel].initialized = true;
    return;
  }

  float dt =
    (currentTime - imu[channel].lastTime) / 1000000.0;

  imu[channel].lastTime = currentTime;

  if (dt <= 0 || dt > 0.5)
    return;

  // Complementary filter
  imu[channel].angle =
    ALPHA * (imu[channel].angle + gyroRate * dt)
    + (1.0 - ALPHA) * accelAngle;
}

// ---------------- CALIBRATION ----------------

void capturePose(float result[])
{
  const int samples = 30;

  float sum[NUM_SENSORS] = {0};
  int valid[NUM_SENSORS] = {0};

  Serial.println("Capturing position... Keep fingers steady.");

  for (int s = 0; s < samples; s++)
  {
    for (int i = 0; i < NUM_SENSORS; i++)
    {
      updateSensorAngle(i);

      if (imu[i].initialized)
      {
        sum[i] += imu[i].angle;
        valid[i]++;
      }
    }

    delay(10);
  }

  for (int i = 0; i < NUM_SENSORS; i++)
  {
    if (valid[i] > 0)
    {
      result[i] = sum[i] / valid[i];
    }
    else
    {
      result[i] = imu[i].angle;
    }
  }

  Serial.println("Calibration position captured.");
}

void calibrateOpenPosition()
{
  Serial.println("Keep all fingers straight.");

  capturePose(openAngle);

  openCalibrated = true;

  Serial.println("OPEN position calibrated.");
}

void calibrateClosedPosition()
{
  Serial.println("Bend all fingers to the desired closed position.");

  capturePose(closedAngle);

  closedCalibrated = true;

  Serial.println("CLOSED position calibrated.");
}

// ---------------- SERVO CONTROL ----------------

void controlServo(uint8_t channel)
{
  if (!openCalibrated || !closedCalibrated)
    return;

  float range =
    closedAngle[channel] - openAngle[channel];

  // Avoid division by zero or unreliable calibration
  if (fabs(range) < 5.0)
    return;

  float movement =
    (imu[channel].angle - openAngle[channel]) / range;

  movement = constrain(movement, 0.0, 1.0);

  // Convert finger movement to servo position
  float servoPosition =
    SERVO_OPEN[channel]
    + movement *
    (SERVO_CLOSED[channel] - SERVO_OPEN[channel]);

  fingerServo[channel].write((int)servoPosition);
}

// ---------------- SERIAL COMMANDS ----------------

void checkSerialCommands()
{
  if (!Serial.available())
    return;

  char command = Serial.read();

  switch (command)
  {
    case 'o':
    case 'O':
      calibrateOpenPosition();
      break;

    case 'c':
    case 'C':
      calibrateClosedPosition();
      break;

    case 'r':
    case 'R':
      openCalibrated = false;
      closedCalibrated = false;

      Serial.println("Calibration reset.");
      break;

    default:
      break;
  }
}

// ---------------- SETUP ----------------

void setup()
{
  Serial.begin(9600);

  Wire.begin();
  Wire.setClock(100000);

  Serial.println("NEUROGRIP INITIALIZATION");

  // Initialize all five sensors
  for (int i = 0; i < NUM_SENSORS; i++)
  {
    initializeSensor(i);

    imu[i].angle = 0;
    imu[i].gyroBias = 0;
    imu[i].initialized = false;

    calibrateGyroscope(i);
  }

  // Attach all five servo motors
  for (int i = 0; i < NUM_SENSORS; i++)
  {
    fingerServo[i].attach(servoPins[i]);
    fingerServo[i].write(SERVO_OPEN[i]);
  }

  Serial.println("--------------------------------");
  Serial.println("NEUROGRIP READY");
  Serial.println("Send 'o' : Calibrate open position");
  Serial.println("Send 'c' : Calibrate closed position");
  Serial.println("Send 'r' : Reset calibration");
  Serial.println("--------------------------------");
}

// ---------------- MAIN LOOP ----------------

void loop()
{
  checkSerialCommands();

  for (int i = 0; i < NUM_SENSORS; i++)
  {
    updateSensorAngle(i);

    if (openCalibrated && closedCalibrated)
    {
      controlServo(i);
    }
  }

  // Display sensor readings periodically
  static unsigned long previousTime = 0;

  if (millis() - previousTime >= 250)
  {
    previousTime = millis();

    for (int i = 0; i < NUM_SENSORS; i++)
    {
      Serial.print("IMU ");
      Serial.print(i);
      Serial.print(" : ");

      Serial.print(imu[i].angle);

      Serial.println(" degrees");
    }

    Serial.println("-------------------------");
  }

  delay(5);
}

