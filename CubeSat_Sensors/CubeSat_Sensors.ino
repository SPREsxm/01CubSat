//=============================================================================
//  1U CubeSat — 四传感器数据采集 (10 Hz)
//  MPU6050    (加速度+陀螺仪)     I2C 0x68
//  BMP280     (气压+温度)         I2C 0x76
//  HW-246     (QMC5883L 磁力计)   I2C 0x0D
//  INA219     (电压+电流+功率)    I2C 0x40
//  全部挂在同一 I2C 总线上
//=============================================================================

#include <Wire.h>
#include <Adafruit_BMP280.h>
#include <Adafruit_INA219.h>

// ── I2C 引脚 (可修改) ──────────────────────────────────────────────
#define I2C_SDA       14
#define I2C_SCL       15
#define I2C_CLOCK     400000   // 400 kHz 快速模式

// ── 传感器 I2C 地址 ────────────────────────────────────────────────
#define MPU6050_ADDR  0x68
#define BMP280_ADDR   0x76
#define QMC5883L_ADDR 0x0D
#define INA219_ADDR   0x40

// ── 采样频率 ───────────────────────────────────────────────────────
#define SAMPLE_INTERVAL_MS  100   // 10 Hz = 100 ms

// ── MPU6050 寄存器 ─────────────────────────────────────────────────
#define MPU_PWR_MGMT_1   0x6B
#define MPU_ACCEL_CONFIG 0x1C
#define MPU_GYRO_CONFIG  0x1B
#define MPU_ACCEL_XOUT_H 0x3B
#define MPU_GYRO_XOUT_H  0x43

// ── QMC5883L 寄存器 ────────────────────────────────────────────────
#define QMC_DATA_X_LSB   0x00
#define QMC_STATUS       0x06
#define QMC_CTRL1        0x09
#define QMC_CTRL2        0x0A

// ── 全局对象 ───────────────────────────────────────────────────────
Adafruit_BMP280 bmp;
Adafruit_INA219 ina;
unsigned long lastSample = 0;
uint32_t    packetSeq   = 0;       // 数据包序号

// ── 比例因子 ───────────────────────────────────────────────────────
// MPU6050: ACCEL ±2g → 16384 LSB/g,  GYRO ±250°/s → 131 LSB/(°/s)
const float ACCEL_SCALE = 16384.0f;
const float GYRO_SCALE  = 131.0f;

//=============================================================================
//  setup()
//=============================================================================
void setup() {
  Serial.begin(115200);
  delay(200);    // 等串口稳定

  Serial.println(F("\n========================================"));
  Serial.println(F("  1U CubeSat — Sensor Data Acquisition"));
  Serial.println(F("  MPU6050 | BMP280 | QMC5883L | INA219 @ 10 Hz"));
  Serial.println(F("========================================"));

  // ── 1. 初始化 I2C ──
  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(I2C_CLOCK);
  Serial.println(F("[I2C] Initialized: SDA=14, SCL=15 @ 400kHz"));

  // ── 2. I2C 总线扫描 ──
  scanI2CBus();

  // ── 3. 初始化 MPU6050 ──
  if (mpu6050Init()) {
    Serial.println(F("[MPU6050] OK  (0x68)"));
  } else {
    Serial.println(F("[MPU6050] FAIL — check wiring"));
  }

  // ── 4. 初始化 BMP280 ──
  if (bmp.begin(BMP280_ADDR)) {
    bmp.setSampling(Adafruit_BMP280::MODE_NORMAL,
                    Adafruit_BMP280::SAMPLING_X1,    // 温度过采样
                    Adafruit_BMP280::SAMPLING_X4,    // 气压过采样
                    Adafruit_BMP280::FILTER_X2,      // IIR 滤波
                    Adafruit_BMP280::STANDBY_MS_1);  // 待机 1ms
    Serial.println(F("[BMP280]  OK  (0x76)"));
  } else {
    Serial.println(F("[BMP280]  FAIL — check wiring"));
  }

  // ── 5. 初始化 QMC5883L ──
  if (qmc5883lInit()) {
    Serial.println(F("[QMC5883] OK  (0x0D)"));
  } else {
    Serial.println(F("[QMC5883] FAIL — check wiring"));
  }

  // ── 6. 初始化 INA219 ──
  if (ina.begin(&Wire)) {
    ina.setBusVoltageRange(INA219_CONFIG_BVOLTAGERANGE_16V);
    ina.setGain(INA219_CONFIG_GAIN_8_320MV);  // ±320mV → ±3.2A @ 0.1Ω
    ina.setBusADC(INA219_CONFIG_BADCRES_12BIT);
    ina.setShuntADC(INA219_CONFIG_SADCRES_12BIT_1S_532US);
    Serial.println(F("[INA219]  OK  (0x40)"));
  } else {
    Serial.println(F("[INA219]  FAIL — check wiring"));
  }

  // ── 7. 打印表头 ──
  Serial.println(F("----------------------------------------"));
  printCSVHeader();
  Serial.println(F("----------------------------------------"));

  lastSample = millis();
}

//=============================================================================
//  loop() — 10 Hz 定时采样
//=============================================================================
void loop() {
  unsigned long now = millis();

  if (now - lastSample >= SAMPLE_INTERVAL_MS) {
    lastSample = now;
    packetSeq++;

    sampleAllSensors();
  }
}

//=============================================================================
//  采样 & 打印全部传感器
//=============================================================================
void sampleAllSensors() {
  float ax, ay, az;      // 加速度 (g)
  float gx, gy, gz;      // 陀螺仪   (°/s)
  float temp;            // 温度     (°C)
  float pressure;        // 气压     (hPa)
  float mx, my, mz;      // 磁力计   (μT)
  float busV, curr, pwr; // INA219   (V, mA, mW)

  bool mpuOK  = readMPU6050(ax, ay, az, gx, gy, gz, temp);
  bool bmpOK  = readBMP280(temp, pressure);
  bool qmcOK  = readQMC5883L(mx, my, mz);
  bool inaOK  = readINA219(busV, curr, pwr);

  // 按固定格式打印 — CSV 风格，便于日志分析
  Serial.print(packetSeq);
  Serial.print(F(","));

  // 加速度
  printOrNA(mpuOK, ax, 4); Serial.print(F(","));
  printOrNA(mpuOK, ay, 4); Serial.print(F(","));
  printOrNA(mpuOK, az, 4); Serial.print(F(","));

  // 陀螺仪
  printOrNA(mpuOK, gx, 3); Serial.print(F(","));
  printOrNA(mpuOK, gy, 3); Serial.print(F(","));
  printOrNA(mpuOK, gz, 3); Serial.print(F(","));

  // MPU6050 温度
  printOrNA(mpuOK, temp, 2); Serial.print(F(","));

  // 气压 (BMP280)
  if (bmpOK) {
    Serial.print(pressure, 2);
  } else {
    Serial.print(F("NA"));
  }
  Serial.print(F(","));

  // 磁力计
  printOrNA(qmcOK, mx, 3); Serial.print(F(","));
  printOrNA(qmcOK, my, 3); Serial.print(F(","));
  printOrNA(qmcOK, mz, 3); Serial.print(F(","));

  // INA219 (电压 + 电流 + 功率)
  printOrNA(inaOK, busV, 3); Serial.print(F(","));
  printOrNA(inaOK, curr, 2); Serial.print(F(","));
  printOrNA(inaOK, pwr,  1);

  Serial.println();
}

//=============================================================================
//  MPU6050 初始化
//=============================================================================
bool mpu6050Init() {
  Wire.beginTransmission(MPU6050_ADDR);
  if (Wire.endTransmission() != 0) return false;

  // 唤醒 (退出睡眠模式)
  writeReg(MPU6050_ADDR, MPU_PWR_MGMT_1, 0x00);
  delay(10);

  // 加速度 ±2g
  writeReg(MPU6050_ADDR, MPU_ACCEL_CONFIG, 0x00);
  // 陀螺仪 ±250 °/s
  writeReg(MPU6050_ADDR, MPU_GYRO_CONFIG, 0x00);

  return true;
}

//=============================================================================
//  读取 MPU6050（加速度 + 陀螺仪 + 芯片温度）
//=============================================================================
bool readMPU6050(float &ax, float &ay, float &az,
                 float &gx, float &gy, float &gz,
                 float &tempC) {
  uint8_t buf[14];

  if (!readRegs(MPU6050_ADDR, MPU_ACCEL_XOUT_H, buf, 14)) {
    return false;
  }

  // 加速度 (大端 → int16_t → g)
  int16_t rawAx = (buf[0]  << 8) | buf[1];
  int16_t rawAy = (buf[2]  << 8) | buf[3];
  int16_t rawAz = (buf[4]  << 8) | buf[5];
  ax = rawAx / ACCEL_SCALE;
  ay = rawAy / ACCEL_SCALE;
  az = rawAz / ACCEL_SCALE;

  // 芯片温度 (寄存器 0x41-0x42, 在 accel 后 8 字节处)
  int16_t rawTemp = (buf[6]  << 8) | buf[7];
  tempC = rawTemp / 340.0f + 36.53f;

  // 陀螺仪 (大端 → int16_t → °/s)
  int16_t rawGx = (buf[8]  << 8) | buf[9];
  int16_t rawGy = (buf[10] << 8) | buf[11];
  int16_t rawGz = (buf[12] << 8) | buf[13];
  gx = rawGx / GYRO_SCALE;
  gy = rawGy / GYRO_SCALE;
  gz = rawGz / GYRO_SCALE;

  return true;
}

//=============================================================================
//  读取 BMP280（气压 + 温度）— 使用 Adafruit 库
//=============================================================================
bool readBMP280(float &tempC, float &pressure) {
  tempC     = bmp.readTemperature();
  pressure  = bmp.readPressure() / 100.0f;  // Pa → hPa

  // 检查是否读到有效值
  if (isnan(tempC) || isnan(pressure) || pressure < 1.0f) {
    return false;
  }
  return true;
}

//=============================================================================
//  QMC5883L 初始化
//=============================================================================
bool qmc5883lInit() {
  Wire.beginTransmission(QMC5883L_ADDR);
  if (Wire.endTransmission() != 0) return false;

  // 软复位
  writeReg(QMC5883L_ADDR, QMC_CTRL2, 0x80);
  delay(10);

  // Control1: OSR=512, RNG=±2G, ODR=10Hz, Continuous mode
  //  bit[7:6] OSR   = 11 (512)
  //  bit[5:4] RNG   = 00 (±2 Gauss)
  //  bit[3:2] ODR   = 00 (10 Hz)
  //  bit[1:0] Mode  = 01 (Continuous)
  writeReg(QMC5883L_ADDR, QMC_CTRL1, 0b11000001);
  delay(10);

  return true;
}

//=============================================================================
//  读取 QMC5883L（三轴磁场，单位 μT）
//=============================================================================
bool readQMC5883L(float &mx, float &my, float &mz) {
  uint8_t buf[6];

  // 先检查 DRDY 状态
  uint8_t status = 0;
  if (!readRegs(QMC5883L_ADDR, QMC_STATUS, &status, 1)) {
    return false;
  }
  // bit[0] DRDY=1 表示数据就绪; bit[2] OVL=1 表示溢出
  if (!(status & 0x01)) {
    return false;   // 数据未就绪
  }

  if (!readRegs(QMC5883L_ADDR, QMC_DATA_X_LSB, buf, 6)) {
    return false;
  }

  int16_t rawX = (int16_t)(buf[0] | (buf[1] << 8));
  int16_t rawY = (int16_t)(buf[2] | (buf[3] << 8));
  int16_t rawZ = (int16_t)(buf[4] | (buf[5] << 8));

  // ±2 Gauss 量程 → 12000 LSB/Gauss, 1 Gauss = 100 μT
  // → 120 LSB/μT
  mx = rawX / 120.0f;
  my = rawY / 120.0f;
  mz = rawZ / 120.0f;

  return true;
}

//=============================================================================
//  读取 INA219（总线电压 + 电流 + 功率）
//=============================================================================
bool readINA219(float &busV, float &current, float &power) {
  busV    = ina.getBusVoltage_V();
  current = ina.getCurrent_mA();
  power   = ina.getPower_mW();

  // 上电瞬间可能读到 0 或溢出值，做合理性检查
  if (busV < 0.01f && current < 0.01f) {
    return false;
  }
  return true;
}

//=============================================================================
//  I2C 总线扫描（调试用）
//=============================================================================
void scanI2CBus() {
  Serial.print(F("[I2C] Scanning..."));
  int count = 0;
  for (uint8_t addr = 1; addr < 127; addr++) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() == 0) {
      Serial.print(F(" 0x"));
      Serial.print(addr, HEX);
      count++;
    }
  }
  if (count == 0) {
    Serial.println(F(" No devices found!"));
  } else {
    Serial.printf("  (%d device(s))\n", count);
  }
}

//=============================================================================
//  辅助函数
//=============================================================================
void writeReg(uint8_t addr, uint8_t reg, uint8_t val) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

bool readRegs(uint8_t addr, uint8_t reg, uint8_t *buf, size_t len) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission() != 0) return false;

  Wire.requestFrom(addr, len);
  if (Wire.available() != (int)len) return false;

  for (size_t i = 0; i < len; i++) {
    buf[i] = Wire.read();
  }
  return true;
}

void printCSVHeader() {
  Serial.println(F("# seq, accelX(g), accelY(g), accelZ(g),"
                   " gyroX(dps), gyroY(dps), gyroZ(dps),"
                   " temp_mpu(C), pressure(hPa),"
                   " magX(uT), magY(uT), magZ(uT),"
                   " busV(V), current(mA), power(mW)"));
}

// 打印 float 值或 "NA"（读取失败时）
void printOrNA(bool ok, float val, int decimals) {
  if (ok) {
    Serial.print(val, decimals);
  } else {
    Serial.print(F("NA"));
  }
}
