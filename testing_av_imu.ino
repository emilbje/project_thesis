#include <Wire.h>

// ---- MPU-6050 ----
const uint8_t MPU_ADDR = 0x68;
const uint8_t REG_SMPLRT_DIV   = 0x19;
const uint8_t REG_CONFIG       = 0x1A;
const uint8_t REG_GYRO_CONFIG  = 0x1B;
const uint8_t REG_ACCEL_CONFIG = 0x1C;
const uint8_t REG_INT_ENABLE   = 0x38;
const uint8_t REG_ACCEL_XOUT_H = 0x3B;
const uint8_t REG_PWR_MGMT_1   = 0x6B;
const uint8_t REG_WHO_AM_I     = 0x75;

const float ACCEL_LSB_PER_G  = 16384.0f; // ±2 g
const float GYRO_LSB_PER_DPS = 131.0f;   // ±250 dps

// gyro-bias (dps)
float gx_bias=0, gy_bias=0, gz_bias=0;

// vinkel (grader)
float roll_fused=0.0f, pitch_fused=0.0f;
bool  fused_init=false;

// nullpunkter (for "z"-kalibrering av 0°)
float roll_zero=0.0f, pitch_zero=0.0f;

// tidsstyring
unsigned long last_us=0;
unsigned long last_print_ms=0;
const unsigned long PRINT_INTERVAL_MS = 200;

// komplementært filter
const float ALPHA = 0.98f;

int16_t toI16(uint8_t hi, uint8_t lo){ return (int16_t)((hi<<8)|lo); }

bool wreg(uint8_t r, uint8_t v){
  Wire.beginTransmission(MPU_ADDR); Wire.write(r); Wire.write(v);
  return Wire.endTransmission()==0;
}
bool rburst(uint8_t reg, uint8_t* buf, uint8_t len){
  Wire.beginTransmission(MPU_ADDR); Wire.write(reg);
  if (Wire.endTransmission(false)!=0) return false;
  Wire.requestFrom((int)MPU_ADDR, (int)len);
  for(uint8_t i=0;i<len;i++){ if(!Wire.available()) return false; buf[i]=Wire.read(); }
  return true;
}

void calibrateGyro(unsigned long ms=3000){
  Serial.println("Kalibrerer gyro (hold i ro)...");
  unsigned long endt = millis()+ms;
  long n=0; double sx=0, sy=0, sz=0;
  uint8_t b[14];
  while(millis()<endt){
    if(rburst(REG_ACCEL_XOUT_H,b,14)){
      sx += (toI16(b[8],b[9])  / GYRO_LSB_PER_DPS);
      sy += (toI16(b[10],b[11])/ GYRO_LSB_PER_DPS);
      sz += (toI16(b[12],b[13])/ GYRO_LSB_PER_DPS);
      n++;
    }
    delay(5);
  }
  if(n>0){ gx_bias=sx/n; gy_bias=sy/n; gz_bias=sz/n; }
  Serial.print("Gyro-bias dps  X: ");Serial.print(gx_bias,3);
  Serial.print("  Y: ");Serial.print(gy_bias,3);
  Serial.print("  Z: ");Serial.println(gz_bias,3);
  Serial.println("OK.");
}

void setup(){
  Serial.begin(115200);
  Wire.begin(); delay(100);

  // sjekk WHO_AM_I
  Wire.beginTransmission(MPU_ADDR); Wire.write(REG_WHO_AM_I);
  if(Wire.endTransmission(false)!=0 || Wire.requestFrom((int)MPU_ADDR,1)!=1){
    Serial.println("I2C-feil (WHO_AM_I)."); while(1){}
  }
  uint8_t who = Wire.read();
  if(who!=0x68 && who!=0x69){ Serial.println("Feil WHO_AM_I."); while(1){} }

  // init
  bool ok=true;
  ok&=wreg(REG_PWR_MGMT_1,0x00); delay(50);
  ok&=wreg(REG_SMPLRT_DIV,9);       // 100 Hz
  ok&=wreg(REG_CONFIG,0x03);        // DLPF ~44 Hz
  ok&=wreg(REG_GYRO_CONFIG,0x00);   // ±250 dps
  ok&=wreg(REG_ACCEL_CONFIG,0x00);  // ±2 g
  ok&=wreg(REG_INT_ENABLE,0x00);
  if(!ok){ Serial.println("Init-feil."); while(1){} }

  calibrateGyro(3000);
  last_us = micros();
  last_print_ms = millis();

  Serial.println("Klar. Trykk 'z' i Serial Monitor for å sette 0° ved nåværende posisjon.");
}

void loop(){
  // tast for å nullstille
  if(Serial.available()){
    char c = Serial.read();
    if(c=='z' || c=='Z'){
      roll_zero  = roll_fused;
      pitch_zero = pitch_fused;
      Serial.println("Nullpunkt satt (0°) på nåværende orientering.");
    }
  }

  // les burst
  uint8_t b[14];
  if(!rburst(REG_ACCEL_XOUT_H,b,14)){ delay(5); return; }

  int16_t axr=toI16(b[0],b[1]), ayr=toI16(b[2],b[3]), azr=toI16(b[4],b[5]);
  int16_t gxr=toI16(b[8],b[9]), gyr=toI16(b[10],b[11]), gzr=toI16(b[12],b[13]);

  // enheter
  float ax = axr/ACCEL_LSB_PER_G;   // g
  float ay = ayr/ACCEL_LSB_PER_G;   // g
  float az = azr/ACCEL_LSB_PER_G;   // g
  float gx = (gxr/GYRO_LSB_PER_DPS) - gx_bias; // dps
  float gy = (gyr/GYRO_LSB_PER_DPS) - gy_bias; // dps

  // dt
  unsigned long now_us = micros();
  float dt = (now_us - last_us)/1e6f; last_us = now_us;

  // tilt fra accel (grader)
  float roll_acc  = atan2(ay, az) * 180.0f/PI;
  float pitch_acc = atan2(-ax, sqrt(ay*ay + az*az)) * 180.0f/PI;

  // komplementært filter (gyro integrert + accel langtid)
  if(!fused_init){
    roll_fused = roll_acc; pitch_fused = pitch_acc; fused_init=true;
  }else{
    roll_fused  = ALPHA*(roll_fused  + gx*dt) + (1.0f-ALPHA)*roll_acc;
    pitch_fused = ALPHA*(pitch_fused + gy*dt) + (1.0f-ALPHA)*pitch_acc;
  }

  // trekk fra nullpunkt så flatt bord (eller din z-trykking) = 0°
  float roll_out  = roll_fused  - roll_zero;
  float pitch_out = pitch_fused - pitch_zero;

  // skriv hver 500 ms
  if(millis() - last_print_ms >= PRINT_INTERVAL_MS){
    last_print_ms = millis();
    Serial.print("Roll [deg]: ");  Serial.print(roll_out, 1);
    Serial.print("   Pitch [deg]: "); Serial.println(pitch_out, 1);
  }

  delay(5); // høy intern loop for god gyro-integrasjon
}
