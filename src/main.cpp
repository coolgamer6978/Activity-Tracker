#include <Arduino.h>
#include <Wire.h>
#include <cmath>
#include <TinyGPS++.h>
#include "MAX30100_PulseOximeter.h"
#include <Preferences.h>
//todo> initialise GPS in setup() 
//code index -> 01 = I2C connection error | 02 = incomplete byte number received 
//err_code represents actual error code sent my the error.
//255 represnts defualt value in MPU_data struct for both code and err_code 
//setup
Preferences prefer;
TinyGPSPlus gps;
PulseOximeter pox;
HardwareSerial GPS(2);
bool MAX_Init() {
  return pox.begin();
}
//vars
uint32_t workout_id = prefer.getUInt("ID",0);
int chunk_id = 0;
double last_mpu = 0;
double last_max = 0;
double last_neo = 0;
double main_clk = 0;
bool ready_for_RTC = false;
int mode = 0;//mode 0 = idle , mode 1 = workout
double dist_show = 0;
int def = 255;
int I2C_err = 01;
int incomplete_byte_num = 02;
int invalid = 40000001;
double prev_lat = def;
double prev_lon = def;
bool first = true;
float cutoff_noise = 0.6; 
//data container
struct MPU_data {
  //data
  float A;
  float G;
  //validity + err handling
  bool valid;
  uint8_t code = def;
  uint8_t err_code = def;
};
struct RTC_data{
  //data
  int sec;
  int min;
  int hr;
  int day;
  int date;
  int month;
  int year;
  //validity + err handling
  bool valid;
  uint8_t code = def;
  uint8_t err_code = def;
};
struct NEO_data{
  //data
  int sec;
  int min;
  int hr;
  int day;
  int date;
  int month;
  int year;
  double distance;
  float speed;
  //validity + err handling
  double latitude = def;
  double longitude = def;
  bool valid;
};
struct MAX_data{
  //data
  float bpm = invalid;
  int spo2 = invalid;
  //validity
  bool valid;
};
//for MAX function
float sum_bpm = 0;
int sum_spo2 = 0;
int cnt = 0;
//function for reading data from sensor
MPU_data Read_MPU() {
  //const
  MPU_data results{};
  constexpr float callibration_a = 16384.0f; //needs real testing:pending
  constexpr float callibration_g = 131.0f; //needs real testing:pending
  //array initialisation
  uint8_t MPU_raw_data[14];
  //take data from MPU
  Wire.beginTransmission(0x69);
  Wire.write(0x3B);
  uint8_t connectivity = Wire.endTransmission(false);
  if (connectivity != 0){
    results.code = I2C_err;
    results.err_code = connectivity;
    return results;
  }
  size_t check = Wire.requestFrom(0x69,14);
  if (check == 14){
    for (int i = 0;i < 14;i++){
      int value = Wire.read();
      if (value == -1){
        results.code = 3;
        return results;
      }
      MPU_raw_data[i] = (uint8_t)value;
    }
  }
  else{
    results.code = incomplete_byte_num;
    return results;
  }
  //process raw sensor data
  float ax = (int16_t)((uint16_t)MPU_raw_data[0] << 8 | MPU_raw_data[1])/callibration_a;
  float ay = (int16_t)((uint16_t)MPU_raw_data[2] << 8 | MPU_raw_data[3])/callibration_a;
  float az = (int16_t)((uint16_t)MPU_raw_data[4] << 8 | MPU_raw_data[5])/callibration_a;
  float gx = (int16_t)((uint16_t)MPU_raw_data[8] << 8 | MPU_raw_data[9])/callibration_g;
  float gy = (int16_t)((uint16_t)MPU_raw_data[10] << 8 | MPU_raw_data[11])/callibration_g;
  float gz = (int16_t)((uint16_t)MPU_raw_data[12] << 8 | MPU_raw_data[13])/callibration_g;
  float calibrated_Acceleration = std::abs(std::sqrt(ax * ax + ay * ay + az * az) - 1.0f);
  float calibrated_rotation = std::sqrt(gx * gx + gy * gy + gz * gz);
  //save data
  results.A = calibrated_Acceleration;
  results.G = calibrated_rotation;
  results.valid = true;
  return results;
}
RTC_data Read_RTC(NEO_data ext_tmr) {
  //const
  RTC_data results{};
  //array initialisation
  uint8_t RTC_raw_data[7];
  //sync data
  if (ready_for_RTC){
    Wire.beginTransmission(0x68);
    Wire.write(0x00);
    Wire.write((((uint8_t)(ext_tmr.sec/10) <<4) | (ext_tmr.sec%10)));
    Wire.write((((uint8_t)(ext_tmr.min/10) <<4) | (ext_tmr.min%10)));
    Wire.write((((uint8_t)(ext_tmr.hr/10) <<4) | (ext_tmr.hr%10)));
    Wire.write((((uint8_t)(ext_tmr.day/10) <<4) | (ext_tmr.day%10)));
    Wire.write((((uint8_t)(ext_tmr.date/10) <<4) | (ext_tmr.date%10)));
    Wire.write((((uint8_t)(ext_tmr.month/10) <<4) | (ext_tmr.month%10)));
    Wire.write((((uint8_t)(ext_tmr.year/10) <<4) | (ext_tmr.year%10)));
    uint8_t connectivity = Wire.endTransmission();
    if (connectivity != 0){
      results.code = I2C_err;
      results.err_code = connectivity;
      return results;
    }
    ready_for_RTC = false;
  }
  //take data from RTC and set updated time
  Wire.beginTransmission(0x68);
  Wire.write(0x00);
  uint8_t connectivity = Wire.endTransmission(false);
  if (connectivity != 0){
    results.code = I2C_err;
    results.err_code = connectivity;
    return results;
  }
  size_t check = Wire.requestFrom(0x68,7);
  if (check == 7){
    for (int i = 0;i < 7;i++){
      int value = Wire.read();
      if (value == -1){
        results.code = 3;
        return results;
      }
      RTC_raw_data[i] = (uint8_t)value;
    }
  }
  else{
    results.code = incomplete_byte_num;
    return results;
  }
  int sec = ((((RTC_raw_data[0] & 0x7F) >> 4) * 10) + (RTC_raw_data[0] & 0x0F));
  int min = ((((RTC_raw_data[1] & 0x7F) >> 4) * 10) + (RTC_raw_data[1] & 0x0F));
  int hr = ((((RTC_raw_data[2] & 0x3F) >> 4) * 10) + (RTC_raw_data[2] & 0x0F));
  int day = (RTC_raw_data[3] & 0x07);
  int date = ((((RTC_raw_data[4] & 0x3F) >> 4) * 10) + (RTC_raw_data[4] & 0x0F));
  int month = ((((RTC_raw_data[5] & 0x1F) >> 4) * 10) + (RTC_raw_data[5] & 0x0F));
  int year = (((RTC_raw_data[6] >> 4) * 10) + (RTC_raw_data[6] & 0x0F));
  results.sec = sec;
  results.min = min;
  results.hr = hr;
  results.day = day;
  results.date = date;
  results.month = month;
  results.year = year;
  results.valid = true;
  return results;
}
NEO_data Read_NEO(){
  bool chk = false;
  NEO_data results{};
  //longitude , latitude and distance
  if (gps.location.isUpdated() && gps.location.isValid()) {
    chk = true;
    double lat = gps.location.lat();
    double lon = gps.location.lng();
    if (first && prev_lat == def && prev_lon == def){
      prev_lat = lat;
      prev_lon = lon;
      first = false;
    }
    double dist = TinyGPSPlus::distanceBetween(prev_lat,prev_lon,lat,lon);
    if (dist > cutoff_noise)
    {
      results.distance = dist;
      dist_show = dist_show + dist;
    }
    else{
      results.distance = 0;
    }
    results.latitude = lat;
    results.longitude = lon;
    prev_lat = lat;
    prev_lon = lon;
  }
  else{
    results.latitude = invalid;
    results.longitude = invalid;
    results.distance = invalid;
  }
  if (gps.time.isUpdated() && gps.time.isValid()) {
    chk = true;
    results.sec = gps.time.second();
    results.min = gps.time.minute();
    results.hr = gps.time.hour(); 
  }
  else{
    results.sec = invalid;
    results.min = invalid;
    results.hr = invalid;
  }
  if (gps.date.isUpdated() && gps.date.isValid()) {
    chk = true;
    int date = gps.date.day();
    int month = gps.date.month(); 
    int year = gps.date.year();
    int calcmon = month;
    int calcyear = year;
    if (month < 3) {
        calcmon += 12;
        calcyear--;
    }

    int K = calcyear % 100;
    int J = calcyear / 100;

    int h = (date + (13 * (calcmon + 1)) / 5 + K + K / 4 + J / 4 + 5 * J) % 7;
    results.day = ((h + 6) %7)+1;
    results.date = date;
    results.month = month;
    results.year = (year-2000);
  }
  else{
    results.day = invalid;
    results.date = invalid;
    results.month = invalid;
    results.year = invalid;
  }
  if (gps.speed.isUpdated() && gps.speed.isValid()) {
    chk = true;
    results.speed = gps.speed.kmph();
  }
  else{
    results.speed = invalid;
  }
  if (chk){
    results.valid = true;
  }
  return results;
}
MAX_data Read_MAX(int count,float sum_bp,int sum_sp){
  MAX_data results{};
  pox.update();
  float bpm = pox.getHeartRate();
  int spo2 = pox.getSpO2();
  if (count <5){
    sum_bp += bpm;
    sum_sp += spo2;
    count += 1;
  }
  else{
    results.bpm = sum_bp / 5;
    results.spo2 = sum_sp / 5;
    results.valid = true;
  }
  return results;
}
//container for stored data of each sensor on 60sec interval
struct container{
  uint32_t workout_ID;
  int chunk_id;
  int start;
  uint16_t expected_MPU = 3000;
  uint8_t expected_NEO = 60;
  MPU_data data_from_mpu[3000]{};
  NEO_data data_from_neo[60]{};
  int end;
};
container sensor_read(){
  if (mode == 1){
    main_clk = millis();
    container save;
    NEO_data gps_time;
    RTC_data time_rtc = Read_RTC(gps_time);
    int date = time_rtc.date;
    int hour = time_rtc.hr;
    int min = time_rtc.min;
    int sec = time_rtc.sec;
    int day = time_rtc.day;
    int mon = time_rtc.month;
    int year = time_rtc.year;
    int cnt_mpu = 0;
    int cnt_neo = 0;
    while (true){
      while (GPS.available()){
        gps.encode(GPS.read());
      }
      double now = millis();
      if (now - last_mpu >= 20){
        last_mpu = now;
        MPU_data mpu_reading = Read_MPU();
      }
      
    }
  }
}
void setup() {

}

void loop() {

}
