
#include "HardwareSerial.h"
#include "sn_line_mux.h"
#include "mt_line_mux.h"

// ตัวแปรส่วนกลางสำหรับ PID
float errors = 0, output = 0, integral = 0, derivative = 0, previous_error = 0;

// ======================================================
// [SECTION 1] ฟังก์ชันพื้นฐาน (Basic Movement)
// ======================================================

void run_F_time(unsigned long timeoutTime, int RUN_speed) { // เดินหน้าตามเวลา
    unsigned long lastTime = millis();
    while (millis() - lastTime < timeoutTime) {
        Motor(RUN_speed, RUN_speed);
    }
    MotorStop();
}

void run_B_time(unsigned long timeoutTime, int RUN_speed) { // ถอยหลังตามเวลา
    unsigned long lastTime = millis();
    while (millis() - lastTime < timeoutTime) {
        Motor(-RUN_speed, -RUN_speed);
    }
    MotorStop();
}

// ======================================================
// [SECTION 2] ฟังก์ชันมาตรฐานเดิม (Standard PID)
// ======================================================

void lineFollow_PID(int RUN_PID_speed, float RUN_PID_KP, float RUN_PID_KI, float RUN_PID_KD) {
    errors = calErr(previous_error);
    integral = integral + errors;
    derivative = (errors - previous_error);
    output = (RUN_PID_KP * errors) + (RUN_PID_KI * integral) + (RUN_PID_KD * derivative);
    int motorL = constrain(RUN_PID_speed + output, -70, 100);
    int motorR = constrain(RUN_PID_speed - output, -70, 100);
    Motor(motorL, motorR);
    previous_error = errors;
}
void lineFollow_PID12(int RUN_PID_speed, float RUN_PID_KP, float RUN_PID_KI, float RUN_PID_KD) {
    errors = calErr12(previous_error);
    integral = integral + errors;
    derivative = (errors - previous_error);
    output = (RUN_PID_KP * errors) + (RUN_PID_KI * integral) + (RUN_PID_KD * derivative);
    int motorL = constrain(RUN_PID_speed + output, -70, 100);
    int motorR = constrain(RUN_PID_speed - output, -70, 100);
    Motor(motorL, motorR);
    previous_error = errors;
}
void lineFollow_PID_time(unsigned long timeoutTime,int RUN_PID_speed , float RUN_PID_KP, float RUN_PID_KI, float RUN_PID_KD) {

  unsigned long lastTime = millis();
  unsigned long currentTime = lastTime;


  while (currentTime - lastTime < timeoutTime){
    currentTime = millis();
    int speed_PID = RUN_PID_speed;
    errors = calErr(previous_error);
    if (errors == 0) integral = 0;
    integral = integral + errors ; 
    derivative = (errors - previous_error) ;
    output = (RUN_PID_KP * errors)   + (RUN_PID_KD * derivative);
    int motorL = constrain(RUN_PID_speed + output, -70, 100);
    int motorR = constrain(RUN_PID_speed - output, -70, 100);
    Motor(motorL,motorR);
    previous_error = errors;
  }
    // motor(1, 0); 
    // motor(2, 0);
    return;
}
void lineFollow_PID12_time(unsigned long timeoutTime,int RUN_PID_speed , float RUN_PID_KP, float RUN_PID_KI, float RUN_PID_KD) {

  unsigned long lastTime = millis();
  unsigned long currentTime = lastTime;


  while (currentTime - lastTime < timeoutTime){
    currentTime = millis();
    int speed_PID = RUN_PID_speed;
    errors = calErr12(previous_error);
    if (errors == 0) integral = 0;
    integral = integral + errors ; 
    derivative = (errors - previous_error) ;
    output = (RUN_PID_KP * errors)   + (RUN_PID_KD * derivative);
    int motorL = constrain(RUN_PID_speed + output, -70, 100);
    int motorR = constrain(RUN_PID_speed - output, -70, 100);
    Motor(motorL,motorR);
    previous_error = errors;
  }
    // motor(1, 0); 
    // motor(2, 0);
    return;
}
// ======================================================
// [SECTION 4] ฟังก์ชันการเคลื่อนที่ขั้นสูง (Advanced Control)
// ======================================================

void PID_time_turn(unsigned long timeoutTime, int RUN_PID_speed, float RUN_PID_KP, float RUN_PID_KI, float RUN_PID_KD) {
    unsigned long lastTime = millis();
    while (millis() - lastTime < timeoutTime) {
        errors = calErrif(previous_error);
        integral = integral + errors;
        derivative = (errors - previous_error);
        output = RUN_PID_KP * errors + RUN_PID_KI * integral + RUN_PID_KD * derivative;
        int motorL = constrain(RUN_PID_speed + output, -70, 100);
        int motorR = constrain(RUN_PID_speed - output, -70, 100);
        Motor(motorL, motorR);
        previous_error = errors;
    }
    MotorStop();
}

void lineFollow_PID_time_Smooth(unsigned long timeoutTime, int min_speed, int max_speed, float accel_slope, float RUN_PID_KP, float RUN_PID_KI, float RUN_PID_KD, int Maxturn) {
    unsigned long startTime = millis();
    float slope_per_ms = accel_slope / 1000.0;
    unsigned long accelTime = (max_speed - min_speed) / slope_per_ms;
    float actual_max_speed = max_speed;

    if (accelTime * 2 > timeoutTime) {
        accelTime = timeoutTime / 2;
        actual_max_speed = min_speed + (slope_per_ms * accelTime);
    }

    unsigned long decelStartTime = timeoutTime - accelTime;

    while (millis() - startTime < timeoutTime) {
        unsigned long elapsedTime = millis() - startTime;
        int current_base_speed;

        if (elapsedTime < accelTime) {
            current_base_speed = min_speed + (slope_per_ms * elapsedTime);
        } else if (elapsedTime > decelStartTime) {
            unsigned long decelElapsedTime = elapsedTime - decelStartTime;
            current_base_speed = actual_max_speed - (slope_per_ms * decelElapsedTime);
        } else {
            current_base_speed = actual_max_speed;
        }

        errors = calErr(previous_error);
        if (errors == 0) integral = 0;
        integral = integral + errors;
        derivative = (errors - previous_error);
        output = (RUN_PID_KP * errors) + (RUN_PID_KI * integral) + (RUN_PID_KD * derivative);
        
        int motorL = constrain(current_base_speed + output, -Maxturn, 100);
        int motorR = constrain(current_base_speed - output, -Maxturn, 100);
        Motor(motorL, motorR);
        previous_error = errors;
    }
    MotorStop();
}

void lineFollow_PID_time_speed(unsigned long timeoutTime, int RUN_PID_speed, float RUN_PID_KP, float RUN_PID_KI, float RUN_PID_KD, float RUN_PID_SlowingFactor, int Maxturn) {
    unsigned long lastTime = millis();
    int deadband_threshold = 1;
    while (millis() - lastTime < timeoutTime) {
        errors = calErr(previous_error);
        if (abs(errors) < deadband_threshold) {
            errors = 0;
            integral = 0;
        }
        if (errors == 0) integral = 0;
        integral = integral + errors;
        derivative = (errors - previous_error);
        output = (RUN_PID_KP * errors) + (RUN_PID_KD * derivative);

        float speed_reduction = abs(errors) * RUN_PID_SlowingFactor;
        int current_speed = RUN_PID_speed - speed_reduction;

        int motorL = constrain(current_speed + output, -Maxturn, 100);
        int motorR = constrain(current_speed - output, -Maxturn, 100);
        Motor(motorL, motorR);
        previous_error = errors;
    }
    MotorStop();
}
void lineFollow_PID12_time_speed(unsigned long timeoutTime, int RUN_PID_speed, float RUN_PID_KP, float RUN_PID_KI, float RUN_PID_KD, float RUN_PID_SlowingFactor, int Maxturn) {
    unsigned long lastTime = millis();
    int deadband_threshold = 1;
    while (millis() - lastTime < timeoutTime) {
        errors = calErr12(previous_error);
        if (abs(errors) < deadband_threshold) {
            errors = 0;
            integral = 0;
        }
        if (errors == 0) integral = 0;
        integral = integral + errors;
        derivative = (errors - previous_error);
        output = (RUN_PID_KP * errors) + (RUN_PID_KD * derivative);

        float speed_reduction = abs(errors) * RUN_PID_SlowingFactor;
        int current_speed = RUN_PID_speed - speed_reduction;

        int motorL = constrain(current_speed + output, -Maxturn, 100);
        int motorR = constrain(current_speed - output, -Maxturn, 100);
        Motor(motorL, motorR);
        previous_error = errors;
    }
    MotorStop();
}
// ======================================================
// [SECTION 5] ฟังก์ชันหยุดและเลี้ยว (Stop & Turn)
// ======================================================

void stop_s(int RUN_PID_speed, float RUN_PID_KP, float RUN_PID_KI, float RUN_PID_KD) {
    while (true) {
        lineFollow_PID(RUN_PID_speed, RUN_PID_KP, RUN_PID_KI, RUN_PID_KD);
        int b = 0, w = 0;
        for (int i = 0; i < 15; i++) {
            if (digitalVal[i] == 0) b++; else w++;
        }   
        if (b > w) break;
    }
    MotorStop();
}

void stop_s5(int RUN_PID_speed, float RUN_PID_KP, float RUN_PID_KI, float RUN_PID_KD) {
    while (true) {
        lineFollow_PID(RUN_PID_speed, RUN_PID_KP, RUN_PID_KI, RUN_PID_KD);
        int b = 0;
        for (int i = 0; i < 15; i++) {
            if (digitalVal[i] == 0) b++;
        }
        if (b > 4) break;
    }
    MotorStop();
}

void turn_R(unsigned long timeoutTime, int speed) {
    unsigned long lastTime = millis();
    while (millis() - lastTime < timeoutTime) {
        Motor(speed, -speed);
    }
    MotorStop();
}

void turn_L(unsigned long timeoutTime, int speed) {
    unsigned long lastTime = millis();
    while (millis() - lastTime < timeoutTime) {
        Motor(-speed, speed);
    }
    MotorStop();
}

void turn_R_1steps(int turn_speed) {
    Motor(turn_speed, -turn_speed);
    while (true) {
        A2D();
        if (digitalVal[7] == 0) break;
    }
    MotorStop();
}

void turn_L_1steps(int turn_speed) {
    Motor(-turn_speed, turn_speed);
    while (true) {
        A2D();
        if (digitalVal[7] == 0) break;
    }
    MotorStop();
}

void turn_R_3steps(int turn_speed) {
    Motor(turn_speed, -turn_speed);
    while (true) { A2D(); if (digitalVal[0] == 0) break; }
    while (true) { A2D(); if (digitalVal[0] == 1) break; }
    while (true) { A2D(); if (digitalVal[7] == 0) break; }
    MotorStop();
}

void turn_L_3steps(int turn_speed) {
    Motor(-turn_speed, turn_speed);
    while (true) { A2D(); if (digitalVal[15] == 0) break; }
    while (true) { A2D(); if (digitalVal[15] == 1) break; }
    while (true) { A2D(); if (digitalVal[7] == 0) break; }
    MotorStop();
}

// ======================================================
// [SECTION 6] ฟังก์ชันระดับสูง (Mission Steps)
// ======================================================

void runStep(int steps, char direction, int speed, float Kp, float Ki, float Kd) {
    while (true) {
        lineFollow_PID(speed, Kp, Ki, Kd);
        int b = 0;
        for (int i = 0; i < 15; i++) {
            if (digitalVal[i] == 0) b++;
        }
        if (b > 5) break;
    }
    MotorStop();
    delay(50);

    if (direction == 'L') {
        if (steps == 1) turn_L_1steps(speed);
        else if (steps == 3) turn_L_3steps(speed);
    } else if (direction == 'R') {
        if (steps == 1) turn_R_1steps(speed);
        else if (steps == 3) turn_R_3steps(speed);
    } else if (direction == 'W') {
        run_F_time(150, speed);
    }
    MotorStop();
}

void runStep_Y(char direction, int speed, float Kp, float Ki, float Kd) {
    while (true) {
        lineFollow_PID(speed, Kp, Ki, Kd);
        A2D();
        int b = 0;
        for (int i = 5; i <= 9; i++) { if (digitalVal[i] == 0) b++; }
        if (b >= 3) break;
    }
    // run_F_time(300,30);
    while (true) {
        Motor(speed, speed);
        A2D();
        if (digitalVal[7] == 1 && digitalVal[8] == 1) break;
    }
    if (direction == 'L') {
        turn_L_1steps(25);
    } else if (direction == 'R') {
        turn_R_1steps(25);
    }
    MotorStop();
}
// ฟังก์ชันวิ่งหาแยก Y และเลือกเลี้ยวซ้าย ('L') หรือ ขวา ('R')
// void cross_Y(char dir, int RUN_PID_speed, float RUN_PID_KP, float RUN_PID_KI, float RUN_PID_KD, int turn_speed) {
  
//   // 1. วิ่ง PID จนกว่าจะเจอเส้นแยก Y
//   while (true) {
//     lineFollow_PID(RUN_PID_speed, RUN_PID_KP, RUN_PID_KI, RUN_PID_KD);
//     A2D(); // อัปเดตค่า digitalVal 
    
//     int left_hits = digitalVal[0] + digitalVal[1] + digitalVal[2] + digitalVal[3];
//     int right_hits = digitalVal[12] + digitalVal[13] + digitalVal[14] + digitalVal[15];
    
//     if (left_hits >= 2 && right_hits >= 2) {
//       break; 
//     }
//   }
//   MotorStop(); 
//   delay(100); 

//   // 2. ดันหน้าตรงเข้าไปนิดนึงเพื่อให้ล้อพอดีกับจุดเลี้ยว (ปรับเวลา 150 และความเร็ว 30 ได้ตามหุ่นจริง)
//   run_F_time(150, 30);
  
//   // 3. เลี้ยวตามตัวอักษรที่ระบุมา
//   if (dir == 'L' || dir == 'l') {
//     turn_L_swing_smooth(turn_speed); // เลี้ยวซ้าย
//   } 
//   else if (dir == 'R' || dir == 'r') {
//     turn_R_swing_smooth(turn_speed); // เลี้ยวขวา
//   }
// }

void turn_R_swing_smooth(int turn_speed) {
  // สั่งล้อขวา(ล้อใน)หยุด, ล้อซ้าย(ล้อนอก)ดัน หุ่นจะวาดโค้งขวา
  Motor(turn_speed, 0); 
  
  // ลูปที่ 1: รอให้หุ่นเชิดหัวออกจากเส้นทางแยกเดิม (เซนเซอร์กลางอ่านเจอสีขาว)
  while (true) {
    A2D();
    if (digitalVal[7] == 1 && digitalVal[8] == 1) {
      break; 
    }
  }

  // ลูปที่ 2: รอจนกว่าเซนเซอร์ตรงกลางจะสวิงไปเตะเส้นเป้าหมาย
  while (true) {
    A2D();
    if (digitalVal[10] == 0 || digitalVal[11] == 0) {
      break; 
    }
  }
}

void turn_L_swing_smooth(int turn_speed) {
  // สั่งล้อขวา(ล้อนอก)ดัน, ล้อซ้าย(ล้อใน)หยุด
  Motor(0, turn_speed); 
  
  // ลูปที่ 1: รอให้หุ่นเชิดหัวออกจากเส้นทางแยกเดิม
  while (true) {
    A2D();
    if (digitalVal[7] == 1 && digitalVal[8] == 1) {
      break; 
    }
  }

  // ลูปที่ 2: รอจนกว่าเซนเซอร์ตรงกลางจะสวิงไปเตะเส้นเป้าหมาย
  while (true) {
    A2D();
    if (digitalVal[5] == 0 || digitalVal[6] == 0) {
      break; 
    }
  }
}