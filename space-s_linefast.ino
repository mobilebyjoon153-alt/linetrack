#include "PID_line_mux.h"/**/
int err=0;

void setup(){
  RobotSetup();
  Serial.begin(115200);
  setSensorBW();
  SW_A(); 
  delay(1000);
 

  lineFollow_PID_time_Smooth(700,50, 100, 75, 4.3, 0.001,160 ,70);
  stop_s(35 ,8,0,65);
  run_F_time(10,30);
  turn_L_3steps(20);
  stop_s(40 ,8,0,65);
  run_F_time(10,30);
  turn_L_3steps(20);
  lineFollow_PID_time_speed(1000,40,9.5,0.1,85,2,70);
  // runStep_Y('R',35,5.5,0,40);
  // lineFollow_PID_time_speed(2000,40,9.5,0.1,85,2,70);

  // lineFollow_PID_time_Smooth(500,45, 100, 150, 4.3, 0.001,160 ,70);

  // stop_s(35,3,0,70);
  // turn_L_3steps(30);
  // lineFollow_PID_time_speed(6000,40,9.5,0.1,85,2,70);
  // runStep_Y('R',30,4.5,0,40);
  // lineFollow_PID_time_speed(1500,40,7,0,80,0,70);
//   lineFollow_PID_time(1000,40,8,0,70);
//   lineFollow_PID_time(800,50,15,0,110);
//   lineFollow_PID_time(200,70,18,0,120);
//  lineFollow_PID_time(4000,40,8,0,70);



  MotorStop();
}

void loop(){


  // err=calErr(err);
  // showAnalog();

  // showAnalog();
  // showDigital();
  // Serial.println(calErr(err));
  // lineFollow_PID8_NEW(30,0.05,0,0.02);
  // lineFollow_PID12(30,0.9,0,0.2);
  // delay(500);
}