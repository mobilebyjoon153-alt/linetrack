#include "PID_line_mux.h"/**/
int err=0;

void setup(){
  RobotSetup();
  Serial.begin(115200);
  setSensorBW();
  SW_A(); 
  delay(1000);
 

  // lineFollow_PID_time_Smooth(800,50, 100, 75, 4.3, 0.001,160 ,70);
  // stop_s(35 ,7,0,150);
  // run_F_time(10,30);
  // turn_L_3steps(20);
  // stop_s(40 ,8,0,65);
  // run_F_time(10,30);
  // turn_L_3steps(20);
  // lineFollow_PID_time_speed(1600,40,9,0,100,2,89);
  // runStep_Y('R',35,5.5,0,40);
  // lineFollow_PID_time_speed(3200,40,9.5,0,85,2,70);
  // lineFollow_PID_time_Smooth(600,40, 90, 80, 4.3, 0.001,160 ,70);
  // lineFollow_PID_time_speed(7400,40,9.5 ,0,160,4,70);
  // lineFollow_PID_time_Smooth(600,40, 90, 80, 4.3, 0.001,160 ,70);
  // lineFollow_PID_time_speed(700,40,9,0,100,2,89);
  // lineFollow_PID_time_Smooth(700,50, 100, 75, 4.3, 0.001,160 ,70);







  lineFollow_PID_time_Smooth(600,60, 100, 150, 4.3, 0.001,160 ,70);
  lineFollow_PID_time_speed(500,40,6,0,110,1.5,70);
  lineFollow_PID_time_Smooth(400,40, 80, 140, 6.7, 0,160 ,70);
  lineFollow_PID_time_speed(600,40,6,0,110,1.5,70);
  lineFollow_PID_time_Smooth(300,40, 80, 140, 6.7, 0,160 ,70);
  lineFollow_PID_time_speed(800,40,6,0,110,1.5,70);
  stop_s(35 ,5.5,0,160);
  turn_R_3steps(45);
  stop_s5(35 ,5.5,0,160);
  run_F_time(20, 30);
  turn_R_3steps(45);
  lineFollow_PID_time_speed(600,40,6,0,110,1.5,70);
  lineFollow_PID_time_speed(2800,43,9.5 ,0,160,4,70);
  lineFollow_PID_time_Smooth(350,50, 100, 160, 6.7, 0,160 ,70);
  lineFollow_PID_time_speed(400,43,9.5 ,0,160,4,70);
  lineFollow_PID_time_speed(2000,55,9.5 ,0,160,3,70);
  lineFollow_PID_time_Smooth(350,60, 100, 150, 6.7, 0,160 ,70);
  lineFollow_PID_time_speed(700,45,9.5 ,0,160,4,70);
  lineFollow_PID_time_speed(400,48,9.5 ,0,160,2,70);
  stop_s(35 ,5.5,0,160);
  run_F_time(20, 30);
  turn_R_3steps(45);
  stop_s5(35 ,5.5,0,160);
  run_F_time(20, 30);
  turn_R_3steps(45);
  lineFollow_PID_time_speed(700,40,6,0,110,1.5,70);
  lineFollow_PID_time_Smooth(600,60, 100, 150, 4.3, 0.001,160 ,70);

  // stop_s(30 ,5.5,0,160);
  // run_F_time(10,30);
  // stop_s(30 ,8,0,65);
  // run_F_time(10,30);
  // turn_L_3steps(50);

  // stop_s(30 ,8,0,65);
  // run_F_time(50,30);
  // lineFollow_PID_time_speed(1300,45,6,0,110,1.5,70);
  // lineFollow_PID_time_Smooth(400,40, 80, 140, 6.7, 0,160 ,70);
  // lineFollow_PID_time_speed(2000,43,6,0,140,2,70);











  // lineFollow_PID_time_Smooth(400,33, 100, 100, 4.3, 0,160 ,70);

  // lineFollow_PID_time_speed(2900,30,7,0,110,3,70);
  
  // stop_s(30 ,8,0,65);
  // run_F_time(50,30);

  // stop_s5(30 ,8,0,65);
  // run_F_time(50,30);
  // turn_L_1steps(35);

  // lineFollow_PID_time_speed(1500,35,6,0,110,2,70);
  // lineFollow_PID_time_Smooth(300,35, 100, 110, 4.3, 0,160 ,70);
  // lineFollow_PID_time_speed(600,35,6,0,110,2,70);
  // lineFollow_PID_time_Smooth(500,35, 100, 110, 4.3, 0,160 ,70);


  // lineFollow_PID_time_speed(500,30,7,0,160,4,70);
  // lineFollow_PID_time_Smooth(600,50, 100, 150, 4.3, 0.001,160 ,70);
   // lineFollow_PID_time_Smooth(300,35, 100, 100, 4.3, 0,160 ,70);
  // lineFollow_PID_time_Smooth(800,40, 100, 110, 4.3, 0.001,160 ,70);

  // lineFollow_PID_time_speed(3200,40,9.5,0,85,2,70);
  // lineFollow_PID_time_Smooth(600,40, 90, 80, 4.3, 0.001,160 ,70);
  // lineFollow_PID_time_speed(7200,40,9.5 ,0,160,4,70);
  // lineFollow_PID_time_Smooth(600,40, 90, 80, 4.3, 0.001,160 ,70);
  // lineFollow_PID_time_speed(700,40,9,0,100,2,89);
  // lineFollow_PID_time_Smooth(700,50, 100, 75, 4.3, 0.001,160 ,70);







  // lineFollow_PID_time_Smooth(800,50, 100, 75, 4.3, 0.001,160 ,70);
  // lineFollow_PID_time_speed(800,40,9,0,100,2,89);
  // lineFollow_PID_time_Smooth(500,40, 90, 80, 4.3, 0.001,160 ,70);
  // lineFollow_PID_time_speed(3500,40,9,0,120,2,89);
  // lineFollow_PID_time_speed(2800,40,9.5 ,0,160,4,70);
  // lineFollow_PID_time_Smooth(500,40, 75, 100, 4.5, 0.001,160 ,70);
  // lineFollow_PID_time_speed(2600,40,9.5 ,0,160,2,70);
  // lineFollow_PID_time_speed(2000,40,9.5 ,0,160,2,70);
  // stop_s(35 ,7,0,150);
  // run_F_time(10,30);
  // turn_R_3steps(20);
  // stop_s(40 ,8,0,65);
  // run_F_time(10,30);
  // turn_R_3steps(20);
  // lineFollow_PID_time_speed(900,40,9.5 ,0,160,2,70);
  // lineFollow_PID_time_Smooth(800,50, 100, 75, 4.3, 0.001,160 ,70);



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