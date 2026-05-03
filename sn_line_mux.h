#include <light_CD74HC4067.h>

CD74HC4067 mux(10,11,12,13);
const int signal_pin = A0;

int a[] = {0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0};
int blackRef[] = {188,167,116,142,161,147,103,120,170,147,135,165,214,136,127,246};
int whiteRef[] = {969,960,822,951,971,967,819,877,962,967,914,967,969,857,806,970};
int avgRef[] = {0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0};
int digitalVal[] = {0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0};

// ตัวแปรสำหรับจำสถานะว่าตอนนี้วิ่งเส้นดำหรือเส้นขาวอยู่
bool isBlackLine = true; 

int readS(int sensorPin){
  mux.channel(sensorPin);
  return analogRead(signal_pin);
}

void readAll(){
  for(int i=0;i<16;i++){
    a[i]=readS(i);
    delay(1);    
  }
}

void setSensorBW(){
  for(int i=0;i<16;i++)
    avgRef[i]=(blackRef[i]+whiteRef[i])/2;
}

// --------------------------------------------------------
// อัปเดต: ฟังก์ชัน A2D เช็คพื้นหลังและกลับค่าเซนเซอร์อัตโนมัติ
// --------------------------------------------------------
void A2D(){
  // 1. อ่านค่าและแปลงเป็น 0, 1 ตามปกติก่อน
  for(int i=0;i<16;i++){
    a[i]=readS(i);
    digitalVal[i]=(a[i]>avgRef[i]?1:0);
  }

  // 2. เช็คขอบซ้ายสุด-ขวาสุด (ตัวที่ 0, 1, 14, 15) 
  // int bgSum = digitalVal[0] + digitalVal[1] + digitalVal[14] + digitalVal[15];
  
  // if (bgSum >= 3) {
  //   isBlackLine = true;  // ส่วนใหญ่เป็น 1 = พื้นขาว เส้นดำ
  // } else if (bgSum <= 1) {
  //   isBlackLine = false; // ส่วนใหญ่เป็น 0 = พื้นดำ เส้นขาว
  // }

  // 3. สลับค่าถ้าเป็นโหมดพื้นดำ เส้นขาว
  if (isBlackLine == false) {
    for(int i=0; i<16; i++){
      digitalVal[i] = !digitalVal[i]; 
    }
  }
}

void showAnalog(){
  A2D();
  for(int i=0;i<15;i++){
    Serial.print(String(a[i]));
    Serial.print(",");
  }
  Serial.println( String(a[15]));
}

void showDigital(){
  A2D();
  for(int i=0;i<15;i++){
    Serial.print( String(digitalVal[i]));
    Serial.print(",");
  }
  Serial.println(String(digitalVal[15]));
}

int calErr(int previousErr){
  A2D();

  // 1. เช็คว่าเจอเส้นดำทั้งหมดหรือไม่
  int sum = 0;
  for(int i=0; i<16; i++){
    sum += digitalVal[i];
  }
  // ถ้าผลรวมเป็น 0 แปลว่าทุกเซ็นเซอร์เห็นสีเส้น (digitalVal เป็น 0 หมด)

  // 2. การคำนวณ Error ปกติ
  for(int i=0;i<7;i++){
    if(digitalVal[i]==0)
    {
      return (7-i)*(-1);
    }
  }
  
  for(int i=15;i>8;i--){
    if(digitalVal[i]==0){
      return i-8;
    }
  }
  if(digitalVal[7]==0 || digitalVal[8]==0)
    return 0;
  
  else if(sum == 0){
    return 0;
  }


  return previousErr;
}

int calErrif(int previousErr){
  A2D();

  // 1. เช็คว่าเจอเส้นดำทั้งหมดหรือไม่
  int sum = 0;
  for(int i=0; i<16; i++){
    sum += digitalVal[i];
  }
  // ถ้าผลรวมเป็น 0 แปลว่าทุกเซ็นเซอร์เห็นสีเส้น
  if(sum == 0){
    return 0;
  }

  // 2. การคำนวณ Error ปกติ
  for(int i=2;i<6;i++){
    if(digitalVal[i]==0)
    {
      return (7-i)*(-1);
    }
  }
  
  for(int i=13;i>9;i--){
    if(digitalVal[i]==0){
      return i-8;
    }
  }
  if(digitalVal[7]==0 || digitalVal[8]==0)
    return 0; 

  else if (digitalVal[0]== 0|| digitalVal[1]==0){
    return -10;
  }
  else if (digitalVal[15]== 0|| digitalVal[14]==0){
    return 10;
  }
  return previousErr;
}
// --------------------------------------------------------
// แบบที่ 1: ใช้เซนเซอร์ 6 ตัวตรงกลาง (Index 5 ถึง 10)
// --------------------------------------------------------
int calErr6(int previousErr) {
  A2D();
  
  long weightSum = 0;
  int activeSensors = 0;

  for (int i = 5; i <= 10; i++) {
    if (digitalVal[i] == 0) { // 0 = เจอเส้น
      // คำนวณน้ำหนัก (ให้กึ่งกลางระหว่าง 7-8 มีค่า Error = 0)
      weightSum += (i * 10) - 75; 
      activeSensors++;
    }
  }

  // ถ้าไม่เจอเส้นเลย ให้คืนค่า Error เดิม (เพื่อกันหลุดโค้งแล้วตีวงกลับ)
  if (activeSensors == 0) return previousErr; 
  
  return weightSum / activeSensors; // คืนค่าเฉลี่ยตำแหน่งของเส้น
}

// --------------------------------------------------------
// แบบที่ 2: ใช้เซนเซอร์ 8 ตัวตรงกลาง (Index 4 ถึง 11)
// --------------------------------------------------------
int calErr8(int previousErr) {
  A2D();
  
  long weightSum = 0;
  int activeSensors = 0;

  for (int i = 4; i <= 11; i++) {
    if (digitalVal[i] == 0) { 
      weightSum += (i * 10) - 75; 
      activeSensors++;
    }
  }

  if (activeSensors == 0) return previousErr; 
  return weightSum / activeSensors; 
}

// --------------------------------------------------------
// แบบที่ 3: ใช้เซนเซอร์ 12 ตัวตรงกลาง (Index 2 ถึง 13)
// --------------------------------------------------------
int calErr12(int previousErr) {
  A2D();
  
  long weightSum = 0;
  int activeSensors = 0;

  for (int i = 2; i <= 13; i++) {
    if (digitalVal[i] == 0) { 
      weightSum += (i * 10) - 75; 
      activeSensors++;
    }
  }

  if (activeSensors == 0) return previousErr; 
  return weightSum / activeSensors; 
}