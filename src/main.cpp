#include "Arduino.h"
#include "TFT_eSPI.h"/* Please use the TFT library provided in the library. */
#include <Wire.h>
#include <SPI.h>
#include "NxpDemuxsw.h"     // MC33996 SPI 
#include "TCA9548A.h"       //I2C multiplex
#include "PID_v1.h"
#include <Adafruit_PWMServoDriver.h>  // PCA9685 PWM Servo Driver Library
#include "AbpSensor.h"      // SPI Pressure sensor
#include "PCF8575.h"  
#include "NotoSansBold15.h" // Font for LCD display
#include "NotoSansMonoSCB20.h" // Font for LCD display
#include <math.h>

#define MC33996_CS    10
#define Air_Pro_PWM   44
#define Vac_Pro_PWM   43
#define V_Batt        2
#define SYS           16
#define Vac1          1
#define Vac2          3

int state = 1;      // Flag to state 0 as trying to set pressure 1 as setting complete
float tolerance = 0.09;
// Set Intial Pressure for each channel in kPA
float Pressure_1 = 1.5;
float Pressure_2 = 0;
float Pressure_3 = 0;
float Pressure_4 = 0;
float Pressure_5 = 0;
float offset = 0.03;    // Offset\Buffer to avoid unnecessary vaccuming 
int Vales_switch_time = 2000;   //in(ms) time in witch normal maintaining algorithm switches valves

float Vac1_val = 0, Vac2_val = 0; // Set initial vacuum pressure for each channel

// Set variable to know pressure difference between target and current pressure
 float Gap1 = 0;
 float Gap2 = 0;
 float Gap3 = 0;
 float Gap4 = 0;
 float Gap5 = 0;
 float Gap_Target = 0.5;
int Priority_state = 1;        // When 1 system triggers prioritizing algorithm

float data_A = 0;
float data_B = 0;
float data_C = 0;
float data_D = 0;
float data_E = 0;
float Step_Time = 0;        // Increase by this step for step up and down functionality

int a,b,c,d,e = 0;

byte  Readcommand[10]; 

float Pressure[7];

//Define Variables we'll be connecting to
double Setpoint, Input, Output;

//Specify the links and initial tuning parameters
double Kp=100, Ki=50, Kd=2;
PID myPID(&Input, &Output, &Setpoint, Kp, Ki, Kd, DIRECT);
int output;

TFT_eSPI lcd = TFT_eSPI(); // LCD setting
TFT_eSprite sprite = TFT_eSprite(&lcd);
 
#define gray   0x6B6D // Color setting for LCD
#define blue   0x0967
#define orange 0xC260
#define purple 0x604D
#define green  0x1AE9
#define yellow 0xF7E0

NxpDemuxsw MC33996(MC33996_CS);
TCA9548A I2CMux_J1(0x71);
PCF8575 PCF8575_U2(0x24); // Solenoid 1 - 16
AbpSensor sensor_list[7] = {AbpSensor(&PCF8575_U2, 0), AbpSensor(&PCF8575_U2, 1), AbpSensor(&PCF8575_U2, 2), AbpSensor(&PCF8575_U2, 3),
                            AbpSensor(&PCF8575_U2, 4), AbpSensor(&PCF8575_U2, 5), AbpSensor(&PCF8575_U2, 6)};

void Solenoids_test();
void Pro_test();
void Pre_Sensor_Read();
void Command_Detection();
void Post_Sensors();
void All_OFF();
void LCD_Display();
void Set_Pressure();
void Pre_Pump_ON();
void Pre_Valve_ON();
void All_ON();
void Pre_Pump_OFF();
void Vac_Pump_OFF();
void Vac_Pump_ON();
void ALL_PIN_OFF();
void pressure_state_check();
void Maintain_Pressure_Priotize();    //function to call prioritizing algorithm
void Maintain_Pressure_Normal();      //function to call normal algorithm as before versions
void Target_Gap();
void switch_state();
void Pre_Valve_OFF();
void Vac_Valve_OFF();
void Maintain_Pressure();
void Vac_Read();
void PID_Control(float Vac1_val, float Pressure_1);

void setup()
{
    Serial.begin(115200);
    Wire.begin(18,17);
    SPI.begin();
    //SPI.begin(21, -1, 12, -1); //SCLK, MISO, MOSI, SS
    I2CMux_J1.begin(Wire);     // Wire instance is passed to the library
    I2CMux_J1.closeAll();   

    pinMode(15, OUTPUT); // to boot with DEV board
    digitalWrite(15, HIGH);  // and/or power from 5v rail instead of USB

    pinMode(SYS, OUTPUT); // to boot with DEV board
    digitalWrite(SYS, HIGH);  // and/or power from 5v rail instead of USB
    All_OFF();
    All_ON();

    lcd.init(); // LCD setting
    lcd.fillScreen(TFT_BLACK);
    lcd.setRotation(1);
    
    sprite.createSprite(320, 170);
    sprite.setTextDatum(3);
    sprite.setSwapBytes(true);
    //turn the PID on
    myPID.SetMode(AUTOMATIC);
    // //GUI Code
    // while (Pressure_5 == 0)
    // {
        
    //     String data = Serial.readString();
    //     data.trim();
    // // Split the incoming data string at each comma
    // int firstCommaIndex = data.indexOf(' ');
    // int secondCommaIndex = data.indexOf(' ', firstCommaIndex + 1);
    // int thirdCommaIndex = data.indexOf(' ', secondCommaIndex + 1);
    // int fourthCommaIndex = data.indexOf(' ', thirdCommaIndex + 1);

    // // Extract each part
    // String headPart = data.substring(0, firstCommaIndex);
    // String shoulderPart = data.substring(firstCommaIndex + 1, secondCommaIndex);
    // String backPart = data.substring(secondCommaIndex + 1, thirdCommaIndex);
    
    // String buttockPart = data.substring(thirdCommaIndex + 1, fourthCommaIndex);
    // String heelPart = data.substring(fourthCommaIndex + 1);

    // // Convert and assign to appropriate variables
    // Pressure_1 = headPart.toFloat();
    // Pressure_2 = shoulderPart.toFloat();
    // Pressure_3 = backPart.toFloat();
    // Pressure_4 = buttockPart.toFloat();
    // Pressure_5 = heelPart.toFloat();
    // }
    
    // //GUI CODE FOR DYNAMICALLY PASSING STEP TIME

    // while (Step_Time == 0)
    // {
    // 	String data = Serial.readString();
    //     data.trim();
    //     Step_Time = data.toFloat();
    // }

}

void loop(){
  // Pre_Sensor_Read();
  while((((Vac1_val)< Pressure_1)))
  {
    Post_Sensors();
    LCD_Display();
    Set_Pressure();
  }
  //Serial.println("Complete"); 
  Pre_Pump_OFF();
  Pre_Valve_OFF();
  ALL_PIN_OFF();
  state = 0;
     while (Serial.available()) {Serial.read();} // Flush serial buffer
    while (!(Serial.available())) {}
    while (Serial.available() == 0) {
        Post_Sensors();
  }
    for(;;){
  while(state == 1){
    a = 0;
    b = 0;
    c = 0;
    d = 0;
    e = 0;
    Pre_Pump_OFF();
    Vac_Pump_OFF();
    ALL_PIN_OFF();
    Pre_Valve_OFF();
    Vac_Valve_OFF();
    Command_Detection();
    Post_Sensors();
    LCD_Display();
    //vTaskDelay(30);
  }
  while(state == 0){
    LCD_Display();
    Post_Sensors();
    Pre_Pump_ON();
    Vac_Pump_ON();
    Maintain_Pressure();
    // Target_Gap();

    // while((Priority_state == 0)&&(state == 0)){
    // Maintain_Pressure_Normal();
    // }
    // while((Priority_state == 1)&&(state == 0)){
    //   Pre_Pump_OFF();
    //   Vac_Pump_OFF();
    //   Maintain_Pressure_Priotize();
    // }

 }
}
}

void Command_Detection(){
    String serialReceived;
    float data = 0;

    if (Serial.available() > 0)
    {
        serialReceived = Serial.readString();
    }
    serialReceived.trim();
     if (serialReceived.charAt(0) == 'R') {
      float average = (Pressure[0] + Pressure[1] + Pressure[2] + Pressure[3] + Pressure[4])/5 ;
      data_A = average;
      data_B = average;
      data_C = average;
      data_D = average;
      data_E = average;
      state = 0;
    }
    data_A = serialReceived.toFloat();
    state = 0;
    // if (serialReceived.length() >= 5) {
    //     // int space1 = serialReceived.indexOf(' ');
    //     // int space2 = serialReceived.indexOf(' ', space1 + 1);
    //     // int space3 = serialReceived.indexOf(' ', space2 + 1);
    //     // int space4 = serialReceived.indexOf(' ', space3 + 1);

    //     // Extract values between spaces and convert to float
    //     data_A = serialReceived.toFloat();
    //     // data_B = serialReceived.substring(space1 + 1, space2).toFloat();
    //     // data_C = serialReceived.substring(space2 + 1, space3).toFloat();
    //     // data_D = serialReceived.substring(space3 + 1, space4).toFloat();
    //     // data_E = serialReceived.substring(space4 + 1).toFloat();
        
//     state = 0;
// }
    if (serialReceived.charAt(0) == 'U'){
      data_A = data_A + Step_Time;
      data_B = data_B + Step_Time;
      data_C = data_C + Step_Time;
      data_D = data_D + Step_Time;
      data_E = data_E + Step_Time;

      state = 0;
    }

    if (serialReceived.charAt(0) == 'D'){
      data_A = data_A - Step_Time;
      data_B = data_B - Step_Time;
      data_C = data_C - Step_Time;
      data_D = data_D - Step_Time;
      data_E = data_E - Step_Time;

      state = 0;
    }
}

void Post_Sensors(){
    Pre_Sensor_Read();
      Serial.print("\n");
}

void Pre_Valve_ON(){
    MC33996.turn_pin_on(8);
}

void Pre_Valve_OFF(){
    MC33996.turn_pin_off(8);
}

void Vac_Valve_ON(){
    MC33996.turn_pin_on(9);
}

void Vac_Valve_OFF(){
    MC33996.turn_pin_off(9);
}

void Pre_Pump_ON(){
    MC33996.turn_pin_on(10);
}

void Pre_Pump_OFF(){
    MC33996.turn_pin_off(10);
}

void Vac_Pump_ON(){
    MC33996.turn_pin_on(11);
}

void Vac_Pump_OFF(){
    MC33996.turn_pin_off(11);
}

void Def_ON(){
    MC33996.turn_pin_on(7);
}

void Def_OFF(){
    MC33996.turn_pin_off(7);
}

void Pre_Sensor_Read(){
    Serial.print(millis());
    Serial.print('\t');
    Serial.print("Pressure: ");
    for (int i = 0; i < 5; i++)
    {   
        Pressure[i] = sensor_list[ i ].read_pressurekPa();
        Serial.print(Pressure[ i ]); // Convert to PSI
        Serial.print('\t');
    }
    Serial.print("|| Vaccum:");
    int V1 = analogRead(Vac1);
    float Vg1 = (V1 * 0.00262 * 0.2146 - 0.92) * 18.95426;
    Vac1_val  = Vg1;
    int V2 = analogRead(Vac2);
    float Vg2 = (V2 * 0.00265 * 0.2146 - 0.92 ) * 18.95426;
    Vac2_val  = Vg2;
    Serial.print('\t');
    Serial.print(Vac1_val);
    Serial.print('\t');
    Serial.print(Vac2_val);
    Serial.print("|| PWM:");
    Serial.print(output);
    Serial.print('\n');
}

void LCD_Display(){
    int fromTop = 15;
    int fromLeft = 10;
    int w = 320; // LCD: 320x170 resolution
    int h = 170;
    sprite.rotation=2;
    sprite.fillSprite( TFT_BLACK ); //Create each small colored area
    sprite.loadFont(NotoSansBold15);
    sprite.drawString("Spine board Controller V1.0", 80, 15);

    for (int i = 0; i < 7; i++) { 
        sprite.drawString(String( i + 1), 30 + 45 * i, 30);
        sprite.fillSmoothRoundRect(fromLeft + (i * 45), fromTop + 30, 35, 35, 6, gray, TFT_BLACK);
        sprite.drawSmoothArc(5 + (i * 45) + 25, fromTop  + 50, 12, 14, 45, 315, 0x21C9, gray);

    }

    for ( int i = 0; i < 7; i++ ) { 

        // sprite.fillSmoothRoundRect(fromLeft + (i * 40), fromTop + 40 + 30, 50, 50, 6, orange, TFT_BLACK);
        // sprite.drawSmoothArc(fromLeft + (i * 40) + 25, fromTop  + 40 + 60, 20, 22, 45, 315, 0x21C9, gray);
        sprite.drawSmoothArc(5 + (i * 45) + 25, fromTop  + 50 , 12, 14, 45, map(Pressure[ i ], 0, 15, 45, 315), yellow, gray);
        sprite.drawString(String(Pressure[ i ]), fromLeft + (i * 45) , fromTop + 80);

    }
    sprite.pushSprite(0,0);
}

void Set_Pressure(){
  Post_Sensors();
          Pre_Pump_ON();
          Pre_Valve_ON();
          PID_Control(Vac1_val, Pressure_1);

          if((Vac1_val)<= Pressure_1){
          MC33996.turn_pin_on(0);
          }
        
        if((Vac1_val)> Pressure_1 + offset){
          MC33996.turn_pin_off(0);
        }

        // if((Pressure[1])< Pressure_2){
        //   MC33996.turn_pin_on(1);
        // }

        // if((Pressure[1])> Pressure_2 + offset){
        //   MC33996.turn_pin_off(1);
        // }

        // if((Pressure[2])< Pressure_3){
        //   MC33996.turn_pin_on(2);
        // }

        // if((Pressure[2])> Pressure_3 + offset){
        //   MC33996.turn_pin_off(2);
        // }

        // if((Pressure[3])< Pressure_4){
        //   MC33996.turn_pin_on(3);
        // }     

        // if((Pressure[3])> Pressure_4 + offset){
        //   MC33996.turn_pin_off(3);
        // }
        // if((Pressure[4])< Pressure_5){
        //   MC33996.turn_pin_on(4);
        // }     

        // if((Pressure[4])> Pressure_5 + offset){
        //   MC33996.turn_pin_off(4);
        // }
}


void Maintain_Pressure(){
          data_A = Vac1_val - Vac2_val;
          PID_Control(Vac1_val, data_A);
         if((Vac1_val)>= data_A){
              Vac_Pump_ON();
              Pre_Valve_OFF();
              Vac_Valve_ON();
              MC33996.turn_pin_on(0);
            }
            if((Vac1_val)< data_A){
              Pre_Pump_ON();
              Pre_Valve_ON();
              Vac_Valve_OFF();
             MC33996.turn_pin_on(0);        
            }
            // if((Pressure[1])>= data_B){
            //   Vac_Pump_ON();
            //   Pre_Valve_OFF();
            //   Vac_Valve_ON();
            //   MC33996.turn_pin_on(1);
            // }
            // if((Pressure[1])< data_B){
            //   Pre_Pump_ON();
            //  Pre_Valve_ON();
            //   Vac_Valve_OFF();
            //   MC33996.turn_pin_on(1);        
            // }
            // if((Pressure[2])>= data_C){
            //   Vac_Pump_ON();
            //   Pre_Valve_OFF();
            //   Vac_Valve_ON();
            //   MC33996.turn_pin_on(2);
            // }
            // if((Pressure[2])< data_C){
            //   Pre_Pump_ON();
            //  Pre_Valve_ON();
            //   Vac_Valve_OFF();
            //   MC33996.turn_pin_on(2);        
            // }
            // if((Pressure[3])>= data_D){
            //   Vac_Pump_ON();
            //   Pre_Valve_OFF();
            //   Vac_Valve_ON();
            //   MC33996.turn_pin_on(3);
            // }
            // if((Pressure[3])< data_D){
            //   Pre_Pump_ON();
            //   Pre_Valve_ON();
            //   Vac_Valve_OFF();
            //   MC33996.turn_pin_on(3);       
            // }
            // if((Pressure[4])>= data_E){
            //   Vac_Pump_ON();
            //   Pre_Valve_OFF();
            //   Vac_Valve_ON();
            //   MC33996.turn_pin_on(4);
            // }
            // if((Pressure[4])< data_E){
            //   Pre_Pump_ON();
            //   Pre_Valve_ON();
            //   Vac_Valve_OFF();
            //   MC33996.turn_pin_on(4);       
            // }
}

void Maintain_Pressure_Normal(){
       float last_time = millis();
       while (millis() - last_time <= Vales_switch_time){
        Post_Sensors();
        Pre_Valve_ON();
        Vac_Valve_OFF();
        pressure_state_check();
        switch_state();
        if((Pressure[0])<= data_A){
          MC33996.turn_pin_on(0);          
        }

        if((Pressure[0]) > data_A){
          MC33996.turn_pin_off(0);          
        }

        if((Pressure[1])<= data_B){
         MC33996.turn_pin_on(1);         
        }
        if((Pressure[1]) > data_B){
          MC33996.turn_pin_off(1);          
        }

        if((Pressure[2])<= data_C){
          MC33996.turn_pin_on(2);          
        }

        if((Pressure[2]) > data_C){
          MC33996.turn_pin_off(2);          
        }

        if((Pressure[3])<= data_D){
         MC33996.turn_pin_on(3);
        }  
        if((Pressure[3]) > data_D){
          MC33996.turn_pin_off(3);   
       
        }
        if((Pressure[4])<= data_E){
         MC33996.turn_pin_on(4);
        }  
        if((Pressure[4]) > data_E){
          MC33996.turn_pin_off(4);
        }
        delay(50);
       }
       delay(100);
         last_time = millis();

         while( millis() - last_time <= Vales_switch_time)
         {
          pressure_state_check();
          switch_state();
          Post_Sensors();
          Pre_Valve_OFF();
          Vac_Valve_ON();
            if((Pressure[0])>= data_A){  
              MC33996.turn_pin_on(0);
            }

            if((Pressure[0])< data_A){
             MC33996.turn_pin_off(0);        
            }

            if((Pressure[1])>= data_B){
                
              MC33996.turn_pin_on(1);
            }

            if((Pressure[1])< data_B){
             MC33996.turn_pin_off(1);        
            }

            if((Pressure[2])>= data_C){         
              MC33996.turn_pin_on(2);
            }

            if((Pressure[2])< data_C){
             MC33996.turn_pin_off(2);        
            }

            if((Pressure[3])>= data_D){
              MC33996.turn_pin_on(3);
              
            }
            if((Pressure[3])< data_D){
             MC33996.turn_pin_off(3);        
            }
             if((Pressure[4])>= data_E){
              MC33996.turn_pin_on(4);
              
            }
            if((Pressure[4])< data_E){
             MC33996.turn_pin_off(4);        
            }
            delay(50);
         }    
         delay(100);
}

void Maintain_Pressure_Priotize(){
  while(fabs(Gap1)>Gap_Target){
      Target_Gap();
      Post_Sensors();
            if((Pressure[0])>= data_A){
              Vac_Pump_ON();
              Pre_Valve_OFF();
              Vac_Valve_ON();
              MC33996.turn_pin_on(0);
            }
            if((Pressure[0])< data_A){
              Pre_Pump_ON();
              Pre_Valve_ON();
              Vac_Valve_OFF();
             MC33996.turn_pin_on(0);        
            }
  }
            MC33996.turn_pin_off(0);

    while(fabs(Gap2)>Gap_Target){
      Target_Gap();
      Post_Sensors();
            if((Pressure[1])>= data_B){
              Vac_Pump_ON();
              Pre_Valve_OFF();
              Vac_Valve_ON();
              MC33996.turn_pin_on(1);
            }
            if((Pressure[1])< data_B){
              Pre_Pump_ON();
             Pre_Valve_ON();
              Vac_Valve_OFF();
              MC33996.turn_pin_on(1);        
            }
            
  }
            MC33996.turn_pin_off(1);

    while(fabs(Gap3)>Gap_Target){
      Target_Gap();
      Post_Sensors();
            if((Pressure[2])>= data_C){
              Vac_Pump_ON();
              Pre_Valve_OFF();
              Vac_Valve_ON();
              MC33996.turn_pin_on(2);
            }
            if((Pressure[2])< data_C){
              Pre_Pump_ON();
             Pre_Valve_ON();
              Vac_Valve_OFF();
              MC33996.turn_pin_on(2);        
            }
  }
            MC33996.turn_pin_off(2);
    while(fabs(Gap4)>Gap_Target){
      Target_Gap();
      Post_Sensors();
            if((Pressure[3])>= data_D){
              Vac_Pump_ON();
              Pre_Valve_OFF();
              Vac_Valve_ON();
              MC33996.turn_pin_on(3);
            }
            if((Pressure[3])< data_D){
              Pre_Pump_ON();
              Pre_Valve_ON();
              Vac_Valve_OFF();
              MC33996.turn_pin_on(3);       
            }
  }
              MC33996.turn_pin_off(3);
while(fabs(Gap5)>Gap_Target){
      Target_Gap();
      Post_Sensors();
            if((Pressure[4])>= data_E){
              Vac_Pump_ON();
              Pre_Valve_OFF();
              Vac_Valve_ON();
              MC33996.turn_pin_on(4);
            }
            if((Pressure[4])< data_E){
              Pre_Pump_ON();
              Pre_Valve_ON();
              Vac_Valve_OFF();
              MC33996.turn_pin_on(4);       
            }
  }
              MC33996.turn_pin_off(4);
  if((fabs(Gap1)<= Gap_Target)&&(fabs(Gap2)<=Gap_Target)&&(fabs(Gap3)<=Gap_Target)&&(fabs(Gap4)<=Gap_Target) &&(fabs(Gap5)<=Gap_Target)){
    Priority_state = 0;
  }
}

void Target_Gap(){                  // Refresh GAP data
  Gap1 = fabs(Pressure[0] - data_A);
  Gap2 = fabs(Pressure[1] - data_B);
  Gap3 = fabs(Pressure[2] - data_C);
  Gap4 = fabs(Pressure[3] - data_D);
  Gap5 = fabs(Pressure[4] - data_E);
  if((Gap1<Gap_Target) || (Gap2<Gap_Target) || (Gap3<Gap_Target) || (Gap4<Gap_Target) || (Gap5<Gap_Target)){
    Priority_state = 0;
  }
  else{
    Priority_state = 1;
  }
}

void Pro_test(){
    analogWrite(Air_Pro_PWM,4096);
    analogWrite(Vac_Pro_PWM,4096);
    delay(10000);
    analogWrite(Air_Pro_PWM,0);
    analogWrite(Vac_Pro_PWM,0);
}

void Solenoids_test(){
    for (int i = 0; i < 12; i++){ // 9 inflation-vavles
        MC33996.turn_pin_on(i);
        delay(300);
        MC33996.turn_pin_off(i);
        delay(300);
    }
}

void All_OFF(){
    MC33996.switch_all_off();
    analogWrite(Air_Pro_PWM,0);
    analogWrite(Vac_Pro_PWM,0);
    
}

void ALL_PIN_OFF(){
    MC33996.turn_pin_off(0);
    MC33996.turn_pin_off(1);
    MC33996.turn_pin_off(2);
    MC33996.turn_pin_off(3);
    MC33996.turn_pin_off(4);
}
void All_ON(){
    MC33996.switch_all_off();
    analogWrite(Air_Pro_PWM,4095);
    analogWrite(Vac_Pro_PWM,4095);
    
}

void pressure_state_check(){
          if(((Pressure[0])>= data_A - tolerance) && (Pressure[0])<= data_A + tolerance) {
          a=1;
        }

        if(((Pressure[1])>= data_B - tolerance) && (Pressure[1])<= data_B + tolerance) {
          b=1;
        }    

        if(((Pressure[2])>= data_C - tolerance) && (Pressure[2])<= data_C + tolerance) {
          c=1;
        }    
        if(((Pressure[3])>= data_D - tolerance) && (Pressure[3])<= data_D + tolerance) {
          d=1;
        }
        if(((Pressure[4])>= data_E - tolerance) && (Pressure[4])<= data_E + tolerance) {
          e=1;
        }
}
void switch_state(){        
/////////////////////////////////////////////////////////////////////////////////////////////////////         
// imideatly switches to other state if the target pressure been reach
//(Done because previous implementation of switch cond after 6 sec loop would give inaccurate results)
///////////////////////////////////////////////////////////////////////////////////////////////////

          if((a == 1)&& (b==1)&&(c==1)&&(d==1)&&(e==1)){
          state = 1;
        }
}

void Vac_Read(){
    int V1 = analogRead(Vac1);
    float Vg1 = (V1 * 0.00262 * 0.2146 - 0.92) * 18.95426;
    Vac1_val  = Vg1;
    int V2 = analogRead(Vac2);
    float Vg2 = (V2 * 0.00265 * 0.2146 - 0.92 ) * 18.95426;
    Vac2_val  = Vg2;
}

void PID_Control(float current_pressure, float setpoint){
Setpoint = setpoint;
Input = current_pressure;
myPID.Compute();
output = Output;
analogWrite(Air_Pro_PWM,output);
}