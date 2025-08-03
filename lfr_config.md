int sensorPins[] = {A0, A1, A2, A3, A4, A5};
    int sensorValues[6];
    int tg=500;
    void setup() {

      Serial.begin(9600);
      for (int i = 0; i < 6; i++) {
        pinMode(sensorPins[i], INPUT);
      }
    }

    void loop() {
      for (int i = 0; i < 6; i++) {
        sensorValues[i] = analogRead(sensorPins[i]);
        if(sensorValues[i]<tg){
          sensorValues[i] = 0;
        }
        else{
          sensorValues[i] = 1;
        }
      }

      // Print sensor values for debugging
      for (int i = 0; i < 6; i++) {
        Serial.print(sensorValues[i]);
        Serial.print(" ");
      }
      Serial.println();
      delay(100);
    }