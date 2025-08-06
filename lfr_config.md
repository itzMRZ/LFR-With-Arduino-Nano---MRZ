int sensorPins[] = {A0, A1, A2, A3, A4, A5};
    int sensorValues[6];
    int tg=400;  // Try lower threshold first
    void setup() {

      Serial.begin(9600);
      for (int i = 0; i < 6; i++) {
        pinMode(sensorPins[i], INPUT);
      }
    }

    void loop() {
      // First, read and display raw analog values
      Serial.print("Raw: ");
      for (int i = 0; i < 6; i++) {
        int rawValue = analogRead(sensorPins[i]);
        Serial.print(rawValue);
        Serial.print(" ");
      }
      Serial.print("| Digital: ");

      // Then convert to digital
      for (int i = 0; i < 6; i++) {
        sensorValues[i] = analogRead(sensorPins[i]);
        if(sensorValues[i]<tg){
          sensorValues[i] = 1;  // BLACK line detected
        }
        else{
          sensorValues[i] = 0;  // WHITE surface (no line)
        }
        Serial.print(sensorValues[i]);
        Serial.print(" ");
      }
      Serial.print("| Threshold: ");
      Serial.println(tg);
      delay(500);
    }