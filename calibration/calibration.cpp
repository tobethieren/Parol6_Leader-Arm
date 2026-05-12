#include <Arduino.h>

struct JointCalibration {
  int rawMin;
  int rawMax;
  float angleMinDeg;
  float angleMaxDeg;
};

struct AxisConfig {
  const char* label;
  uint8_t pin;

  const char* instructionA;
  const char* instructionB;

  float angleA;
  float angleB;
};

// =============================
// PINNEN
// =============================
const uint8_t PotBase     = A2;
const uint8_t PotShoulder = A3;
const uint8_t PotElbow    = A4;
const uint8_t PotUlna     = A5;
const uint8_t PotWrist    = A6;
const uint8_t PotFingers  = A7;

// =============================
// VASTE HOEKEN PER AS
// =============================
// Belangrijk:
// - Je neemt per as altijd 2 echte mechanische posities op.
// - De code zet daarna automatisch de laagste raw in rawMin
//   en de hoogste raw in rawMax.
// - De juiste hoek wordt daar automatisch aan gekoppeld.
// - Daardoor werkt dit ook als een potentiometer omgekeerd zit.
AxisConfig axes[] = {
  {
    "BaseCal",
    PotBase,
    "Draai de basis (as 1) volledig met de klok mee en druk Enter.",
    "Draai de basis (as 1) volledig tegen de klok in en druk Enter.",
    -240.0f,
     60.0f
  },
  {
    "ShoulderCal",
    PotShoulder,
    "Zet de schouder (as 2) volledig naar achter en druk Enter.",
    "Draai de schouder (as 2) volledig naar voren en druk Enter.",
      0.0f,
    145.0f
  },
  {
    "ElbowCal",
    PotElbow,
    "Draai de elleboog (as 3) volledig naar voren en druk Enter.",
    "Draai de elleboog (as 3) volledig naar achter en druk Enter.",
      0.0f,
    250.0f
  },
  {
    "UlnaCal",
    PotUlna,
    "Draai de ulna (as 4) met de klok mee en druk Enter.",
    "Draai de ulna (as 4) volledig tegen de klok in en druk Enter.",
    -195.0f,
     105.0f
  },
  {
    "WristCal",
    PotWrist,
    "Draai de pols (as 5) naar boven en druk Enter.",
    "Draai de pols (as 5) naar onder en druk Enter.",
    -150.0f,
     150.0f
  },
  {
    "FingersCal",
    PotFingers,
    "Draai de vingers (as 6) met de klok mee en druk Enter.",
    "Draai de vingers (as 6) volledig tegen de klok in en druk Enter.",
    -150.0f,
     150.0f
  }
};

const uint8_t AXIS_COUNT = sizeof(axes) / sizeof(axes[0]);
JointCalibration results[AXIS_COUNT];

void flushSerialInput() {
  while (Serial.available() > 0) {
    Serial.read();
  }
}

void waitForEnter() {
  while (true) {
    while (Serial.available() > 0) {
      char c = Serial.read();
      if (c == '\n' || c == '\r') {
        delay(50);
        flushSerialInput();
        return;
      }
    }
  }
}

// Kleine gemiddelde meting rond 1 vaste positie.
// Dit is NIET het gemiddelde tussen de 2 calibratiepunten.
// Dit dient alleen om ruis op 1 opgenomen positie te verminderen.
int readStableRaw(uint8_t pin, int samples = 20) {
  long sum = 0;
  for (int i = 0; i < samples; i++) {
    sum += analogRead(pin);
    delay(2);
  }
  return (int)(sum / samples);
}

void calibrateAxis(uint8_t index) {
  AxisConfig &a = axes[index];

  Serial.println();
  Serial.println("======================================");
  Serial.print("Kalibratie van ");
  Serial.println(a.label);
  Serial.println("======================================");

  Serial.println("Druk Enter om te starten.");
  waitForEnter();

  Serial.println(a.instructionA);
  waitForEnter();
  delay(200);
  int rawA = readStableRaw(a.pin);

  Serial.print("Opgenomen waarde = ");
  Serial.println(rawA);

  Serial.println();
  Serial.println(a.instructionB);
  waitForEnter();
  delay(200);
  int rawB = readStableRaw(a.pin);

  Serial.print("Opgenomen waarde = ");
  Serial.println(rawB);

  // Zorg dat de calibrationstruct altijd elektrisch correct staat:
  // rawMin < rawMax, en de juiste hoek hoort mee bij die raw.
  if (rawA <= rawB) {
    results[index].rawMin = rawA;
    results[index].rawMax = rawB;
    results[index].angleMinDeg = a.angleA;
    results[index].angleMaxDeg = a.angleB;
  } else {
    results[index].rawMin = rawB;
    results[index].rawMax = rawA;
    results[index].angleMinDeg = a.angleB;
    results[index].angleMaxDeg = a.angleA;
  }

  Serial.println();
  Serial.println("Klaar.");
  Serial.print("Resultaat: {");
  Serial.print(results[index].rawMin);
  Serial.print(", ");
  Serial.print(results[index].rawMax);
  Serial.print(", ");
  Serial.print(results[index].angleMinDeg, 2);
  Serial.print("f, ");
  Serial.print(results[index].angleMaxDeg, 2);
  Serial.println("f}");
}

void printCalibrationText() {
  Serial.println();
  Serial.println("======================================");
  Serial.println("KOPIEER DEZE CALIBRATIE");
  Serial.println("======================================");

  for (uint8_t i = 0; i < AXIS_COUNT; i++) {
    Serial.print("JointCalibration ");
    Serial.print(axes[i].label);

    int spaces = 13 - strlen(axes[i].label);
    if (spaces < 1) spaces = 1;
    for (int s = 0; s < spaces; s++) {
      Serial.print(" ");
    }

    Serial.print("= {");
    Serial.print(results[i].rawMin);
    Serial.print(", ");
    Serial.print(results[i].rawMax);
    Serial.print(", ");
    Serial.print(results[i].angleMinDeg, 2);
    Serial.print("f, ");
    Serial.print(results[i].angleMaxDeg, 2);
    Serial.println("f};");
  }

  Serial.println("======================================");
  Serial.println("Einde calibratie.");
}

void setup() {
  Serial.begin(115200);
  delay(1500);

  Serial.println();
  Serial.println("INTERACTIEVE 6-ASSEN CALIBRATIE");
  Serial.println("Open de Serial Monitor op 115200 baud.");
  Serial.println("Line ending moet op 'Newline' of 'Both NL & CR' staan.");
  Serial.println();
  Serial.println("Per as:");
  Serial.println("1. Druk Enter om te starten");
  Serial.println("2. Zet de as in de eerste gevraagde positie en druk Enter");
  Serial.println("3. Zet de as in de tweede gevraagde positie en druk Enter");
  for (uint8_t i = 0; i < AXIS_COUNT; i++) {
    calibrateAxis(i);
  }

  printCalibrationText();
}

void loop() {
}