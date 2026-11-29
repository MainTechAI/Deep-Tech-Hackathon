// Seven Nation Army riff on buzzer - play by button or Serial key 'p'
// Buzzer: long leg -> resistor 100-220 Ohm -> D4, short leg -> GND
// Button (optional): one leg -> D5, other leg -> GND

const int BUZZER = 4;
const int BUTTON = 5;

// false = active buzzer (one tone, rhythm only), true = passive (real notes)
const bool BUZZER_PASSIVE = true;

// --- НАСТРОЙКИ СКОРОСТИ И ПАУЗ ---
const float SPEED_FACTOR = 1.3;        // КОЭФФИЦИЕНТ СКОРОСТИ: чем больше число, тем МЕДЛЕННЕЕ играет мелодия
const int PAUSE_BETWEEN_RIFFS = 2000;  // ПАУЗА ПОСЛЕ РИФА: задержка в миллисекундах перед повтором

#define NOTE_B3  247
#define NOTE_C4  262
#define NOTE_D4  294
#define NOTE_E4  330
#define NOTE_G4  392
#define REST    0

// Мелодия Seven Nation Army
const int riffNotes[] = {
  NOTE_E4, NOTE_E4, NOTE_G4, NOTE_E4, REST, NOTE_D4, NOTE_C4, NOTE_B3, REST,
  NOTE_E4, NOTE_E4, NOTE_G4, NOTE_E4, REST, NOTE_D4, NOTE_C4, NOTE_D4, NOTE_C4, NOTE_B3
};

// Длительности в миллисекундах
const int riffDurations[] = {
  350, 175, 175, 175, 50, 175, 350, 350, 200,
  350, 175, 175, 175, 50, 175, 175, 175, 175, 550
};

const int RIFF_LEN = sizeof(riffNotes) / sizeof(riffNotes[0]);

void playNote(int freq, int ms) {
  // Умножаем длительность на коэффициент скорости
  int adjustedMs = ms * SPEED_FACTOR; 
  
  if (freq == REST) { delay(adjustedMs); return; }
  if (BUZZER_PASSIVE) {
    tone(BUZZER, freq, adjustedMs * 0.85);
    delay(adjustedMs);
  } else {
    digitalWrite(BUZZER, HIGH);
    delay(adjustedMs * 0.8);
    digitalWrite(BUZZER, LOW);
    delay(adjustedMs * 0.2);
  }
}

void playRiff() {
  for (int i = 0; i < RIFF_LEN; i++) playNote(riffNotes[i], riffDurations[i]);
  noTone(BUZZER);
  digitalWrite(BUZZER, LOW);
  
  // Пауза после завершения всего риффа
  delay(PAUSE_BETWEEN_RIFFS);
}

void setup() {
  pinMode(BUZZER, OUTPUT);
  pinMode(BUTTON, INPUT_PULLUP);   // pressed = LOW
  Serial.begin(115200);
  delay(1000);
  Serial.println("Press the button or type p + Enter");
}

void loop() {
  if (digitalRead(BUTTON) == LOW) {   // button pressed
    delay(30);                         // debounce
    if (digitalRead(BUTTON) == LOW) {
      playRiff();
      while (digitalRead(BUTTON) == LOW) {}   // wait for release
    }
  }

  while (Serial.available()) {
    char c = tolower(Serial.read());
    if (c == 'p') playRiff();
  }
}
