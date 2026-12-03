// ESP32 + 3x A4988 + 3x Nema17: управление через Serial Monitor
// + AS/RS: put / get / what для ячеек 1..5
// + множители скорости (ось 1 +25%, оси 2,3 +10%) при всех перемещениях
// + ось 1 включена постоянно в последовательностях, оси 2/3 — взаимоисключающие

#include <Arduino.h>

// ---------- Пины ----------
const int NUM_MOTORS = 3;
const int STEP_PIN[NUM_MOTORS] = {16, 18, 21};
const int DIR_PIN[NUM_MOTORS]  = {17, 19, 22};
const int EN_PIN[NUM_MOTORS]   = {23, 25, 26};

// ---------- Базовая скорость (шагов в секунду, до множителя) ----------
const long DEFAULT_SPEED = 2500;
const long MIN_SPEED = 10;
const long MAX_SPEED = 4000;

// ---------- Множители скорости (применяются при ВСЕХ перемещениях) ----------
// motor 0 -> ось 1 (+25%), motor 1 -> ось 2 (+10%), motor 2 -> ось 3 (+10%)
const float speedMultiplier[NUM_MOTORS] = {0.75f, 1.25f, 1.1f};

// ---------- Состояние моторов ----------
bool motorEnabled[NUM_MOTORS];
long stepsLeft[NUM_MOTORS];
unsigned long stepIntervalUs[NUM_MOTORS];   // базовый интервал (мкс)
unsigned long lastStepUs[NUM_MOTORS];
bool wasMoving[NUM_MOTORS];

String inputLine;

// ---------- Ячейки ----------
const int NUM_CELLS = 5;
String cellContent[NUM_CELLS];              // "" = пусто

// ---------- Последовательности ----------
struct SeqStep {
  char cmd;       // 'E' = on, 'D' = off, 'M' = move
  uint8_t motor;  // 0..2
  long value;     // шаги для 'M'
};

// ===== PUT: ось 1 включена весь цикл; оси 2 и 3 не пересекаются =====
const SeqStep PUT1[] = {
  {'E',0,0},
  {'E',1,0},{'M',1,-9500},{'D',1,0},
  {'M',0,3000},
  {'E',2,0},{'M',2,31000},{'D',2,0},
  {'M',0,-1500},
  {'E',2,0},{'M',2,-31000},{'D',2,0},
  {'M',0,-1500},
  {'E',1,0},{'M',1,9500},{'D',1,0},
  {'D',0,0}
};
const SeqStep PUT2[] = {
  {'E',0,0},
  {'E',1,0},{'M',1,-27000},{'D',1,0},
  {'M',0,3000},
  {'E',2,0},{'M',2,31000},{'D',2,0},
  {'M',0,-1500},
  {'E',2,0},{'M',2,-31000},{'D',2,0},
  {'M',0,-1500},
  {'E',1,0},{'M',1,27000},{'D',1,0},
  {'D',0,0}
};
const SeqStep PUT3[] = {
  {'E',0,0},
  {'E',1,0},{'M',1,-9500},{'D',1,0},
  {'M',0,15000},
  {'E',2,0},{'M',2,31000},{'D',2,0},
  {'M',0,-1500},
  {'E',2,0},{'M',2,-31000},{'D',2,0},
  {'M',0,-13500},
  {'E',1,0},{'M',1,9500},{'D',1,0},
  {'D',0,0}
};
const SeqStep PUT4[] = {
  {'E',0,0},
  {'E',1,0},{'M',1,-21000},{'D',1,0},
  {'M',0,15000},
  {'E',2,0},{'M',2,31000},{'D',2,0},
  {'M',0,-1500},
  {'E',2,0},{'M',2,-31000},{'D',2,0},
  {'M',0,-13500},
  {'E',1,0},{'M',1,21000},{'D',1,0},
  {'D',0,0}
};
const SeqStep PUT5[] = {
  {'E',0,0},
  {'E',1,0},{'M',1,-33000},{'D',1,0},
  {'M',0,15000},
  {'E',2,0},{'M',2,31000},{'D',2,0},
  {'M',0,-1500},
  {'E',2,0},{'M',2,-31000},{'D',2,0},
  {'M',0,-13500},
  {'E',1,0},{'M',1,33000},{'D',1,0},
  {'D',0,0}
};

// ===== GET =====
const SeqStep GET1[] = {
  {'E',0,0},
  {'E',1,0},{'M',1,-9500},{'D',1,0},
  {'M',0,1500},
  {'E',2,0},{'M',2,31000},{'D',2,0},
  {'M',0,1500},
  {'E',2,0},{'M',2,-31000},{'D',2,0},
  {'M',0,-3000},
  {'E',1,0},{'M',1,9500},{'D',1,0},
  {'D',0,0}
};
const SeqStep GET2[] = {
  {'E',0,0},
  {'E',1,0},{'M',1,-27000},{'D',1,0},
  {'M',0,1500},
  {'E',2,0},{'M',2,31000},{'D',2,0},
  {'M',0,1500},
  {'E',2,0},{'M',2,-31000},{'D',2,0},
  {'M',0,-3000},
  {'E',1,0},{'M',1,27000},{'D',1,0},
  {'D',0,0}
};
const SeqStep GET3[] = {
  {'E',0,0},
  {'E',1,0},{'M',1,-9500},{'D',1,0},
  {'M',0,13500},
  {'E',2,0},{'M',2,31000},{'D',2,0},
  {'M',0,1500},
  {'E',2,0},{'M',2,-31000},{'D',2,0},
  {'M',0,-15000},
  {'E',1,0},{'M',1,9500},{'D',1,0},
  {'D',0,0}
};
const SeqStep GET4[] = {
  {'E',0,0},
  {'E',1,0},{'M',1,-21000},{'D',1,0},
  {'M',0,13500},
  {'E',2,0},{'M',2,31000},{'D',2,0},
  {'M',0,1500},
  {'E',2,0},{'M',2,-31000},{'D',2,0},
  {'M',0,-15000},
  {'E',1,0},{'M',1,21000},{'D',1,0},
  {'D',0,0}
};
const SeqStep GET5[] = {
  {'E',0,0},
  {'E',1,0},{'M',1,-33000},{'D',1,0},
  {'M',0,13500},
  {'E',2,0},{'M',2,31000},{'D',2,0},
  {'M',0,1500},
  {'E',2,0},{'M',2,-31000},{'D',2,0},
  {'M',0,-15000},
  {'E',1,0},{'M',1,33000},{'D',1,0},
  {'D',0,0}
};

// ---------- Состояние последовательности ----------
const SeqStep* activeSeq = nullptr;
uint8_t activeSeqLen = 0;
uint8_t activeSeqIdx = 0;
int8_t  activeSeqMotor = -1;
bool    seqWaiting = false;
bool    seqActive  = false;
char    seqType    = 0;        // 'p' или 'g'
uint8_t seqCellNum = 0;
String  seqItemName;

// ---------- Печать ----------
void printHelp() {
  Serial.println();
  Serial.println("Команды (моторы 1..3, all = все):");
  Serial.println("  on N|all           - включить мотор");
  Serial.println("  off N|all          - отключить мотор");
  Serial.println("  move N шаги        - провернуть на шаги (минус = назад)");
  Serial.println("  speed N шаг/с      - БАЗОВАЯ скорость (к ней применяется множитель)");
  Serial.println("  stop [N|all]       - остановить движение / прервать последовательность");
  Serial.println("  status             - состояние моторов и ячеек");
  Serial.println("  put N название     - положить предмет в ячейку 1..5");
  Serial.println("  get N              - достать предмет из ячейки 1..5");
  Serial.println("  what N             - что лежит в ячейке 1..5");
  Serial.println("  help               - справка");
  Serial.println("Пример: put 1 Phone ; get 1 ; what 1");
  Serial.println();
}

void printStatus() {
  if (seqActive) {
    uint8_t shown = (activeSeqIdx < activeSeqLen) ? activeSeqIdx + 1 : activeSeqLen;
    Serial.printf("Последовательность %s (шаг %u/%u):\n",
                  seqType == 'p' ? "PUT" : "GET", shown, activeSeqLen);
  }
  for (int i = 0; i < NUM_MOTORS; i++) {
    float base = 1000000.0f / (float)stepIntervalUs[i];
    float eff  = base * speedMultiplier[i];
    Serial.printf("Мотор %d: %s, шагов осталось: %ld, скорость: %.0f -> %.0f шаг/с\n",
                  i + 1,
                  motorEnabled[i] ? "включён" : "отключён",
                  stepsLeft[i], base, eff);
  }
  for (int i = 0; i < NUM_CELLS; i++) {
    Serial.printf("Ячейка %d: %s\n", i + 1,
                  cellContent[i].length() ? cellContent[i].c_str() : "пусто");
  }
}

// ---------- Утилиты ----------
bool isNumber(const String &s) {
  if (s.length() == 0) return false;
  int start = (s[0] == '-' || s[0] == '+') ? 1 : 0;
  if (start == (int)s.length()) return false;
  for (int i = start; i < (int)s.length(); i++) if (!isDigit(s[i])) return false;
  return true;
}

bool parseMotor(const String &token, int &first, int &last) {
  if (token == "all") { first = 0; last = NUM_MOTORS - 1; return true; }
  int n = token.toInt();
  if (n >= 1 && n <= NUM_MOTORS) { first = last = n - 1; return true; }
  return false;
}

void splitFirst(const String &s, String &first, String &rest) {
  int sp = s.indexOf(' ');
  if (sp < 0) { first = s; rest = ""; }
  else { first = s.substring(0, sp); rest = s.substring(sp + 1); rest.trim(); }
}

// ---------- Моторы ----------
void enableMotor(int i) {
  digitalWrite(EN_PIN[i], LOW);
  motorEnabled[i] = true;
}
void disableMotor(int i) {
  stepsLeft[i] = 0;
  digitalWrite(EN_PIN[i], HIGH);
  motorEnabled[i] = false;
  wasMoving[i] = false;
}

// ---------- Последовательности ----------
void startSequence(const SeqStep* seq, uint8_t len, char type, uint8_t cell, const String &name) {
  for (int i = 0; i < NUM_MOTORS; i++) {
    if (stepsLeft[i] > 0) {
      Serial.printf("Мотор %d ещё движется. Дождитесь или stop.\n", i + 1);
      return;
    }
  }
  for (int i = 0; i < NUM_MOTORS; i++) disableMotor(i);

  activeSeq = seq;
  activeSeqLen = len;
  activeSeqIdx = 0;
  activeSeqMotor = -1;
  seqWaiting = false;
  seqActive = true;
  seqType = type;
  seqCellNum = cell;
  seqItemName = name;

  Serial.printf("Последовательность %s для ячейки %d запущена (%u шагов).\n",
                type == 'p' ? "PUT" : "GET", cell, len);
}

void abortSequence() {
  if (!seqActive) return;
  seqActive = false;
  activeSeqMotor = -1;
  seqWaiting = false;
  for (int i = 0; i < NUM_MOTORS; i++) disableMotor(i);
  Serial.println("Последовательность прервана, все моторы отключены.");
}

void finishSequence() {
  seqActive = false;
  activeSeqMotor = -1;
  seqWaiting = false;
  for (int i = 0; i < NUM_MOTORS; i++) disableMotor(i);

  if (seqType == 'p') {
    cellContent[seqCellNum - 1] = seqItemName;
    Serial.printf("%s was put in the cell %d\n",
                  seqItemName.c_str(), seqCellNum);
  } else if (seqType == 'g') {
    cellContent[seqCellNum - 1] = "";
    Serial.printf("%s was taken from the cell %d\n",
                  seqItemName.c_str(), seqCellNum);
  }
  Serial.println("Последовательность завершена. Все моторы отключены.");
  seqType = 0;
  seqCellNum = 0;
  seqItemName = "";
}

void runSequence() {
  if (!seqActive) return;

  if (seqWaiting) {
    if (activeSeqMotor >= 0 && stepsLeft[activeSeqMotor] > 0) return;
    if (activeSeqMotor >= 0) wasMoving[activeSeqMotor] = false;
    seqWaiting = false;
    activeSeqMotor = -1;
    activeSeqIdx++;
  }
  if (activeSeqIdx >= activeSeqLen) { finishSequence(); return; }

  const SeqStep &s = activeSeq[activeSeqIdx];
  switch (s.cmd) {
    case 'E':
      enableMotor(s.motor);
      Serial.printf("Мотор %d: включён\n", s.motor + 1);
      activeSeqIdx++;
      break;
    case 'D':
      disableMotor(s.motor);
      Serial.printf("Мотор %d: отключён\n", s.motor + 1);
      activeSeqIdx++;
      break;
    case 'M': {
      if (!motorEnabled[s.motor]) enableMotor(s.motor);
      digitalWrite(DIR_PIN[s.motor], s.value > 0 ? HIGH : LOW);
      long mag = (s.value > 0) ? s.value : -s.value;
      stepsLeft[s.motor] = mag;
      lastStepUs[s.motor] = micros();
      wasMoving[s.motor] = true;
      activeSeqMotor = s.motor;
      seqWaiting = true;
      Serial.printf("Мотор %d: %ld шагов %s\n", s.motor + 1, mag,
                    s.value > 0 ? "вперёд" : "назад");
      break;
    }
  }
}

// ---------- Разбор команд ----------
void handleCommand(String line) {
  String trimmed = line;
  trimmed.trim();
  if (trimmed.length() == 0) return;

  String lower = trimmed;
  lower.toLowerCase();

  String cmd, rest;
  splitFirst(lower, cmd, rest);

  if (seqActive && cmd != "stop" && cmd != "status" && cmd != "help") {
    Serial.println("Идёт последовательность. Разрешены: stop, status, help.");
    return;
  }

  if (cmd == "help")   { printHelp();   return; }
  if (cmd == "status") { printStatus(); return; }

  // ---- put <cell> <Name> ----
  if (cmd == "put") {
    int p = 3; // strlen("put")
    while (p < (int)trimmed.length() && trimmed[p] == ' ') p++;
    int cellStart = p;
    while (p < (int)trimmed.length() && trimmed[p] != ' ') p++;
    String cellStr = lower.substring(cellStart, p);
    while (p < (int)trimmed.length() && trimmed[p] == ' ') p++;
    String name = trimmed.substring(p);   // оригинальный регистр!
    name.trim();

    if (!isNumber(cellStr) || name.length() == 0) {
      Serial.println("Ошибка. Пример: put 1 Phone");
      return;
    }
    int cell = cellStr.toInt();
    if (cell < 1 || cell > NUM_CELLS) {
      Serial.printf("Ошибка: номер ячейки 1..%d.\n", NUM_CELLS);
      return;
    }
    if (cellContent[cell - 1].length() > 0) {
      Serial.printf("Ячейка %d уже занята: %s\n", cell, cellContent[cell - 1].c_str());
      return;
    }
    const SeqStep* seq = nullptr; uint8_t len = 0;
    switch (cell) {
      case 1: seq = PUT1; len = sizeof(PUT1)/sizeof(PUT1[0]); break;
      case 2: seq = PUT2; len = sizeof(PUT2)/sizeof(PUT2[0]); break;
      case 3: seq = PUT3; len = sizeof(PUT3)/sizeof(PUT3[0]); break;
      case 4: seq = PUT4; len = sizeof(PUT4)/sizeof(PUT4[0]); break;
      case 5: seq = PUT5; len = sizeof(PUT5)/sizeof(PUT5[0]); break;
    }
    startSequence(seq, len, 'p', cell, name);
    return;
  }

  // ---- get <cell> ----
  if (cmd == "get") {
    String cellStr, extra;
    splitFirst(rest, cellStr, extra);
    if (!isNumber(cellStr)) { Serial.println("Ошибка. Пример: get 1"); return; }
    int cell = cellStr.toInt();
    if (cell < 1 || cell > NUM_CELLS) {
      Serial.printf("Ошибка: номер ячейки 1..%d.\n", NUM_CELLS);
      return;
    }
    if (cellContent[cell - 1].length() == 0) {
      Serial.printf("Ячейка %d пуста, нечего доставать.\n", cell);
      return;
    }
    const SeqStep* seq = nullptr; uint8_t len = 0;
    switch (cell) {
      case 1: seq = GET1; len = sizeof(GET1)/sizeof(GET1[0]); break;
      case 2: seq = GET2; len = sizeof(GET2)/sizeof(GET2[0]); break;
      case 3: seq = GET3; len = sizeof(GET3)/sizeof(GET3[0]); break;
      case 4: seq = GET4; len = sizeof(GET4)/sizeof(GET4[0]); break;
      case 5: seq = GET5; len = sizeof(GET5)/sizeof(GET5[0]); break;
    }
    startSequence(seq, len, 'g', cell, cellContent[cell - 1]);
    return;
  }

  // ---- what <cell> ----
  if (cmd == "what") {
    String cellStr, extra;
    splitFirst(rest, cellStr, extra);
    if (!isNumber(cellStr)) { Serial.println("Ошибка. Пример: what 1"); return; }
    int cell = cellStr.toInt();
    if (cell < 1 || cell > NUM_CELLS) {
      Serial.printf("Ошибка: номер ячейки 1..%d.\n", NUM_CELLS);
      return;
    }
    if (cellContent[cell - 1].length() == 0) {
      Serial.printf("Cell %d: nothing\n", cell);
    } else {
      Serial.printf("Cell %d: %s\n", cell, cellContent[cell - 1].c_str());
    }
    return;
  }

  // ---- on / off ----
  if (cmd == "on" || cmd == "off") {
    String mStr, extra;
    splitFirst(rest, mStr, extra);
    int first, last;
    if (!parseMotor(mStr, first, last)) {
      Serial.printf("Ошибка: укажите мотор 1..%d или all.\n", NUM_MOTORS);
      return;
    }
    for (int i = first; i <= last; i++) {
      if (cmd == "on") enableMotor(i); else disableMotor(i);
      Serial.printf("Мотор %d: %s\n", i + 1, cmd == "on" ? "включён" : "отключён");
    }
    return;
  }

  // ---- stop ----
  if (cmd == "stop") {
    if (seqActive) { abortSequence(); return; }
    String mStr, extra;
    splitFirst(rest, mStr, extra);
    int first, last;
    if (mStr.length() == 0) { first = 0; last = NUM_MOTORS - 1; }
    else if (!parseMotor(mStr, first, last)) {
      Serial.printf("Ошибка: укажите мотор 1..%d или all.\n", NUM_MOTORS);
      return;
    }
    for (int i = first; i <= last; i++) {
      stepsLeft[i] = 0;
      Serial.printf("Мотор %d: остановлен\n", i + 1);
    }
    return;
  }

  // ---- speed N V ----
  if (cmd == "speed") {
    String mStr, vStr, extra;
    splitFirst(rest, mStr, extra);
    splitFirst(extra, vStr, extra);
    int first, last;
    if (!parseMotor(mStr, first, last) || !isNumber(vStr)) {
      Serial.println("Ошибка. Пример: speed 1 800"); return;
    }
    long v = constrain(vStr.toInt(), MIN_SPEED, MAX_SPEED);
    for (int i = first; i <= last; i++) {
      stepIntervalUs[i] = 1000000UL / v;
      Serial.printf("Мотор %d: базовая %ld шаг/с (эфф. %.0f шаг/с)\n",
                    i + 1, v, v * speedMultiplier[i]);
    }
    return;
  }

  // ---- move N S ----
  if (cmd == "move") {
    String mStr, sStr, extra;
    splitFirst(rest, mStr, extra);
    splitFirst(extra, sStr, extra);
    int first, last;
    if (!parseMotor(mStr, first, last) || !isNumber(sStr)) {
      Serial.println("Ошибка. Пример: move 1 3200"); return;
    }
    long steps = sStr.toInt();
    if (steps == 0) { Serial.println("Ошибка: шаги != 0."); return; }
    for (int i = first; i <= last; i++) {
      if (!motorEnabled[i]) {
        Serial.printf("Мотор %d отключён. Сначала: on %d\n", i + 1, i + 1);
        continue;
      }
      if (stepsLeft[i] > 0) {
        Serial.printf("Мотор %d ещё движется. Сначала: stop %d\n", i + 1, i + 1);
        continue;
      }
      digitalWrite(DIR_PIN[i], steps > 0 ? HIGH : LOW);
      stepsLeft[i] = abs(steps);
      lastStepUs[i] = micros();
      wasMoving[i] = true;
      Serial.printf("Мотор %d: %ld шагов %s\n", i + 1, abs(steps),
                    steps > 0 ? "вперёд" : "назад");
    }
    return;
  }

  Serial.println("Неизвестная команда. Введите help.");
}

// ---------- Serial и моторы ----------
void readSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (inputLine.length() > 0) { handleCommand(inputLine); inputLine = ""; }
    } else inputLine += c;
  }
}

void runMotors() {
  unsigned long now = micros();
  for (int i = 0; i < NUM_MOTORS; i++) {
    if (stepsLeft[i] > 0) {
      unsigned long interval = (unsigned long)((float)stepIntervalUs[i] / speedMultiplier[i]);
      if (interval < 20) interval = 20;
      if (now - lastStepUs[i] >= interval) {
        digitalWrite(STEP_PIN[i], HIGH);
        delayMicroseconds(3);
        digitalWrite(STEP_PIN[i], LOW);
        lastStepUs[i] = now;
        stepsLeft[i]--;
      }
    } else if (wasMoving[i]) {
      wasMoving[i] = false;
      if (!(seqActive && activeSeqMotor == i)) {
        Serial.printf("Мотор %d: готово\n", i + 1);
      }
    }
  }
}

void setup() {
  Serial.begin(115200);
  for (int i = 0; i < NUM_MOTORS; i++) {
    pinMode(STEP_PIN[i], OUTPUT);
    pinMode(DIR_PIN[i], OUTPUT);
    pinMode(EN_PIN[i], OUTPUT);
    digitalWrite(STEP_PIN[i], LOW);
    digitalWrite(DIR_PIN[i], LOW);
    disableMotor(i);
    stepIntervalUs[i] = 1000000UL / DEFAULT_SPEED;
    stepsLeft[i] = 0;
    wasMoving[i] = false;
  }
  for (int i = 0; i < NUM_CELLS; i++) cellContent[i] = "";
  delay(500);
  Serial.println("Управление шаговыми моторами готово (AS/RS).");
  printHelp();
}

void loop() {
  readSerial();
  runMotors();
  runSequence();
}