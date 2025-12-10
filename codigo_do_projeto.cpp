#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <DHT.h>
#include <EEPROM.h>

// ===== CONFIG =====
LiquidCrystal_I2C lcd(0x27, 16, 2); // ajuste para 0x3F se necessário

const int trigPin = 8;
const int echoPin = 9;
const int dhtPin  = 7;
const int buzzerPin = 6;

#define DHTTYPE DHT11
DHT dht(dhtPin, DHTTYPE);

const float DIST_THRESHOLD_CM = 50.0; // limite proximidade
const float TEMP_THRESHOLD = 30.0;    // limite temperatura (°C)

float emaDistance = -1.0;              // valor suavizado da distância
const float EMA_ALPHA = 0.30;          // fator EMA (0..1)
const int REQUIRED_CONSECUTIVE = 2;    // leituras consecutivas para confirmar presença

const unsigned long DISPLAY_INTERVAL = 800; // ms entre atualizações LCD
unsigned long lastDisplayUpdate = 0;

// EEPROM: endereço 0 guarda índice de escrita (0..N-1); histórico a partir do endereço 1
const int EEPROM_INDEX_ADDR = 0;
const int EEPROM_HISTORY_START = 1;
const int EEPROM_CAPACITY = EEPROM.length() - EEPROM_HISTORY_START; // capacidade máxima circular

// tipos de histórico
const byte HIST_DIST = 1;
const byte HIST_TEMP = 2;

// estado
bool alarmDistance = false;
bool alarmTemperature = false;
int consecutiveInsideCount = 0;

// -----------------------------------------------------------------------------
// Funções utilitárias
// -----------------------------------------------------------------------------

// mede distância com HC-SR04 (cm). Retorna -1 em erro (no echo)
float measureDistanceCM() {
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);

  unsigned long dur = pulseIn(echoPin, HIGH, 30000UL); // timeout 30ms
  if (dur == 0) return -1.0;
  return dur / 58.0;
}

// escreve um byte circular na EEPROM (registra histórico)
void saveHistory(byte tipo) {
  int idx = EEPROM.read(EEPROM_INDEX_ADDR); // lê índice salvo
  if (idx < 0 || idx >= EEPROM_CAPACITY) idx = 0; // inicializa se inválido
  int writeAddr = EEPROM_HISTORY_START + idx;     // endereço para gravar
  EEPROM.write(writeAddr, tipo);                  // grava tipo (1 ou 2)
  idx++;                                          // incrementa índice circular
  if (idx >= EEPROM_CAPACITY) idx = 0;
  EEPROM.write(EEPROM_INDEX_ADDR, idx);           // salva novo índice
}

// função que retorna string curta para debug do histórico (via Serial)
void printHistoryToSerial() {
  Serial.println(F("Historico (recente -> antigo):"));
  int idx = EEPROM.read(EEPROM_INDEX_ADDR);
  if (idx < 0 || idx >= EEPROM_CAPACITY) idx = 0;
  // percorrer todos os slots
  for (int i = 0; i < EEPROM_CAPACITY; ++i) {
    int addr = EEPROM_HISTORY_START + ((idx + EEPROM_CAPACITY - 1 - i) % EEPROM_CAPACITY);
    byte v = EEPROM.read(addr);
    if (v == 0) continue; // vazio
    if (v == HIST_DIST) Serial.print(F("Distancia | "));
    else if (v == HIST_TEMP) Serial.print(F("TempAlta  | "));
  }
  Serial.println();
}

// ===== Sons (buzzer) =====
// som para alerta de distância: padrão curto e agudo
void alertaDistanciaSom() {
  tone(buzzerPin, 1200, 150); delay(180);
  tone(buzzerPin, 900, 150);  delay(180);
}

// som para alerta de temperatura: padrão grave e longo
void alertaTemperaturaSom() {
  tone(buzzerPin, 400, 600); delay(650);
  tone(buzzerPin, 350, 600); delay(650);
}

// piscar texto no LCD (animação) — msgLinha0 (até 16 chars), msgLinha1 (até 16)
void animacaoPiscar(const char* msg0, const char* msg1, int vezes = 4, int onMs = 350, int offMs = 200) {
  for (int i = 0; i < vezes; ++i) {
    lcd.clear();
    lcd.setCursor(0,0); lcd.print(msg0);
    lcd.setCursor(0,1); lcd.print(msg1);
    delay(onMs);
    lcd.clear();
    delay(offMs);
  }
}

// processo de resfriamento: mostra contagem regressiva e espera
void processoResfriamento(int segundos = 10) {
  lcd.clear();
  lcd.setCursor(0,0);
  lcd.print("Resfriando...");
  lcd.setCursor(0,1);
  lcd.print("Aguarde: ");
  for (int s = segundos; s >= 0; --s) {
    lcd.setCursor(9,1);
    if (s < 10) lcd.print(' ');
    lcd.print(s);
    delay(1000);
  }
  lcd.clear();
}

// Controle temporal de alerta de distância (padrão simples durante alerta)
void handleDistanceAlertBehavior() {
  // tocar som de distância e animar
  alertaDistanciaSom();
  animacaoPiscar("!!! ALERTA !!!", "OBJETO PROXIMO", 3, 300, 150);
}

// Controle temporal de alerta de temperatura
void handleTempAlertBehavior() {
  alertaTemperaturaSom();
  animacaoPiscar("ALTA TEMP!", "MAQUINA PARADA", 3, 500, 200);
  // salva histórico e executa resfriamento
  saveHistory(HIST_TEMP);
  processoResfriamento(10); // 10s resfriamento (ajustável)
}

// -----------------------------------------------------------------------------
// SETUP
// -----------------------------------------------------------------------------
void setup() {
  Serial.begin(9600);

  pinMode(trigPin, OUTPUT);
  pinMode(echoPin, INPUT);
  pinMode(buzzerPin, OUTPUT);
  digitalWrite(buzzerPin, LOW);

  // inicializa DHT
  dht.begin();

  // inicializa LCD
  lcd.init();
  lcd.backlight();
  lcd.clear();
  lcd.setCursor(0,0);
  lcd.print("Sistema Iniciado");
  lcd.setCursor(0,1);
  lcd.print("Monitor Industrial");
  delay(900);
  lcd.clear();

  // print histórico já salvo (opcional, para debug)
  printHistoryToSerial();
}

// -----------------------------------------------------------------------------
// LOOP PRINCIPAL
// -----------------------------------------------------------------------------
void loop() {
  unsigned long now = millis();

  // LEITURA DHT (temperatura & umidade) — tentativas para robustez
  float temp = NAN, hum = NAN;
  for (int i = 0; i < 3; ++i) {
    hum = dht.readHumidity();
    temp = dht.readTemperature();
    if (!isnan(hum) && !isnan(temp)) break;
    delay(150);
  }

  // ALERTA DE TEMPERATURA (prioridade máxima)
  if (!isnan(temp) && temp > TEMP_THRESHOLD) {
    // marca alarme e executa rotina
    alarmTemperature = true;
    // mostra alerta e comportamento associado
    handleTempAlertBehavior();
    // após processoResfriamento, voltamos a checar condição:
    // ler temperatura de novo (uma tentativa)
    float temp_after = dht.readTemperature();
    if (!isnan(temp_after) && temp_after <= TEMP_THRESHOLD) {
      // temperatura caiu -> desliga alarme e salva histórico
      alarmTemperature = false;
      saveHistory(HIST_TEMP); // já gravado antes, mas gravamos novamente para registro
      noTone(buzzerPin);
      // exibe mensagem breve de retorno
      lcd.clear();
      lcd.setCursor(0,0); lcd.print("Resfriado.");
      lcd.setCursor(0,1); lcd.print("Voltando AO N.");
      delay(1200);
    } else {
      // ainda quente: manter alarme e repetir comportamento (re-entrar loop)
      // salva histórico e mantém buzzer on (already saved)
      saveHistory(HIST_TEMP);
      // evitar loop tight: espera 1s antes de nova iteração
      delay(1000);
    }
    return; // volta ao loop principal (prioridade de temperatura)
  } else {
    alarmTemperature = false;
  }

  // LEITURA ULTRASSOM
  float rawDist = measureDistanceCM();
  if (rawDist > 0) {
    if (emaDistance < 0) emaDistance = rawDist;
    else emaDistance = EMA_ALPHA * rawDist + (1 - EMA_ALPHA) * emaDistance;
  }

  // ALERTA DE DISTÂNCIA (se não há alerta de temperatura)
  if (emaDistance > 0 && emaDistance <= DIST_THRESHOLD_CM) {
    consecutiveInsideCount++;
    if (consecutiveInsideCount >= REQUIRED_CONSECUTIVE) {
      if (!alarmDistance) {
        // primeiro momento de confirmação
        alarmDistance = true;
        // salva histórico
        saveHistory(HIST_DIST);
      }
      // comportamento do alerta de distância:
      handleDistanceAlertBehavior();
      // quando estiver ativo, mostramos somente a mensagem no LCD e retornamos
      lcd.clear();
      lcd.setCursor(0,0); lcd.print("!!! ALERTA !!!");
      lcd.setCursor(0,1); lcd.print("OBJETO PROXIMO");
      // deixar tempo mínimo para visualização antes de reavaliar
      delay(500);
      return;
    }
  } else {
    // fora da zona crítica
    consecutiveInsideCount = 0;
    if (alarmDistance) {
      // objeto saiu -> desarma alarme
      alarmDistance = false;
      noTone(buzzerPin);
      // breve mensagem de OK
      lcd.clear();
      lcd.setCursor(0,0); lcd.print("Objeto saiu");
      lcd.setCursor(0,1); lcd.print("Status: Normal");
      delay(800);
      lcd.clear();
    }
  }

  // Se chegou aqui: nenhum alerta ativo -> mostra tela normal (sem distância)
  if (now - lastDisplayUpdate >= DISPLAY_INTERVAL) {
    lastDisplayUpdate = now;
    lcd.clear();
    lcd.setCursor(0,0);
    // Temperatura
    lcd.print("T:");
    if (!isnan(temp)) {
      lcd.print(temp, 1);
      lcd.print("C ");
    } else {
      lcd.print("--C ");
    }
    // Umidade (continua na primeira linha ou segunda conforme espaço)
    // aqui usamos primeira linha compacta e segunda linha status
    lcd.setCursor(0,1);
    lcd.print("U:");
    if (!isnan(hum)) lcd.print((int)hum); else lcd.print("--");
    lcd.print("%  OK");
  }

  // curto atraso para não travar o loop
  delay(30);
}