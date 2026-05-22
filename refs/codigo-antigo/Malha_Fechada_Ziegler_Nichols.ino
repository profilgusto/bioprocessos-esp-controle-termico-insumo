#include <SPI.h>
#include <TFT_eSPI.h>
#include <XPT2046_Touchscreen.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include <PID_v1.h> 

// ==================================================
//           PARÂMETROS DO PI (CALIBRAGEM FINAL)
// ==================================================
// Valores obtidos no teste de 3 horas (Ziegler-Nichols)
double Kp = 30;
double Ki = 0.05;
double Kd = 0.0;

// --- Variáveis PID ---
double SetPoint, Input, Output;

// Configuração do PID
// DIRECT: Se a temperatura sobe, o erro diminui (para aquecimento)
PID myPID(&Input, &Output, &SetPoint, Kp, Ki, Kd, DIRECT);

// ==================================================
//               HARDWARE
// ==================================================
TFT_eSPI tft = TFT_eSPI();
#define XPT2046_IRQ 35
#define XPT2046_MISO 34
#define XPT2046_MOSI 32
#define XPT2046_CLK 25
#define XPT2046_CS 33
SPIClass touchscreenSPI = SPIClass(VSPI);
XPT2046_Touchscreen touchscreen(XPT2046_CS, XPT2046_IRQ);

#define ONE_WIRE_BUS 17
OneWire oneWire(ONE_WIRE_BUS);
DallasTemperature sensors(&oneWire);

// --- Ponte H ---
#define RPWM_PIN 19 // Aquecer
#define LPWM_PIN 18 // Esfriar
#define R_EN_PIN 23
#define L_EN_PIN 5 
#define PWM_FREQ 5000
#define PWM_RES 8

// --- Botões da Interface ---
#define BTN_MINUS_X 10
#define BTN_MINUS_Y 180
#define BTN_MINUS_W 80
#define BTN_MINUS_H 50

#define BTN_PLUS_X 230
#define BTN_PLUS_Y 180
#define BTN_PLUS_W 80
#define BTN_PLUS_H 50

#define BTN_START_X 110
#define BTN_START_Y 180
#define BTN_START_W 100
#define BTN_START_H 50

bool sistemaAtivo = false; 
unsigned long lastUpdate = 0;
bool touchPressed = false;
unsigned long startTime = 0; // Para zerar o tempo no gráfico

void setup() {
  Serial.begin(115200);

  // Inicializa Hardware
  touchscreenSPI.begin(XPT2046_CLK, XPT2046_MISO, XPT2046_MOSI, XPT2046_CS);
  touchscreen.begin(touchscreenSPI);
  touchscreen.setRotation(2);

  tft.init();
  tft.setRotation(1);

  sensors.begin();
  sensors.setResolution(12);
  sensors.requestTemperatures();
  
  // Leitura inicial segura
  double leituraInicial = sensors.getTempCByIndex(0);
  if (leituraInicial > -55 && leituraInicial != 85.0) {
      Input = leituraInicial;
  } else {
      Input = 25.0; 
  }
  
  SetPoint = 25.0; // Meta inicial

  pinMode(R_EN_PIN, OUTPUT);
  pinMode(L_EN_PIN, OUTPUT);
  digitalWrite(R_EN_PIN, HIGH);
  digitalWrite(L_EN_PIN, HIGH);
  ledcSetup(0, PWM_FREQ, PWM_RES);
  ledcAttachPin(RPWM_PIN, 0);
  ledcSetup(1, PWM_FREQ, PWM_RES);
  ledcAttachPin(LPWM_PIN, 1);

  myPID.SetMode(AUTOMATIC);
  myPID.SetOutputLimits(-255, 255); 
  myPID.SetSampleTime(500); 

  drawInterface();
  
  // Cabeçalho para o CSV (CoolTerm)
  Serial.println("Tempo_s,SetPoint,Temperatura,PWM_Out,Tensao_V");
}

void applyPIDPower(int power) {
  if (!sistemaAtivo) {
    ledcWrite(0, 0);
    ledcWrite(1, 0);
    return;
  }

  if (power > 0) { // Aquecer
    ledcWrite(1, 0);        
    ledcWrite(0, power);
  } else if (power < 0) { // Esfriar
    ledcWrite(0, 0);        
    ledcWrite(1, abs(power));
  } else { 
    ledcWrite(0, 0);
    ledcWrite(1, 0);
  }
}

void drawInterface() {
  tft.fillScreen(TFT_WHITE);
  tft.setTextColor(TFT_BLACK, TFT_WHITE);
  tft.drawCentreString("VALIDACAO PID", 160, 10, 2);

  tft.setTextColor(TFT_WHITE);
  tft.fillRoundRect(BTN_MINUS_X, BTN_MINUS_Y, BTN_MINUS_W, BTN_MINUS_H, 5, TFT_BLUE);
  tft.drawCentreString("-", BTN_MINUS_X + (BTN_MINUS_W/2), BTN_MINUS_Y+15, 4);

  tft.fillRoundRect(BTN_PLUS_X, BTN_PLUS_Y, BTN_PLUS_W, BTN_PLUS_H, 5, TFT_RED);
  tft.drawCentreString("+", BTN_PLUS_X + (BTN_PLUS_W/2), BTN_PLUS_Y+15, 4);
  
  updateStartButton();
  updateValues(); 
}

void updateStartButton() {
  if (sistemaAtivo) {
    tft.fillRoundRect(BTN_START_X, BTN_START_Y, BTN_START_W, BTN_START_H, 5, TFT_RED);
    tft.setTextColor(TFT_WHITE);
    tft.drawCentreString("PARAR", 160, BTN_START_Y+15, 2);
  } else {
    tft.fillRoundRect(BTN_START_X, BTN_START_Y, BTN_START_W, BTN_START_H, 5, TFT_GREEN);
    tft.setTextColor(TFT_BLACK);
    tft.drawCentreString("GRAVAR", 160, BTN_START_Y+15, 2);
  }
}

void updateValues() {
  tft.setTextColor(TFT_BLACK, TFT_WHITE);
  
  tft.setTextSize(1);
  tft.drawCentreString("Temp. Atual", 160, 40, 2);
  tft.setTextSize(2);
  tft.drawCentreString(String(Input, 2) + " C", 160, 60, 2);

  tft.setTextSize(1);
  tft.drawCentreString("Meta (SetPoint)", 160, 100, 2);
  tft.setTextSize(2);
  tft.setTextColor(TFT_BLUE, TFT_WHITE);
  tft.drawCentreString(String(SetPoint, 1) + " C", 160, 120, 2);

  tft.setTextSize(1);
  tft.setTextColor(TFT_DARKGREY, TFT_WHITE);
  
  // Mostra a tensão estimada na tela também
  float tensaoEstimada = (Output / 255.0) * 12.0;
  String status = sistemaAtivo ? String(tensaoEstimada, 1) + "V (" + String((int)Output) + ")" : "PARADO";
  tft.drawCentreString(status, 160, 155, 2);
}

void checkTouch() {
  if (touchscreen.tirqTouched() && touchscreen.touched()) {
    if (!touchPressed) {
      touchPressed = true;
      TS_Point p = touchscreen.getPoint();
      int x = map(p.x, 200, 3700, 1, 320);
      int y = map(p.y, 240, 3800, 1, 240);

      if (x > BTN_MINUS_X && x < BTN_MINUS_X+BTN_MINUS_W && y > BTN_MINUS_Y && y < BTN_MINUS_Y+BTN_MINUS_H) {
        SetPoint -= 0.5;
        updateValues();
      }
      else if (x > BTN_PLUS_X && x < BTN_PLUS_X+BTN_PLUS_W && y > BTN_PLUS_Y && y < BTN_PLUS_Y+BTN_PLUS_H) {
        SetPoint += 0.5;
        updateValues();
      }
      else if (x > BTN_START_X && x < BTN_START_X+BTN_START_W && y > BTN_START_Y && y < BTN_START_Y+BTN_START_H) {
        sistemaAtivo = !sistemaAtivo;
        if(sistemaAtivo) { 
           myPID.SetMode(MANUAL);
           Output = 0;
           myPID.SetMode(AUTOMATIC);
           startTime = millis(); // Reseta o tempo do gráfico
           Serial.println("--- NOVO TESTE INICIADO ---"); // Marcador no log
        }
        updateStartButton();
        updateValues();
      }
    }
  } else {
    touchPressed = false;
  }
}

void loop() {
  unsigned long now = millis();
  
  checkTouch();

  // Loop de Controle e Log (500ms)
  if (now - lastUpdate > 500) { 
    lastUpdate = now;
    
    sensors.requestTemperatures();
    float readVal = sensors.getTempCByIndex(0);
    
    if (readVal > -55 && readVal != 85.0) {
      Input = readVal;
    }

    if (sistemaAtivo) {
      myPID.Compute(); 
    } else {
      Output = 0;
    }

    applyPIDPower((int)Output);
    updateValues();

    // --- DATA LOGGING PARA O COOLTERM / MATLAB ---
    // Formato CSV: Tempo, SetPoint, Temp, PWM, Tensão
    if (sistemaAtivo) {
        float tempoDecorrido = (now - startTime) / 1000.0;
        float tensaoEstimada = (Output / 255.0) * 13.5; // Assume fonte de 12V
        
        Serial.print(tempoDecorrido); Serial.print(",");
        Serial.print(SetPoint); Serial.print(",");
        Serial.print(Input); Serial.print(",");
        Serial.print((int)Output); Serial.print(",");
        Serial.println(tensaoEstimada);
    }
  }
}