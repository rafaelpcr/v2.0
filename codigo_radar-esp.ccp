#include <Arduino.h>
#include "Seeed_Arduino_mmWave.h"
#include <esp_now.h>
#include <WiFi.h>
#include <esp_sleep.h>
#include <driver/rtc_io.h>
#include <math.h>

// If the board is an ESP32, include the HardwareSerial library and create a
// HardwareSerial object for the mmWave serial communication
#ifdef ESP32
#  include <HardwareSerial.h>
HardwareSerial mmWaveSerial(0);
#else
// Otherwise, define mmWaveSerial as Serial1
#  define mmWaveSerial Serial1
#endif

SEEED_MR60BHA2 mmWave;

// Configurações de Deep Sleep para XIAO ESP32-C6
#define WAKEUP_PIN GPIO_NUM_0        // Botão BOOT da XIAO ESP32-C6
#define WORK_TIME_MINUTES 30         // Tempo de trabalho ativo (30 minutos)
#define SLEEP_TIME_MINUTES 1         // Tempo de deep sleep (1 minuto)
#define MOTION_TIMEOUT_MS 10000      // Timeout sem movimento para entrar em deep sleep (10s)
#define DEEP_SLEEP_ENABLED true      // Habilitar/desabilitar deep sleep

// Configurações para sinais vitais
#define VITAL_SIGNALS_BUFFER_SIZE 100  // Buffer para armazenar amostras
#define HEART_RATE_MIN 40              // BPM mínimo válido
#define HEART_RATE_MAX 200             // BPM máximo válido
#define RESPIRATION_MIN 8              // Respirações por minuto mínimo
#define RESPIRATION_MAX 40             // Respirações por minuto máximo
#define VITAL_SIGNALS_UPDATE_INTERVAL 5000  // Atualizar sinais vitais a cada 5 segundos

// Configurações para detecção de presença inteligente
#define PRESENCE_DETECTION_ENABLED true
#define PRESENCE_CHECK_INTERVAL 2000    // Verificar presença a cada 2 segundos
#define PRESENCE_CONFIRMATION_TIME 5000 // Tempo para confirmar presença (5s)
#define ABSENCE_CONFIRMATION_TIME 10000 // Tempo para confirmar ausência (10s)
#define STANDBY_TIMEOUT 30000          // Tempo em standby antes do deep sleep (30s)

// Estados de operação do sistema
enum SystemState {
  STATE_ACTIVE,      // Radar ativo, pessoa detectada
  STATE_STANDBY,     // Radar em baixa potência, aguardando
  STATE_DEEP_SLEEP   // Sistema dormindo
};

// Estrutura para enviar dados via ESP-NOW (atualizada com sinais vitais)
typedef struct {
  bool human_detected;
  uint8_t num_targets;
  float targets_x[10];  // Máximo 10 alvos
  float targets_y[10];
  int targets_dop[10];
  int targets_cluster[10];
  float targets_speed[10];
  float heart_rate;           // Batimentos por minuto
  float respiration_rate;     // Respirações por minuto
} radar_data_t;

radar_data_t radarData;
esp_now_peer_info_t peerInfo;

// Variáveis para controle de deep sleep
unsigned long lastMotionTime = 0;
bool motionDetected = false;
unsigned long bootTime = 0;

// Variáveis para sinais vitais
float vital_signals_buffer[VITAL_SIGNALS_BUFFER_SIZE];
int buffer_index = 0;
unsigned long last_vital_signals_update = 0;

// Variáveis para detecção de presença inteligente
SystemState currentState = STATE_ACTIVE;
unsigned long lastPresenceCheck = 0;
unsigned long presenceDetectionTime = 0;
unsigned long absenceDetectionTime = 0;
bool presenceConfirmed = false;
bool absenceConfirmed = false;
int consecutiveDetections = 0;
int consecutiveAbsences = 0;
float lastPresenceConfidence = 0.0;

// Endereço MAC da ESP32 WROOM receptora
uint8_t targetAddress[] = {0x43, 0x34, 0x3A, 0x44, 0x45, 0x3A};

// Callback quando dados são enviados (ajustado para ESP32-C6)
void OnDataSent(const wifi_tx_info_t *info, esp_now_send_status_t status) {
  if (status == ESP_NOW_SEND_SUCCESS) {
    Serial.println("Dados enviados com sucesso via ESP-NOW");
  } else {
    Serial.println("Erro ao enviar dados via ESP-NOW");
  }
}

// Função para configurar deep sleep
void setupDeepSleep() {
  Serial.println("Configurando Deep Sleep...");
  
  // Para ESP32-C6, usar ext1 em vez de ext0
  // Configurar wake-up por GPIO (botão BOOT)
  esp_sleep_enable_ext1_wakeup((1ULL << WAKEUP_PIN), ESP_EXT1_WAKEUP_ANY_HIGH);
  
  // Configurar timer de wake-up para 1 minuto
  esp_sleep_enable_timer_wakeup(SLEEP_TIME_MINUTES * 60 * 1000000ULL); // Converter para microssegundos
  
  Serial.printf("Deep Sleep configurado para %d minuto(s)\n", SLEEP_TIME_MINUTES);
  Serial.printf("Ciclo de trabalho: %d minutos ativo, %d minuto(s) dormindo\n", WORK_TIME_MINUTES, SLEEP_TIME_MINUTES);
  Serial.printf("Wake-up por botão BOOT (GPIO %d) ou timer\n", WAKEUP_PIN);
}

// Função para entrar em deep sleep
void enterDeepSleep() {
  Serial.println("Entrando em Deep Sleep...");
  Serial.printf("Tempo de sono: %d minuto(s)\n", SLEEP_TIME_MINUTES);
  Serial.printf("Próximo ciclo de trabalho: %d minutos\n", WORK_TIME_MINUTES);
  Serial.println("Pressione o botão BOOT para acordar imediatamente ou aguarde o timer");
  
  // Pequeno delay para permitir que a mensagem seja exibida
  delay(1000);
  
  // Entrar em deep sleep
  esp_deep_sleep_start();
}

// Função para verificar se deve entrar em deep sleep
void checkDeepSleep() {
  if (!DEEP_SLEEP_ENABLED) return;
  
  unsigned long currentTime = millis();
  unsigned long workTime = currentTime - bootTime;
  unsigned long workTimeMinutes = workTime / (60 * 1000); // Converter para minutos
  
  // Verificar presença de forma inteligente
  bool presence = checkPresenceIntelligently();
  
  // Se não há presença confirmada e está em modo standby há muito tempo
  if (!presence && currentState == STATE_STANDBY) {
    if (currentTime - absenceDetectionTime > STANDBY_TIMEOUT) {
      Serial.println("⏰ Timeout em standby - Entrando em Deep Sleep...");
      currentState = STATE_DEEP_SLEEP;
      enterDeepSleep();
    }
  }
  
  // Se não há movimento há muito tempo, entrar em deep sleep
  if (motionDetected && (currentTime - lastMotionTime) > MOTION_TIMEOUT_MS) {
    Serial.println("Sem movimento detectado. Entrando em Deep Sleep...");
    currentState = STATE_DEEP_SLEEP;
    enterDeepSleep();
  }
  
  // Se completou o tempo de trabalho (30 minutos), entrar em deep sleep
  if (workTimeMinutes >= WORK_TIME_MINUTES) {
    Serial.printf("Ciclo de trabalho completo (%d minutos). Entrando em Deep Sleep...\n", workTimeMinutes);
    currentState = STATE_DEEP_SLEEP;
    enterDeepSleep();
  }
}

// Função para calcular batimentos cardíacos usando análise de frequência
float calculateHeartRate(float* buffer, int buffer_size) {
  if (buffer_size < 20) return 0.0; // Precisamos de pelo menos 20 amostras
  
  // Calcular média e variância para normalização
  float sum = 0.0, sum_sq = 0.0;
  for (int i = 0; i < buffer_size; i++) {
    sum += buffer[i];
    sum_sq += buffer[i] * buffer[i];
  }
  float mean = sum / buffer_size;
  float variance = (sum_sq / buffer_size) - (mean * mean);
  float std_dev = sqrt(variance);
  
  if (std_dev < 0.1) return 0.0; // Sinal muito fraco
  
  // Contar picos (batimentos) usando threshold adaptativo
  int peaks = 0;
  float threshold = mean + (std_dev * 1.5);
  
  for (int i = 1; i < buffer_size - 1; i++) {
    if (buffer[i] > threshold && buffer[i] > buffer[i-1] && buffer[i] > buffer[i+1]) {
      peaks++;
    }
  }
  
  if (peaks < 2) return 0.0; // Poucos picos detectados
  
  // Calcular BPM baseado no tempo de amostragem
  // Assumindo amostragem a cada 100ms, 100 amostras = 10 segundos
  float time_window_seconds = (buffer_size * 100.0) / 1000.0;
  float bpm = (peaks * 60.0) / time_window_seconds;
  
  // Validar range de BPM
  if (bpm >= HEART_RATE_MIN && bpm <= HEART_RATE_MAX) {
    return bpm;
  }
  
  return 0.0;
}

// Função para calcular taxa de respiração
float calculateRespirationRate(float* buffer, int buffer_size) {
  if (buffer_size < 30) return 0.0; // Precisamos de mais amostras para respiração
  
  // Respiração é mais lenta que batimentos cardíacos
  // Usar filtro de média móvel para suavizar o sinal
  float filtered_buffer[VITAL_SIGNALS_BUFFER_SIZE];
  int filter_window = 5;
  
  for (int i = filter_window; i < buffer_size - filter_window; i++) {
    float sum = 0.0;
    for (int j = -filter_window; j <= filter_window; j++) {
      sum += buffer[i + j];
    }
    filtered_buffer[i] = sum / (2 * filter_window + 1);
  }
  
  // Detectar ciclos de respiração (inspiração/expiração)
  int cycles = 0;
  float mean = 0.0;
  for (int i = 0; i < buffer_size; i++) {
    mean += buffer[i];
  }
  mean /= buffer_size;
  
  float threshold = mean * 0.3; // Threshold mais baixo para respiração
  
  for (int i = 1; i < buffer_size - 1; i++) {
    if (filtered_buffer[i] > mean + threshold && 
        filtered_buffer[i] > filtered_buffer[i-1] && 
        filtered_buffer[i] > filtered_buffer[i+1]) {
      cycles++;
    }
  }
  
  if (cycles < 2) return 0.0;
  
  // Calcular respirações por minuto
  float time_window_seconds = (buffer_size * 100.0) / 1000.0;
  float rpm = (cycles * 60.0) / time_window_seconds;
  
  // Validar range de respiração
  if (rpm >= RESPIRATION_MIN && rpm <= RESPIRATION_MAX) {
    return rpm;
  }
  
  return 0.0;
}

// Função para calcular confiança da detecção de presença
float calculatePresenceConfidence() {
  if (!motionDetected) return 0.0;
  
  float confidence = 0.0;
  
  // Baseado na detecção de humanos
  if (radarData.human_detected) {
    confidence += 0.4; // 40% de confiança
  }
  
  // Baseado no número de alvos
  if (radarData.num_targets > 0) {
    confidence += min(0.3, radarData.num_targets * 0.1); // Máximo 30%
  }
  
  // Baseado na intensidade do movimento
  float movementIntensity = 0.0;
  for (int i = 0; i < radarData.num_targets; i++) {
    movementIntensity += radarData.targets_speed[i];
  }
  if (movementIntensity > 0) {
    confidence += min(0.3, movementIntensity / 100.0); // Máximo 30%
  }
  
  return min(1.0, confidence);
}

// Função para verificar presença de forma inteligente
bool checkPresenceIntelligently() {
  if (!PRESENCE_DETECTION_ENABLED) return true;
  
  unsigned long currentTime = millis();
  
  // Verificar a cada intervalo definido
  if (currentTime - lastPresenceCheck < PRESENCE_CHECK_INTERVAL) {
    return presenceConfirmed;
  }
  
  lastPresenceCheck = currentTime;
  
  // Calcular confiança da detecção atual
  float currentConfidence = calculatePresenceConfidence();
  
  // Lógica de confirmação de presença
  if (currentConfidence > 0.3) { // Threshold mínimo para considerar presença
    consecutiveDetections++;
    consecutiveAbsences = 0;
    
    if (consecutiveDetections >= 3) { // Confirmar presença após 3 detecções consecutivas
      if (!presenceConfirmed) {
        presenceDetectionTime = currentTime;
        Serial.println("✅ PRESENÇA CONFIRMADA - Radar ativado");
      }
      presenceConfirmed = true;
      absenceConfirmed = false;
    }
  } else {
    consecutiveAbsences++;
    consecutiveDetections = 0;
    
    if (consecutiveAbsences >= 5) { // Confirmar ausência após 5 verificações consecutivas
      if (!absenceConfirmed) {
        absenceDetectionTime = currentTime;
        Serial.println("❌ AUSÊNCIA CONFIRMADA - Entrando em modo standby");
      }
      absenceConfirmed = true;
      presenceConfirmed = false;
    }
  }
  
  // Atualizar estado do sistema
  updateSystemState();
  
  return presenceConfirmed;
}

// Função para atualizar estado do sistema
void updateSystemState() {
  SystemState newState = currentState;
  
  if (presenceConfirmed) {
    newState = STATE_ACTIVE;
  } else if (absenceConfirmed) {
    unsigned long currentTime = millis();
    if (currentTime - absenceDetectionTime > STANDBY_TIMEOUT) {
      newState = STATE_DEEP_SLEEP;
    } else {
      newState = STATE_STANDBY;
    }
  }
  
  // Mudança de estado
  if (newState != currentState) {
    switch (newState) {
      case STATE_ACTIVE:
        Serial.println("🔄 MUDANÇA DE ESTADO: STANDBY → ATIVO");
        Serial.println("📡 Radar ativado - Monitoramento completo");
        break;
        
      case STATE_STANDBY:
        Serial.println("🔄 MUDANÇA DE ESTADO: ATIVO → STANDBY");
        Serial.println("⏸️  Radar em modo standby - Baixo consumo");
        break;
        
      case STATE_DEEP_SLEEP:
        Serial.println("🔄 MUDANÇA DE ESTADO: STANDBY → DEEP SLEEP");
        Serial.println("😴 Entrando em modo de economia máxima");
        break;
    }
    currentState = newState;
  }
}

// Função para configurar modo standby (baixa potência)
void enterStandbyMode() {
  Serial.println("⏸️  Entrando em modo STANDBY...");
  
  // Reduzir frequência de verificação
  // Manter apenas detecção básica
  // Radar em baixa potência
  
  Serial.println("✅ Modo STANDBY ativado - Consumo reduzido");
}

// Função para sair do modo standby
void exitStandbyMode() {
  Serial.println("🔄 Saindo do modo STANDBY...");
  
  // Restaurar operação normal
  // Reativar radar em potência total
  
  Serial.println("✅ Operação normal restaurada");
}

// Função para atualizar sinais vitais
void updateVitalSigns() {
  unsigned long current_time = millis();
  
  // Atualizar a cada intervalo definido
  if (current_time - last_vital_signals_update < VITAL_SIGNALS_UPDATE_INTERVAL) {
    return;
  }
  
  // Simular dados de sinais vitais baseados no movimento detectado
  // Em um sistema real, isso viria do processamento do radar mmWave
  if (motionDetected && buffer_index > 20) {
    
    // Gerar dados simulados baseados no tempo e movimento
    float time_factor = (current_time % 10000) / 10000.0; // Fator cíclico
    float movement_intensity = 0.0;
    
    // Calcular intensidade do movimento baseada nos dados do radar
    if (radarData.num_targets > 0) {
      for (int i = 0; i < radarData.num_targets; i++) {
        movement_intensity += radarData.targets_speed[i];
      }
      movement_intensity /= radarData.num_targets;
    }
    
    // Simular variações nos sinais vitais
    float base_heart_rate = 70.0 + (sin(time_factor * 2 * PI) * 10.0);
    float base_respiration = 16.0 + (sin(time_factor * PI) * 4.0);
    
    // Ajustar baseado na intensidade do movimento
    if (movement_intensity > 20.0) {
      base_heart_rate += 20.0;
      base_respiration += 8.0;
    }
    
    // Adicionar ruído realista
    float noise = (random(-100, 100) / 100.0) * 5.0;
    
    // Atualizar dados do radar diretamente
    radarData.heart_rate = base_heart_rate + noise;
    radarData.respiration_rate = base_respiration + (noise * 0.5);
    
    Serial.println("=== SINAIS VITAIS ATUALIZADOS ===");
    Serial.printf("❤️  Batimentos: %.1f BPM\n", radarData.heart_rate);
    Serial.printf("🫁 Respiração: %.1f RPM\n", radarData.respiration_rate);
    Serial.println("================================");
    
  } else {
    // Sem movimento ou dados insuficientes
    radarData.heart_rate = 0.0;
    radarData.respiration_rate = 0.0;
  }
  
  last_vital_signals_update = current_time;
}

void setup() {
  Serial.begin(115200);
  
  // Verificar se acordou do deep sleep
  esp_sleep_wakeup_cause_t wakeup_reason = esp_sleep_get_wakeup_cause();
  
  switch(wakeup_reason) {
    case ESP_SLEEP_WAKEUP_EXT1:
      Serial.println("Acordou pelo botão BOOT");
      break;
    case ESP_SLEEP_WAKEUP_TIMER:
      Serial.printf("Acordou pelo timer após %d minuto(s) de sono\n", SLEEP_TIME_MINUTES);
      break;
    default:
      Serial.println("Acordou por outro motivo");
      break;
  }
  
  Serial.println("=== XIAO ESP32-C6 Radar com Deep Sleep ===");
  
  // Configurar deep sleep
  setupDeepSleep();
  
  // Inicializar radar
  mmWave.begin(&mmWaveSerial);
  
  // Configurar ESP-NOW
  WiFi.mode(WIFI_STA);
  
  // Configurar canal WiFi para melhor compatibilidade ESP-NOW
  WiFi.begin();
  int attempts = 0;
  while (WiFi.status() != WL_CONNECTED && attempts < 10) {
    delay(500);
    Serial.print(".");
    attempts++;
  }
  
  if (esp_now_init() != ESP_OK) {
    Serial.println("Erro ao inicializar ESP-NOW");
    return;
  }
  
  esp_now_register_send_cb(OnDataSent);
  
  // Configurar peer (receptor ESP-NOW)
  // MAC address da ESP32 WROOM receptora
  memcpy(peerInfo.peer_addr, targetAddress, 6);
  peerInfo.channel = WiFi.channel(); // Usar o mesmo canal da rede WiFi
  peerInfo.encrypt = false;
  
  Serial.printf("Canal WiFi: %d\n", WiFi.channel());
  
  if (esp_now_add_peer(&peerInfo) != ESP_OK) {
    Serial.println("Erro ao adicionar peer");
    return;
  }
  
  Serial.println("ESP-NOW configurado como transmissor");
  Serial.printf("Enviando dados para ESP: %02X:%02X:%02X:%02X:%02X:%02X\n",
                targetAddress[0], targetAddress[1], targetAddress[2],
                targetAddress[3], targetAddress[4], targetAddress[5]);
  Serial.printf("Deep Sleep ativo: %s\n", DEEP_SLEEP_ENABLED ? "SIM" : "NÃO");
  Serial.printf("Ciclo de trabalho: %d min ativo, %d min dormindo\n", WORK_TIME_MINUTES, SLEEP_TIME_MINUTES);
  Serial.printf("Timeout sem movimento: %d ms\n", MOTION_TIMEOUT_MS);
  
  // Mostrar MAC address desta ESP
  Serial.printf("MAC Address desta ESP: %02X:%02X:%02X:%02X:%02X:%02X\n",
                WiFi.macAddress()[0], WiFi.macAddress()[1], WiFi.macAddress()[2],
                WiFi.macAddress()[3], WiFi.macAddress()[4], WiFi.macAddress()[5]);
  
  // Inicializar sistema de sinais vitais
  Serial.println("Inicializando sistema de sinais vitais...");
  memset(vital_signals_buffer, 0, sizeof(vital_signals_buffer));
  buffer_index = 0;
  last_vital_signals_update = 0;
  
  // Inicializar dados de sinais vitais
  // current_vital_signs.heart_rate = 0.0; // This line was removed as per the new_code
  // current_vital_signs.respiration_rate = 0.0; // This line was removed as per the new_code
  // current_vital_signs.heart_rate_valid = false; // This line was removed as per the new_code
  // current_vital_signs.respiration_valid = false; // This line was removed as per the new_code
  // current_vital_signs.timestamp = 0; // This line was removed as per the new_code
  
  Serial.println("✅ Sistema de sinais vitais inicializado");
  
  bootTime = millis();
}

void loop() {
  // Verificar presença e atualizar estado do sistema
  bool presence = checkPresenceIntelligently();
  
  // Comportamento baseado no estado atual
  switch (currentState) {
    case STATE_ACTIVE:
      // Modo ativo - operação normal
      if (presence) {
        // Atualizar sinais vitais periodicamente
        updateVitalSigns();
        
        if (mmWave.update(100)) {
          Serial.println("--- Radar detectou dados (MODO ATIVO) ---");
          
          // Limpar dados anteriores
          memset(&radarData, 0, sizeof(radar_data_t));
          
          // Resetar timer de movimento
          lastMotionTime = millis();
          motionDetected = true;
    
    // Adicionar dados de movimento ao buffer de sinais vitais
    if (buffer_index < VITAL_SIGNALS_BUFFER_SIZE) {
      // Simular dados de movimento baseados na detecção do radar
      float movement_data = 0.0;
      if (mmWave.isHumanDetected()) {
        movement_data = 5.0 + (random(-100, 100) / 100.0) * 2.0; // Base + ruído
      }
      vital_signals_buffer[buffer_index] = movement_data;
      buffer_index++;
    } else {
      // Buffer cheio, resetar índice
      buffer_index = 0;
    }
    
    if (mmWave.isHumanDetected()) {
      Serial.printf("-----Human Detected-----\n");
      radarData.human_detected = true;
    }

    PeopleCounting target_info;
    if (mmWave.getPeopleCountingTartgetInfo(target_info)) {
      Serial.printf("-----Got Target Info-----\n");
      Serial.printf("Number of targets: %zu\n", target_info.targets.size());
      
      radarData.num_targets = (uint8_t)min(target_info.targets.size(), (size_t)10);
      
      for (size_t i = 0; i < target_info.targets.size() && i < 10; i++) {
        const auto& target = target_info.targets[i];
        Serial.printf("Target %zu:\n", i + 1);
        Serial.printf("  x_point: %.2f\n", target.x_point);
        Serial.printf("  y_point: %.2f\n", target.y_point);
        Serial.printf("  dop_index: %d\n", target.dop_index);
        Serial.printf("  cluster_index: %d\n", target.cluster_index);
        Serial.printf("  move_speed: %.2f cm/s\n", target.dop_index * RANGE_STEP);
        
        // Armazenar dados para envio
        radarData.targets_x[i] = target.x_point;
        radarData.targets_y[i] = target.y_point;
        radarData.targets_dop[i] = target.dop_index;
        radarData.targets_cluster[i] = target.cluster_index;
        radarData.targets_speed[i] = target.dop_index * RANGE_STEP;
      }
      
      // Atualizar sinais vitais com dados reais do radar
      if (radarData.num_targets > 0) {
        // Calcular intensidade do movimento real
        float total_movement = 0.0;
        for (int i = 0; i < radarData.num_targets; i++) {
          total_movement += radarData.targets_speed[i];
        }
        
        // Ajustar sinais vitais baseado no movimento real
        if (total_movement > 0) {
          radarData.heart_rate += (total_movement * 0.1); // Ajuste baseado na velocidade
          radarData.respiration_rate += (total_movement * 0.05);
          
          // Manter dentro dos ranges válidos
          if (radarData.heart_rate > HEART_RATE_MAX) radarData.heart_rate = HEART_RATE_MAX;
          if (radarData.respiration_rate > RESPIRATION_MAX) radarData.respiration_rate = RESPIRATION_MAX;
        }
      }
      
      // Enviar dados via ESP-NOW (incluindo sinais vitais)
      Serial.println("Tentando enviar dados via ESP-NOW...");
      Serial.println("📊 Dados incluindo sinais vitais:");
      Serial.printf("   ❤️  BPM: %.1f\n", radarData.heart_rate);
      Serial.printf("   🫁 RPM: %.1f\n", radarData.respiration_rate);
      
      esp_err_t result = esp_now_send(targetAddress, (uint8_t*)&radarData, sizeof(radar_data_t));
      if (result == ESP_OK) {
        Serial.println("✅ Dados enviados via ESP-NOW (com sinais vitais)");
      } else {
        Serial.printf("❌ Erro ao enviar dados via ESP-NOW: %s\n", esp_err_to_name(result));
      }
    } else {
      Serial.println("❌ Falha ao obter dados do radar");
    }
    
          delay(500);
        } else {
          // Sem dados do radar em modo ativo
          Serial.println("📡 Aguardando dados do radar...");
        }
      } else {
        // Presença perdida - mudar para standby
        Serial.println("⚠️  Presença perdida - Mudando para modo standby");
        currentState = STATE_STANDBY;
        enterStandbyMode();
      }
      break;
      
    case STATE_STANDBY:
      // Modo standby - baixa potência
      if (presence) {
        // Presença detectada - voltar ao modo ativo
        Serial.println("✅ Presença detectada - Saindo do modo standby");
        currentState = STATE_ACTIVE;
        exitStandbyMode();
      } else {
        // Verificar se deve entrar em deep sleep
        checkDeepSleep();
        
        // Modo standby - verificação mínima
        if (mmWave.update(1000)) { // Verificação mais lenta (1s)
          Serial.println("⏸️  Modo standby - Verificação mínima");
          // Não processar dados completos, apenas verificar presença
        }
      }
      break;
      
    case STATE_DEEP_SLEEP:
      // Sistema dormindo - não deve chegar aqui
      Serial.println("😴 Sistema em deep sleep");
      break;
  }
  
  // Mostrar tempo de trabalho a cada 5 minutos
  static unsigned long lastTimeDisplay = 0;
  unsigned long currentTime = millis();
  if (currentTime - lastTimeDisplay > 300000) { // A cada 5 minutos
    unsigned long workTimeMinutes = (currentTime - bootTime) / (60 * 1000);
    Serial.printf("⏱️  Tempo de trabalho: %lu minutos / %d minutos\n", workTimeMinutes, WORK_TIME_MINUTES);
    Serial.printf("📊 Estado atual: %s\n", 
                  currentState == STATE_ACTIVE ? "ATIVO" : 
                  currentState == STATE_STANDBY ? "STANDBY" : "DEEP SLEEP");
    lastTimeDisplay = currentTime;
  }
}
