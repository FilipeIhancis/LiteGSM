/****************************************************************************
*   Filipe Ihancis Teixeira
*   LiteGSM v2.0 - Modem GSM SIMCom A7670 (FSM + URC Passivo + QoS 1)
****************************************************************************/

#include "LiteGSM.h"
#include <ctype.h>
#include <stdarg.h>

#if defined(ESP32)

  #include <esp_system.h>

  static constexpr uint32_t LITEGSM_RTC_MAGIC = 0xA767051E;

  RTC_DATA_ATTR static struct {
    uint32_t magic;
    uint32_t bootCount;
    uint16_t msgSeq;
    uint16_t failCount;
    bool     modemSleeping;
  } g_rtcState = {0, 0, 0, 0, false};

#endif


// construtor da classe
LiteGSM::LiteGSM(Stream& atSerial) : _serialAT(atSerial) {}



void LiteGSM::attachHardwareSerial(HardwareSerial* hwSerial, uint32_t baud) {
  _hwSerial = hwSerial;
  _uartBaud = baud;
}

void LiteGSM::setConfig(const LiteGSMConfig& cfg) {
  _cfg = cfg;
  if (_cfg.clientId && strlen(_cfg.clientId) > 0) {
    _resolvedClientId = String(_cfg.clientId);
  } else {
    _resolvedClientId = buildDefaultClientId();
  }
}

void LiteGSM::setDebug(bool enabled, Stream* debugStream) {
  _debugMode = enabled;
  _dbg = debugStream ? debugStream : &Serial;
}

void LiteGSM::setWdtCallback(WdtFeedCallback cb) {
  _wdtCb = cb;
}

void LiteGSM::setState(LiteGSMState st) {
  // Atualiza o estado interno da FSM e registra no diagnóstico
  if (_state != st) {
    logf("[LiteGSM] [FSM] %s -> %s\n", stateToString(_state), stateToString(st));
    _state = st;
    _diag.state = st;
  }
}

void LiteGSM::safeDelay(uint32_t ms)
{
  // funcao responsavel por atrasar a execucao de forma segura, alimentando o watchdog se necessario
  uint32_t start = millis();
  while ((uint32_t)(millis() - start) < ms) {
    if (_wdtCb) _wdtCb();
    #if defined(ESP32)
      vTaskDelay(pdMS_TO_TICKS(1));
    #else
      yield();
    #endif
  }
}

void LiteGSM::logf(const char* fmt, ...)
{
  // funcao responsavel por logar mensagens de debug formatadas para o stream de debug configurado
  if (!_debugMode || !_dbg) return;
  char buf[256];
  va_list args;
  va_start(args, fmt);
  vsnprintf(buf, sizeof(buf), fmt, args);
  va_end(args);
  _dbg->print(buf);
}

String LiteGSM::buildDefaultClientId()
{
  // Gera um clientId determinístico baseado no MAC do ESP32 (ou um genérico)
  #if defined(ESP32)
    uint64_t mac = ESP.getEfuseMac();
    char buf[32];
    snprintf(buf, sizeof(buf), "LiteGSM_%04X%08X",
            (uint16_t)(mac >> 32), (uint32_t)mac);
    return String(buf);
  #else
    return String("LiteGSM_NODE01");
  #endif
}


void LiteGSM::processUrcLine(const char* line)
{
  // funcao responsavel por processar URCs passivos do modem A7670 e atualizar o estado interno do LiteGSM
  // importante pois alguns URCs indicam reboot inesperado do modem, perda de rede ou queda da sessão MQTT

  // Ignora linhas vazias ou nulas
  if (!line || line[0] == '\0') return;

  // URCs normais que chegam 10-15s após o boot inicial (NÃO são reboot!)
  if (strcmp(line, "PB DONE") == 0 || strcmp(line, "SMS DONE") == 0) {
    logf("[LiteGSM] [URC INFO] %s (inicializacao tardia do SIM concluida)\n", line);
    return;
  }

  /*
  // reboot inesperado do A7670
  if (strcmp(line, "RDY") == 0 || strstr(line, "*ATREADY:") != nullptr) {
    _diag.unexpectedReboots++;
    _mqttServiceStarted = false;
    _baseConfigApplied  = false;
    _diag.mqttConnected = false;
    _diag.lastStatus    = LiteGSMStatus::ERR_MODEM_REBOOTED;
    _rebootDetectedMs   = millis();
    _lastRecoveryTryMs  = _rebootDetectedMs; // Respeita janela de boot antes do 1º AT
    setState(LiteGSMState::MODEM_REBOOTED);
    logf("[LiteGSM] [URC CRITICO] Modem reiniciou sozinho (URC='%s' | total=%u)!\n", line, _diag.unexpectedReboots);
    return;
  }
  */

  // reboot inesperado do A7670
  if (strcmp(line, "RDY") == 0 || strstr(line, "*ATREADY:") != nullptr) {
    // Durante boot inicial (UNINITIALIZED) ou reset intencional (CRESET/PWRKEY), RDY/*ATREADY é esperado
    if (_state == LiteGSMState::UNINITIALIZED || _expectingReboot) {
      logf("[LiteGSM] [URC INFO] Boot esperado do modem (%s)\n", line);
      return;
    }

    _diag.unexpectedReboots++;
    _mqttServiceStarted = false;
    _baseConfigApplied  = false;
    _diag.mqttConnected = false;
    _diag.lastStatus    = LiteGSMStatus::ERR_MODEM_REBOOTED;
    _rebootDetectedMs   = millis();
    _lastRecoveryTryMs  = _rebootDetectedMs; // Respeita janela de boot antes do 1º AT
    setState(LiteGSMState::MODEM_REBOOTED);
    logf("[LiteGSM] [URC CRITICO] Modem reiniciou sozinho (URC='%s' | total=%u)!\n", line, _diag.unexpectedReboots);
    return;
  }

  // alertas de tensão/temperatura do PMU do A7670
  /*
  // NAO ESTA FUNCIONANDO!!!
  if (strstr(line, "UNDER-VOLTAGE") != nullptr || strstr(line, "OVER-VOLTAGE") != nullptr) {
    _diag.lastStatus = LiteGSMStatus::ERR_LOW_VOLTAGE;
    logf("[LiteGSM] [URC ENERGIA] %s\n", line);
    return;
  }
  */

  // queda passiva da sessão MQTT
  // cmqttconnlost: 0,0 = Conexão perdida (broker derrubou)
  if (strstr(line, "+CMQTTCONNLOST:") != nullptr) {
    _diag.mqttConnected = false;
    if (_state == LiteGSMState::MQTT_READY) {
      setState(LiteGSMState::NET_READY);
    }
    logf("[LiteGSM] [URC MQTT] Conexao perdida passivamente: %s\n", line);
    return;
  }

  // perda total da camada de rede dentro da pilha MQTT
  // cmqttonet: 0,0 = Sem rede (LTE caiu ou IP perdido)
  if (strstr(line, "+CMQTTNONET") != nullptr) {
    _mqttServiceStarted = false;
    _diag.mqttConnected = false;
    setState(LiteGSMState::NET_DISCONNECTED);
    logf("[LiteGSM] [URC MQTT] +CMQTTNONET (rede caiu, servico MQTT precisa reiniciar).\n");
    return;
  }
}

void LiteGSM::drainURCs()
{
  // Lê bytes pendentes da UART processando URCs em vez de descartá-los cegamente
  while (_serialAT.available())
  { 
    char c = (char)_serialAT.read();
    if (c == '\r') continue;
    if (c == '\n') {
      if (_urcPos > 0) {
        _urcLine[_urcPos] = '\0';
        processUrcLine(_urcLine);
        _urcPos = 0;
      }
    } else if (_urcPos < sizeof(_urcLine) - 1) {
      _urcLine[_urcPos++] = c;
    } else {
      _urcPos = 0; // Proteção contra linha corrompida
    }
  }
}


void LiteGSM::update()
{
  // Nunca envia AT nem interfere enquanto o modem está em sleep
  // O update() é chamado no loop() para processar URCs passivos e checar periodicamente
  if (_isSleeping) return;
  if (_state == LiteGSMState::UNINITIALIZED && !_cfg.autoRecoverInUpdate) return;

  // 1. Camada passiva (0 comandos AT): captura reboots e quedas imediatamente
  if (_state != LiteGSMState::UNINITIALIZED) {
    drainURCs();
  }

  uint32_t now = millis();

  // 2. Recuperação automática controlada por backoff (evita rajadas de AT)
  if (_cfg.autoRecoverInUpdate &&
      (_state == LiteGSMState::UNINITIALIZED ||
       _state == LiteGSMState::MODEM_REBOOTED ||
       _state == LiteGSMState::NET_DISCONNECTED ||
       _state == LiteGSMState::RECOVERING))
  {
    // Após RDY, aguarda no mínimo bootStabMs antes de enviar o 1º AT
    uint32_t waitWindowMs = (_state == LiteGSMState::MODEM_REBOOTED && _cfg.bootStabMs > _recoveryBackoffMs)
                            ? _cfg.bootStabMs
                            : _recoveryBackoffMs;

    if ((uint32_t)(now - _lastRecoveryTryMs) >= waitWindowMs)
    {
      _lastRecoveryTryMs = now;
      logf("[LiteGSM] [UPDATE] Executando recuperacao controlada (estado=%s, espera=%lus)...\n",
           stateToString(_state), waitWindowMs / 1000UL);

      bool ok = false;
      if (_state == LiteGSMState::UNINITIALIZED) {
        ok = begin() && connectNetwork(30000UL) && mqttConnect();
      } else if (_state == LiteGSMState::MODEM_REBOOTED) {
        ok = applyBaseModemSettings() && connectNetwork(30000UL) && mqttConnect();
      } else {
        ok = recoverConnection();
      }

      // Se a recuperação falhar, o backoff dobra na próxima iteração (até 60s)
      if (ok) {
        _recoveryBackoffMs = 5000UL;
      } else {
        _recoveryBackoffMs = min(_recoveryBackoffMs * 2UL, 60000UL);
        if (_state != LiteGSMState::UNINITIALIZED) {
          setState(LiteGSMState::RECOVERING);
        }
      }
    }
    return;
  }

  // 3. Health Check periódico leve (padrão: a cada 30s)
  if ((uint32_t)(now - _lastHealthCheckMs) >= _cfg.healthCheckIntervalMs) {
    _lastHealthCheckMs = now;

    if (!checkUART(false)) {
      _failCount++;
      setState(LiteGSMState::RECOVERING);
      return;
    }

    if (!checkLteRegistration() || !checkPDPContext(false) || !checkIP()) {
      setState(LiteGSMState::NET_DISCONNECTED);
      return;
    }

    if (_state == LiteGSMState::MQTT_READY && !isMqttReallyConnected()) {
      setState(LiteGSMState::NET_READY);
    }
  }
}


int8_t LiteGSM::waitResponseSafe(uint32_t timeoutMs, String* outData, const char* r1, const char* r2, const char* r3)
{
  if (outData) *outData = "";

  char lineBuf[256];
  size_t pos = 0;
  uint16_t rebootsBefore = _diag.unexpectedReboots;
  uint32_t start = millis();

  auto matchToken = [](const char* line, const char* token) -> bool {
    if (!token || token[0] == '\0') return false;
    if (strcmp(token, "OK") == 0 || strcmp(token, "ERROR") == 0) {
      return (strcmp(line, token) == 0);
    }
    return (strstr(line, token) != nullptr);
  };

  while ((uint32_t)(millis() - start) < timeoutMs)
  {
    if (_wdtCb) _wdtCb();

    while (_serialAT.available())
    {
      char c = (char)_serialAT.read();
      if (c == '\0' || c == '\r') continue;

      // Prompt interativo '>' (CMQTTTOPIC/PAYLOAD/CIPSEND) não termina com '\n' no A7670
      if (r1 && strcmp(r1, ">") == 0 && c == '>') {
        safeDelay(2);
        if (_serialAT.available() && _serialAT.peek() == ' ') {
          _serialAT.read();
        }
        return 1;
      }

      if (c == '\n') {
        if (pos == 0) continue;
        lineBuf[pos] = '\0';
        pos = 0;

        if (matchToken(lineBuf, r1)) {
          if (outData && strcmp(r1, "OK") != 0) {
            if (outData->length() > 0) *outData += '\n';
            *outData += lineBuf;
          }
          return 1;
        }
        if (matchToken(lineBuf, r2)) {
          if (outData) {
            if (outData->length() > 0) *outData += '\n';
            *outData += lineBuf;
          }
          return 2;
        }
        if (matchToken(lineBuf, r3)) {
          if (outData) {
            if (outData->length() > 0) *outData += '\n';
            *outData += lineBuf;
          }
          return 3;
        }

        // Linha intermediária: alimenta o parser passivo de URCs em tempo real
        processUrcLine(lineBuf);

        // Se o modem reiniciou (RDY) durante a espera, aborta sem desperdiçar o timeout
        if (_diag.unexpectedReboots != rebootsBefore) {
          return -1;
        }

        if (outData) {
          if (outData->length() > 0) *outData += '\n';
          *outData += lineBuf;
        }
      } else if (pos < sizeof(lineBuf) - 1) {
        lineBuf[pos++] = c;
      } else {
        pos = 0; // Proteção contra linha corrompida/overflow
      }
    }

    #if defined(ESP32)
      vTaskDelay(pdMS_TO_TICKS(1));
    #else
      yield();
    #endif
  }

  return 0; // Timeout
}

bool LiteGSM::sendATExpect(const char* cmd, const char* expected, uint32_t timeoutMs) {
  drainURCs();
  if (!cmd || cmd[0] == '\0') {
    _serialAT.print("AT\r\n");
  } else {
    sendATRaw(cmd);
  }
  return (waitResponseSafe(timeoutMs, nullptr, expected, "ERROR", "+CME ERROR:") == 1);
}

String LiteGSM::sendATQuery(const char* cmd, uint32_t timeoutMs) {
  drainURCs();
  sendATRaw(cmd);
  String res;
  waitResponseSafe(timeoutMs, &res, "OK", "ERROR", "+CME ERROR:");
  res.trim();
  return res;
}

void LiteGSM::sendATRaw(const char* cmd)
{
  // Envia comando AT diretamente pela UART (substitui _modem.sendAT da TinyGSM)
  _serialAT.print("AT");
  if (cmd && cmd[0] != '\0') {
    _serialAT.print(cmd);
  }
  _serialAT.print("\r\n");
}

int LiteGSM::getSignalQuality()
{
  // Consulta intensidade de sinal (AT+CSQ -> +CSQ: <rssi>,<ber>)
  String res = sendATQuery("+CSQ", 2000);
  int idx = res.indexOf("+CSQ:");
  if (idx < 0) return 99;

  int comma = res.indexOf(',', idx);
  String rssiStr = (comma > idx) ? res.substring(idx + 5, comma) : res.substring(idx + 5);
  rssiStr.trim();
  if (rssiStr.isEmpty() || !isdigit((unsigned char)rssiStr[0])) return 99;

  int csq = rssiStr.toInt();
  return (csq >= 0 && csq <= 31) ? csq : 99;
}

String LiteGSM::getLocalIP()
{
  // Consulta o IP atribuído ao contexto PDP 1 (+CGPADDR=1), com fallback para +IPADDR
  auto extractIp = [](const String& raw, const char* prefix, bool afterComma) -> String
  {
    int idx = raw.indexOf(prefix);
    if (idx < 0) return "";
    String sub = raw.substring(idx + strlen(prefix));
    int nl = sub.indexOf('\r');
    if (nl < 0) nl = sub.indexOf('\n');
    if (nl >= 0) sub = sub.substring(0, nl);
    if (afterComma) {
      int comma = sub.indexOf(',');
      if (comma < 0) return "";
      sub = sub.substring(comma + 1);
      // Em redes dual-stack (IPv4v6), descarta endereço IPv6 após a segunda vírgula
      int comma2 = sub.indexOf(',');
      if (comma2 >= 0) sub = sub.substring(0, comma2);
    }
    sub.replace("\"", "");
    sub.trim();
    return sub;
  };

  String ip = extractIp(sendATQuery("+CGPADDR=1", 2000), "+CGPADDR:", true);
  
  if (ip.isEmpty() || ip == "0.0.0.0" || ip.indexOf('.') < 0) {
    ip = extractIp(sendATQuery("+IPADDR", 2000), "+IPADDR:", false);
  }
  return ip;
}


bool LiteGSM::isWakingFromDeepSleep()
{
  // Retorna true se o ESP32 acordou de um deep sleep e o modem estava dormindo antes do sono profundo
  #if defined(ESP32)
    esp_sleep_wakeup_cause_t cause = esp_sleep_get_wakeup_cause();
    return (cause != ESP_SLEEP_WAKEUP_UNDEFINED && g_rtcState.magic == LITEGSM_RTC_MAGIC);
  #else
    return false;
#endif
}

uint32_t LiteGSM::getRtcBootCount() const
{
  #if defined(ESP32)
    return g_rtcState.bootCount;
  #else
    return 0;
  #endif
}

void LiteGSM::lockPinState(int8_t pin, uint8_t level)
{
  // Coloca o pino em OUTPUT com nível definido e ativa o hold do ESP32 (para blindagem durante deep sleep)
  if (pin < 0) return;
  #if defined(ESP32)
    gpio_num_t g = static_cast<gpio_num_t>(pin);
    pinMode(pin, OUTPUT);
    digitalWrite(pin, level);
    if (rtc_gpio_is_valid_gpio(g)) rtc_gpio_hold_en(g);
    else                           gpio_hold_en(g);
  #endif
}

void LiteGSM::lockPinHighZ(int8_t pin)
{
  // Coloca o pino em alta impedância e ativa o hold do ESP32 (para blindagem durante deep sleep)
  if (pin < 0) return;
  #if defined(ESP32)
    gpio_num_t g = static_cast<gpio_num_t>(pin);
    if (rtc_gpio_is_valid_gpio(g)) {
      rtc_gpio_isolate(g);
    } else {
      pinMode(pin, INPUT);
      gpio_pullup_dis(g);
      gpio_pulldown_dis(g);
      gpio_hold_en(g);
    }
  #endif
}

void LiteGSM::unlockPinSafe(int8_t pin, uint8_t mode, uint8_t preloadedLevel)
{
  // Libera o pino do hold do ESP32 e restaura o estado desejado (OUTPUT/INPUT)
  if (pin < 0) return;
  #if defined(ESP32)
    gpio_num_t g = static_cast<gpio_num_t>(pin);
    if (mode == OUTPUT) {
      pinMode(pin, OUTPUT);
      digitalWrite(pin, preloadedLevel);
    } else {
      pinMode(pin, mode);
    }
    if (rtc_gpio_is_valid_gpio(g)) rtc_gpio_hold_dis(g);
    else                           gpio_hold_dis(g);
  #endif
}

void LiteGSM::releaseSleepPinHolds(bool keepModemAsleep)
{
  // Libera os pinos DTR, TX e RX do A7670 para o estado desejado após o deep sleep do ESP32
  if (_holdsReleased) return;
  #if defined(ESP32)
    uint8_t dtrTarget = keepModemAsleep ? _cfg.dtrSleepLevel : _cfg.dtrWakeLevel;
    unlockPinSafe(_cfg.dtrPin, OUTPUT, dtrTarget);
    unlockPinSafe(_cfg.uartTxPin, OUTPUT, HIGH);
    unlockPinSafe(_cfg.uartRxPin, INPUT, LOW);
    if (_cfg.pwrKeyPin >= 0) {
      unlockPinSafe(_cfg.pwrKeyPin, OUTPUT, HIGH);
    }
    gpio_deep_sleep_hold_dis();
    _holdsReleased = true;
  #endif
}

bool LiteGSM::prepareForEspDeepSleep(bool disableRF, bool modemPowerCut, HardwareSerial* hwSerial)
{
  // funcao responsavel por preparar o ESP32 para entrar em deep sleep, liberando pinos e desligando o modem se necessario
  logf("[LiteGSM] Preparando GPIOs e modem para ESP32 Deep Sleep...\n");

  // Se o modem estiver em sleep, não precisa desligar o RF (evita reinício do rádio)
  if (!modemPowerCut) {
    sleep(disableRF);
  }
  // Libera a UART e o pino DTR para o estado desejado antes do deep sleep
  // Usa hwSerial explícito ou cai automaticamente no ponteiro salvo via attachHardwareSerial()
  HardwareSerial* targetSerial = hwSerial ? hwSerial : _hwSerial;
  _serialAT.flush();
  if (targetSerial) {
    targetSerial->end();
  }

  #if defined(ESP32)
  // Se o ESP32 acordar de um deep sleep, não incrementa bootCount nem altera msgSeq/failCount
    g_rtcState.magic         = LITEGSM_RTC_MAGIC;
    g_rtcState.msgSeq        = _msgSeq;
    g_rtcState.failCount     = _failCount;
    g_rtcState.modemSleeping = true;

    // Configura os pinos para o estado desejado antes do deep sleep
    if (modemPowerCut) {
      lockPinHighZ(_cfg.dtrPin);
      lockPinHighZ(_cfg.uartTxPin);
      lockPinHighZ(_cfg.uartRxPin);
    } else {
      lockPinState(_cfg.dtrPin, _cfg.dtrSleepLevel);
      lockPinState(_cfg.uartTxPin, HIGH);
      lockPinHighZ(_cfg.uartRxPin);
    }

    gpio_deep_sleep_hold_en();
    _holdsReleased = false;
  #endif
  return true;
}

void LiteGSM::pulsePowerKey()
{
  // por padrao nao se usa porque o mod and-global aterra o PWRK KEY

  // Pulsa o PWRKEY do A7670 para forçar boot (ou reset) do modem
  if (_cfg.pwrKeyPin < 0) {
    softResetModem();
    return;
  }

  _expectingReboot    = true;

  // Pulso de 300ms no PWRKEY (nível alto) seguido de 1s de espera
  logf("[LiteGSM] Pulsando PWRKEY (GPIO %d)...\n", _cfg.pwrKeyPin);
  pinMode(_cfg.pwrKeyPin, OUTPUT);
  digitalWrite(_cfg.pwrKeyPin, HIGH);
  safeDelay(300);
  digitalWrite(_cfg.pwrKeyPin, LOW);
  safeDelay(_cfg.pwrPulseMs);
  digitalWrite(_cfg.pwrKeyPin, HIGH);
  safeDelay(_cfg.bootStabMs);

  drainURCs();
  _expectingReboot = false;

  // zera flags
  _mqttServiceStarted = false;
  _baseConfigApplied = false;
  _diag.mqttConnected = false;
}

bool LiteGSM::softResetModem()
{
  // Executa soft reset do modem via AT+CRESET (não reinicia o ESP32)
  logf("[LiteGSM] Aplicando Reset de Software (AT+CRESET)...\n");

  _mqttServiceStarted = false;
  _diag.mqttConnected = false;
  _isSleeping         = false;
  _expectingReboot    = true;
  _baseConfigApplied  = false;

  if (_cfg.dtrPin >= 0) {
    digitalWrite(_cfg.dtrPin, _cfg.dtrWakeLevel);
  }

  drainURCs();
  _serialAT.println("AT+CRESET");

  // Aguarda o modem reiniciar e responder com "OK" (timeout de 25s)
  uint32_t start = millis();

  safeDelay(3000); // Aguarda o módulo realmente cair antes de testar AT

  while ((uint32_t)(millis() - start) < 25000UL) {
    safeDelay(1000);
    if (sendATExpect("", "OK", 1000)) {
      logf("[LiteGSM] Modem reiniciado apos AT+CRESET.\n");
      safeDelay(1500); // Estabilização interna pós-boot

      drainURCs();
      _expectingReboot = false;
      return applyBaseModemSettings();
    }
  }
  logf("[LiteGSM] ERRO: Modem nao respondeu apos AT+CRESET.\n");
  _expectingReboot = false;
  return false;
}

bool LiteGSM::applyBaseModemSettings()
{
  sendATExpect("E0", "OK", 2000);             // Desabilita eco
  sendATExpect("+CMEE=2", "OK", 2000);        // Habilita erros detalhados
  sendATExpect("+CNMP=38", "OK", 2000);       // LTE Only
  sendATExpect("+CSCLK=0", "OK", 1500);       // Desativa sleep do modem (DTR)
  sendATExpect("+CEDRXS=0", "OK", 1500);      // Desativa eDRX (evita sleep profundo do modem)
  sendATExpect("+CPSMS=0", "OK", 1500);       // Desativa PSM (evita sleep profundo do modem)
  sendATExpect("+CTZR=0", "OK", 1500);        // Desativa TZ auto (evita UTC errada em reboot)
  sendATExpect("+CTZU=1", "OK", 1500);        // Habilita TZ update via NITZ (evita UTC errada em reboot)

  // Só aciona CFUN=1 se o rádio já NÃO estiver em 1 (evita reinício desnecessário do RF)
  if (!checkRadioCFUN()) {
    logf("[LiteGSM] Ativando radio (AT+CFUN=1)...\n");
    if (!sendATExpect("+CFUN=1", "OK", 10000)) {
      _diag.lastStatus = LiteGSMStatus::ERR_RADIO_OFF;
      return false;
    }
    safeDelay(_cfg.cfunStabMs);
  }
  // Se o SIM não estiver pronto, falha crítica (AT+CPIN=READY)
  if (!checkSIM(10000UL)) {
    _diag.lastStatus = LiteGSMStatus::ERR_SIM_NOT_READY;
    return false;
  }

  // aplica cipsendmode=1 enquanto pilha netopen ainda está fechada
  if (sendATQuery("+NETOPEN?", 2000).indexOf("+NETOPEN: 1") < 0) {
    configureSafeTcpParams();
  }

  _baseConfigApplied = true;
  _diag.lastStatus   = LiteGSMStatus::OK;
  setState(LiteGSMState::NET_DISCONNECTED);
  return true;
}


bool LiteGSM::begin()
{
  // funcao responsavel por iniciar o modem e sequencia de mensagens
  if (_cfg.pwrKeyPin >= 0) {
    pinMode(_cfg.pwrKeyPin, OUTPUT);
    digitalWrite(_cfg.pwrKeyPin, HIGH);
  }
  if (_cfg.dtrPin >= 0) {
    pinMode(_cfg.dtrPin, OUTPUT);
    digitalWrite(_cfg.dtrPin, _cfg.dtrWakeLevel);
  }
  if (_resolvedClientId.isEmpty()) {
    _resolvedClientId = buildDefaultClientId();
  }

  // atualiza flags inicializacao
  _isSleeping         = false;
  _expectingReboot    = true;
  _baseConfigApplied  = false;
  _mqttServiceStarted = false;
  _diag.mqttConnected = false;

  drainURCs();
  safeDelay(_cfg.energyStabMs);

  // Tenta sincronizar a UART com o modem (AT -> OK)
  bool synced = false;
  for (int i = 0; i < 10; i++) {
    if (sendATExpect("", "OK", 1000)) {
      synced = true;
      break;
    }
    safeDelay(250);
  }

  // Se a UART não responder, tenta primeiro resgate escalonado (DTR / Serial1 / CRESET)
  if (!synced) {
    logf("[LiteGSM] UART sem resposta no boot. Acionando rescueUART()...\n");
    synced = rescueUART();
  }

  // Último recurso no boot caso haja PWRKEY físico ligado
  if (!synced && _cfg.pwrKeyPin >= 0) {
    pulsePowerKey();
    synced = checkUART(true);
  }

  if (!synced) {
    _diag.lastStatus = LiteGSMStatus::ERR_UART_NO_RESPONSE;
    logf("[LiteGSM] FALHA CRITICA: UART inacessivel.\n");
    _expectingReboot = false;
    return false;
  }

  // Aplica configurações básicas (evita duplicar se softResetModem dentro de rescueUART já aplicou)
  if (!_baseConfigApplied && !applyBaseModemSettings()) {
    _expectingReboot = false;
    return false;
  }

  logf("[LiteGSM] Modem pronto | ClientID: %s\n", _resolvedClientId.c_str());
  _expectingReboot = false;
  return true;
}



bool LiteGSM::beginOrResume()
{
  // funcao responsavel por iniciar o modem ou retomar de deep sleep (ESP32)
  #if defined(ESP32)

  // Se o ESP32 acordou de deep sleep, retoma estado do modem e sequencia de mensagens
    if (isWakingFromDeepSleep()) {
      
      g_rtcState.bootCount++;
      _msgSeq    = g_rtcState.msgSeq;
      _failCount = g_rtcState.failCount;

      // Se o clientId não foi definido, gera um clientId determinístico baseado no MAC do ESP32
      if (_resolvedClientId.isEmpty()) {
        _resolvedClientId = (_cfg.clientId && strlen(_cfg.clientId) > 0)
                            ? String(_cfg.clientId) : buildDefaultClientId();
      }

      logf("[LiteGSM] Wakeup de Deep Sleep (boot #%lu | msgSeq=%u)\n", g_rtcState.bootCount, _msgSeq);

      // Se o modem estava dormindo, tenta acordar via DTR (AT+CSCLK=1)
      if (!_holdsReleased) {
        releaseSleepPinHolds(false);
      } else if (_cfg.dtrPin >= 0) {
        digitalWrite(_cfg.dtrPin, _cfg.dtrWakeLevel);
      }
      _isSleeping = false;
      safeDelay(_cfg.dtrWakeStabMs);
      drainURCs();

      // Se a UART responder (direto ou via rescueUART), evita cold boot completo
      bool uartOk = checkUART(true) || rescueUART();
      if (uartOk) {
        sendATExpect("+CSCLK=0", "OK", 1500);     // Desativa sleep do modem

        // Verifica se o modem preservou a configuração em RAM durante o Deep Sleep do ESP32
        bool configIntact = (sendATQuery("+CMEE?", 1500).indexOf("+CMEE: 2") >= 0);
        if (configIntact) {
          _baseConfigApplied = true;
          if (!checkRadioCFUN()) {
            sendATExpect("+CFUN=1", "OK", 10000);
            safeDelay(_cfg.cfunStabMs);
          }
        } else {
          _diag.unexpectedReboots++;
          _mqttServiceStarted = false;
          _diag.mqttConnected = false;
          logf("[LiteGSM] Modem reiniciou durante Deep Sleep do ESP32 -> reaplicando configuracoes.\n");
          if (!applyBaseModemSettings()) return false;
        }

        g_rtcState.modemSleeping = false;
        // Valida LTE + PDP + IP (evita falso NET_READY por IP em cache apos CFUN=4)
        bool netOk = checkLteRegistration() && checkPDPContext(false) && checkIP();
        setState(netOk ? LiteGSMState::NET_READY : LiteGSMState::NET_DISCONNECTED);
        logf("[LiteGSM] Modem acordou intacto via DTR!\n");
        return true;
      }

      // Se a UART não responder nem após rescueUART, executa boot completo
      logf("[LiteGSM] Sem resposta apos DTR wake/rescue. Executando boot completo...\n");
      return begin();
    }
    // Se não for wakeup de deep sleep, inicializa o modem normalmente
    g_rtcState.magic         = LITEGSM_RTC_MAGIC;
    g_rtcState.bootCount     = 1;
    g_rtcState.msgSeq        = 0;
    g_rtcState.failCount     = 0;
    g_rtcState.modemSleeping = false;
    if (!_holdsReleased) {
      releaseSleepPinHolds(false);
    }
  #endif
  return begin();
}


bool LiteGSM::configureSafeTcpParams()
{
  // Configura parâmetros TCP seguros ANTES do AT+NETOPEN (CIPSENDMODE=1, CIPTIMEOUT)
  bool okMode = sendATExpect("+CIPSENDMODE=1", "OK", 2000);
  sendATExpect("+CIPTIMEOUT=75000,15000,20000", "OK", 2000);

  // Verifica se o modo CIPSENDMODE foi aplicado corretamente
  int modeRead = -1;
  checkCipSendMode(&modeRead);
  logf("[LiteGSM] TCP Seguro -> CIPSENDMODE=%d (%s)\n", modeRead, okMode ? "OK" : "FAIL");
  return okMode;
}


bool LiteGSM::connectNetwork(uint32_t netTimeoutMs, bool forceReconnect)
{
  // Conecta à rede celular (LTE) e ativa GPRS/APN
  if (_isSleeping) {
    if (!wake(false)) return false;
  }
  // Se a UART não responder, tenta resgate escalonado
  if (!checkUART(true)) return false;

  // Se o rádio estiver desligado, liga o rádio (CFUN=1)
  if (!checkRadioCFUN()) {
    logf("[LiteGSM] Radio desligado. Ligando radio (AT+CFUN=1)...\n");
    if (!sendATExpect("+CFUN=1", "OK", 10000)) {
      _diag.lastStatus = LiteGSMStatus::ERR_RADIO_OFF;
      setState(LiteGSMState::NET_DISCONNECTED);
      logf("[LiteGSM] FALHA ao ligar radio.\n");
      return false;
    }
    safeDelay(_cfg.cfunStabMs);
  }

  // Se não for reconexão forçada e LTE + PDP + IP já estiverem íntegros, evita AT+NETCLOSE desnecessário da TinyGSM
  if (!forceReconnect && checkLteRegistration() && checkPDPContext(false) && checkIP()) {
    setState(LiteGSMState::NET_READY);
    logf("[LiteGSM] Rede ja ativa (mantida)! IP: %s | CSQ: %d\n", _diag.localIP.c_str(), getSignalQuality());
    return true;
  }

  // Aguarda registro LTE alimentando o Watchdog (substitui _modem.waitForNetwork)
  logf("[LiteGSM] Aguardando registro LTE...\n");
  bool lteOk = false;
  uint32_t netStart = millis();
  while ((uint32_t)(millis() - netStart) < netTimeoutMs) {
    if (_state == LiteGSMState::MODEM_REBOOTED) {
      logf("[LiteGSM] Modem reiniciou no registro LTE. Estabilizando e reaplicando config...\n");
      safeDelay(_cfg.bootStabMs);
      if (!applyBaseModemSettings()) return false;
    }
    if (checkLteRegistration()) {
      lteOk = true;
      break;
    }
    safeDelay(1000);
  }
  if (!lteOk) {
    _diag.lastStatus = LiteGSMStatus::ERR_NOT_REGISTERED_LTE;
    setState(LiteGSMState::NET_DISCONNECTED);
    logf("[LiteGSM] FALHA no registro LTE.\n");
    return false;
  }

  // Fecha rede anterior se estiver aberta (garante CIPSENDMODE=1 aceito antes do +NETOPEN)
  if (forceReconnect || checkNetOpen()) {
    drainURCs();
    sendATRaw("+NETCLOSE");
    waitResponseSafe(15000UL, nullptr, "+NETCLOSE:", "ERROR", "+CME ERROR:");
  }

  // Configura APN/PDP e abre pilha TCP/IP com proteção de Watchdog (substitui _modem.gprsConnect)
  logf("[LiteGSM] Conectando APN: %s\n", _cfg.apn);
  char cmd[160];
  if (_cfg.gprsUser && strlen(_cfg.gprsUser) > 0) {
    snprintf(cmd, sizeof(cmd), "+CGAUTH=1,0,\"%s\",\"%s\"",
             _cfg.gprsUser, _cfg.gprsPass ? _cfg.gprsPass : "");
    sendATExpect(cmd, "OK", 2000);
  }
  snprintf(cmd, sizeof(cmd), "+CGDCONT=1,\"IP\",\"%s\",\"0.0.0.0\",0,0", _cfg.apn);
  sendATExpect(cmd, "OK", 2000);
  sendATExpect("+CIPMODE=0", "OK", 2000);

  // Configura CIPSENDMODE=1 ANTES do +NETOPEN
  configureSafeTcpParams();
  sendATExpect("+CIPCCFG=10,0,0,0,1,0,75000", "OK", 2000);

  if (!sendATExpect("+CGACT=1,1", "OK", 30000UL) && !checkPDPContext(false)) {
    _diag.lastStatus = LiteGSMStatus::ERR_PDP_INACTIVE;
    setState(LiteGSMState::NET_DISCONNECTED);
    logf("[LiteGSM] FALHA ao conectar GPRS/APN (CGACT).\n");
    return false;
  }

  drainURCs();
  sendATRaw("+NETOPEN");
  int8_t rNet = waitResponseSafe(30000UL, nullptr, "+NETOPEN: 0", "ERROR", "+CME ERROR:");
  if (rNet != 1 && !checkNetOpen()) {
    _diag.lastStatus = LiteGSMStatus::ERR_NET_CLOSED;
    setState(LiteGSMState::NET_DISCONNECTED);
    logf("[LiteGSM] FALHA ao abrir rede (+NETOPEN).\n");
    return false;
  }

  // TCP Keep-Alive aplicado após a abertura de rede
  sendATExpect("+CTCPKA=1,30,3,10", "OK", 2000);

  // verifica se o IP foi obtido corretamente (AT+CIFSR)
  if (!checkIP()) {
    _diag.lastStatus = LiteGSMStatus::ERR_INVALID_IP;
    setState(LiteGSMState::NET_DISCONNECTED);
    return false;
  }
  // Atualiza estado interno e FSM
  setState(LiteGSMState::NET_READY);
  logf("[LiteGSM] Rede pronta! IP: %s | CSQ: %d\n", _diag.localIP.c_str(), getSignalQuality());
  return true;
}


bool LiteGSM::disconnectNetwork()
{
  // Desconecta GPRS e encerra sessão MQTT (se houver)
  mqttDisconnect(true);   // Aqui sim encerra serviço MQTT
  setState(LiteGSMState::NET_DISCONNECTED);
  drainURCs();
  sendATRaw("+NETCLOSE");
  return (waitResponseSafe(15000UL, nullptr, "+NETCLOSE: 0", "ERROR", "+CME ERROR:") == 1);
}


bool LiteGSM::sleep(bool disableRF)
{
  // coloca o modem em modo sleep (CSCLK=1) e opcionalmente desliga o rádio (CFUN=4)

  // Se o modem estiver em sleep, não faz nada
  if (_isSleeping) {  
    logf("[LiteGSM] Modem ja esta em Sleep.\n");
    return true;
  }
  logf("[LiteGSM] Entrando em Sleep (disableRF=%d | dtrSleepLevel=%u)...\n", disableRF, _cfg.dtrSleepLevel);

  // Encerra apenas a sessão MQTT (mantém CMQTTSTART salvo se stopMqttOnSleep==false)
  mqttDisconnect(_cfg.stopMqttOnSleep);

  // Desliga o rádio (CFUN=4) se solicitado
  if (disableRF) {
    drainURCs();
    sendATRaw("+NETCLOSE");
    waitResponseSafe(10000UL, nullptr, "+NETCLOSE:", "ERROR", "+CME ERROR:");
    safeDelay(400);
    if (!sendATExpect("+CFUN=4", "OK", 4000)) {
      logf("[LiteGSM] Aviso: CFUN=4 falhou.\n");
    }
  }
  // Ativa controle DTR Sleep
  if (!sendATExpect("+CSCLK=1", "OK", 2000)) {
    logf("[LiteGSM] ERRO: CSCLK=1 rejeitado.\n");
    return false;
  }
  // Se o pino DTR estiver configurado, coloca o nível de sono e aguarda estabilização
  if (_cfg.dtrPin >= 0) {
    pinMode(_cfg.dtrPin, OUTPUT);
    digitalWrite(_cfg.dtrPin, _cfg.dtrSleepLevel);
    safeDelay(300); // Margem para o modem entrar em idle e suspender a UART
  }
  // Marca estado interno de sono e atualiza FSM
  _isSleeping = true;
  setState(LiteGSMState::SLEEPING);
  logf("[LiteGSM] Modem colocado em Sleep.\n");
  return true;
}

bool LiteGSM::sleepKeepingNetwork(bool stopMqttService)
{
  // Desconecta apenas a sessão MQTT (sem socket TCP firmado), mantendo GPRS/LTE ativos e colocando o modem em sleep
  if (_isSleeping) {
    logf("[LiteGSM] Modem ja esta em Sleep.\n");
    return true;
  }

  drainURCs();
  if (_state == LiteGSMState::MODEM_REBOOTED) {
    logf("[LiteGSM] Sleep abortado: modem reiniciou.\n");
    return false;
  }

  logf("[LiteGSM] Desconectando MQTT e entrando em Sleep mantendo GPRS/LTE (stopMqttService=%d)...\n", stopMqttService);

  // Encerra sessão MQTT e libera o client_index 0 (fecha o socket TCP com o broker)
  mqttDisconnect(stopMqttService);
  safeDelay(400); // Margem para o encerramento TCP (FIN/ACK) antes de suspender a UART
  drainURCs();

  // Ativa controle DTR Sleep (CSCLK=1) com 1 retentativa se o modem ainda estiver finalizando TCP
  bool csclkOk = sendATExpect("+CSCLK=1", "OK", 2000);
  if (!csclkOk && _state != LiteGSMState::MODEM_REBOOTED) {
    safeDelay(400);
    drainURCs();
    csclkOk = sendATExpect("+CSCLK=1", "OK", 2000);
  }
  if (!csclkOk) {
    logf("[LiteGSM] ERRO: CSCLK=1 rejeitado.\n");
    return false;
  }

  // Se o pino DTR estiver configurado, coloca o nível de sono e aguarda estabilização
  if (_cfg.dtrPin >= 0) {
    pinMode(_cfg.dtrPin, OUTPUT);
    digitalWrite(_cfg.dtrPin, _cfg.dtrSleepLevel);
    safeDelay(300); // Margem para o modem entrar em idle e suspender a UART
  }
  // Marca estado interno de sono e atualiza FSM
  _isSleeping = true;
  setState(LiteGSMState::SLEEPING);
  logf("[LiteGSM] Modem em Sleep com GPRS/LTE preservados (sem socket MQTT).\n");
  return true;
}

bool LiteGSM::wake(bool wakeRF)
{
  // Se o modem estiver em sleep, acorda via DTR e reativa a UART
  logf("[LiteGSM] Acordando modem (wakeRF=%d | dtrWakeLevel=%u)...\n", wakeRF, _cfg.dtrWakeLevel);
  
  // Se o modem estiver em sleep, acorda via DTR e reativa a UART
  if (_cfg.dtrPin >= 0) {
    pinMode(_cfg.dtrPin, OUTPUT);
    digitalWrite(_cfg.dtrPin, _cfg.dtrWakeLevel);
    safeDelay(_cfg.dtrWakeStabMs); // 300 ms p/ clock UART estabilizar
  }

  _isSleeping = false;
  drainURCs();

  if (_state == LiteGSMState::MODEM_REBOOTED) {
    uint32_t elapsed = (uint32_t)(millis() - _rebootDetectedMs);
    if (elapsed < _cfg.bootStabMs) {
      safeDelay(_cfg.bootStabMs - elapsed);
    }
    drainURCs();
  }

  // Se a UART não responder, tenta resgate escalonado (ESC/Ctrl-Z, pulso SLEEP, reinicio Serial1, soft reset)
  if (!checkUART(true)) {
    if (!rescueUART()) {
      setState(LiteGSMState::RECOVERING);
      return false;
    }
  }

  // Desativa controle DTR Sleep (CSCLK=0) para evitar que o modem volte a dormir sozinho
  sendATExpect("+CSCLK=0", "OK", 1500);

  // Detecta tanto reboot anunciado (RDY) quanto reboot silencioso ocorrido durante o sleep
  bool configLost = (sendATQuery("+CMEE?", 1500).indexOf("+CMEE: 2") < 0);
  if (!_baseConfigApplied || _state == LiteGSMState::MODEM_REBOOTED ||
      _state == LiteGSMState::UNINITIALIZED || configLost)
  {
    if (configLost && _baseConfigApplied) {
      _diag.unexpectedReboots++;
      _mqttServiceStarted = false;
      _baseConfigApplied  = false;
      _diag.mqttConnected = false;
      logf("[LiteGSM] [WAKE] Reboot silencioso durante sleep detectado (CMEE resetado)!\n");
    } else {
      logf("[LiteGSM] Modem sem configuracao base: reaplicando configuracoes.\n");
    }
    if (!applyBaseModemSettings()) return false;
  }

  // Se wakeRF=true ou o rádio estiver desligado, liga o rádio (CFUN=1)
  if (wakeRF || !checkRadioCFUN()) {
    if (!sendATExpect("+CFUN=1", "OK", 10000)) {
      _diag.lastStatus = LiteGSMStatus::ERR_RADIO_OFF;
      return false;
    }
    safeDelay(_cfg.cfunStabMs);
  }

  // Atualiza estado de rede validando LTE + PDP + IP (evita falso positivo de IP em cache)
  _lastHealthCheckMs = millis();
  bool netOk = checkLteRegistration() && checkPDPContext(false) && checkIP();
  setState(netOk ? LiteGSMState::NET_READY : LiteGSMState::NET_DISCONNECTED);
  return true;
}


bool LiteGSM::checkUART(bool attemptSync)
{
  // essa funcao verifica se a UART do modem responde a AT (OK) dentro do timeout
  if (sendATExpect("", "OK", 1000)) {
    _uartFails = 0;
    _diag.uartOk = true;
    return true;
  }

  // Tenta sincronizar a UART enviando AT repetidamente (caso o parser do A7670 tenha travado)
  if (attemptSync) {
    for (int i = 0; i < ATTEMPTS_SYNC_UART; i++) {
      _serialAT.print("AT\r\n");
      safeDelay(150);
      if (sendATExpect("", "OK", 1000)) {
        _uartFails = 0;
        _diag.uartOk = true;
        return true;
      }
    }
  }
  // Se não conseguiu sincronizar, incrementa contador de falhas e retorna erro
  _uartFails++;
  _diag.uartOk = false;
  _diag.lastStatus = LiteGSMStatus::ERR_UART_NO_RESPONSE;
  logf("[LiteGSM] [DIAG] UART Timeout (%u/%u)\n", _uartFails, ATTEMPTS_SYNC_UART);
  return false;
}


bool LiteGSM::rescueUART()
{
  logf("[LiteGSM] [RESCUE] Iniciando resgate escalonado da UART (BK-A7670)...\n");

  // escapa de eventual prompt travado (CMQTTPAYLOAD / modo dados)
  _serialAT.write(0x1B); // ESC
  _serialAT.write(0x1A); // Ctrl-Z
  _serialAT.print("\r\n");
  safeDelay(300);
  drainURCs();
  if (sendATExpect("", "OK", 1000)) {
    logf("[LiteGSM] [RESCUE] UART destravou apos ESC/Ctrl-Z!\n");
    return true;
  }

  // pulsa pino S (SLEEP via Q4) para acordar caso tenha caido em CSCLK=1
  if (_cfg.dtrPin >= 0) {
    pinMode(_cfg.dtrPin, OUTPUT);
    digitalWrite(_cfg.dtrPin, _cfg.dtrSleepLevel);
    safeDelay(150);
    digitalWrite(_cfg.dtrPin, _cfg.dtrWakeLevel);
    safeDelay(400);
    drainURCs();
    if (sendATExpect("", "OK", 1000)) {
      sendATExpect("+CSCLK=0", "OK", 1500);
      logf("[LiteGSM] [RESCUE] UART acordou apos pulso no pino S (SLEEP)!\n");
      return true;
    }
  }

  // reinicia o periferico UART1 no ESP32 (limpa framing error / buffer travado)
  if (_hwSerial && _cfg.uartRxPin >= 0 && _cfg.uartTxPin >= 0) {
    logf("[LiteGSM] [RESCUE] Reiniciando driver Serial1 do ESP32...\n");
    _hwSerial->end();
    safeDelay(200);
    _hwSerial->begin(_uartBaud, SERIAL_8N1, _cfg.uartRxPin, _cfg.uartTxPin);
    safeDelay(200);
    drainURCs();
    if (sendATExpect("", "OK", 1000)) {
      logf("[LiteGSM] [RESCUE] UART recuperada apos reinicio da Serial1!\n");
      return true;
    }
  }
  // Passo 4: Tenta reset por software (caso apenas o parser tenha ficado lento)
  if (softResetModem()) {
    return true;
  }
  // ultimo caso, n deu certo
  return false;
}

bool LiteGSM::checkRadioCFUN()
{
  // essa funcao verifica se o radio do modem está ativo (CFUN=1)
  String res = sendATQuery("+CFUN?", 2000);
  _diag.radioOn = (res.indexOf("+CFUN: 1") >= 0);

  // 
  if (!_diag.radioOn) {
    _diag.lastStatus = LiteGSMStatus::ERR_RADIO_OFF;
    logf("[LiteGSM] [DIAG] Radio inativo: %s\n", res.c_str());
  }
  return _diag.radioOn;
}

bool LiteGSM::checkSIM(uint32_t timeoutMs)
{
  // essa funcao verifica se o SIM está pronto (SIM_READY) dentro do timeout
  uint32_t start = millis();

  while ((uint32_t)(millis() - start) < timeoutMs) {
    if (sendATQuery("+CPIN?", 2000).indexOf("+CPIN: READY") >= 0) {
      _diag.simReady = true;
      return true;
    }
    safeDelay(400);
  }
  _diag.simReady = false;
  _diag.lastStatus = LiteGSMStatus::ERR_SIM_NOT_READY;
  logf("[LiteGSM] [DIAG] SIM nao pronto! Resposta CPIN: '%s'\n", sendATQuery("+CPIN?", 2000).c_str());
  return false;
}

bool LiteGSM::checkSignal(int* outCsq)
{
  // essa funcao verifica se o sinal do modem é suficiente para operar (CSQ >= minCsq)
  int csq = getSignalQuality();
  _diag.csq = csq;

  if (outCsq) *outCsq = csq;

  // CSQ=99 -> sinal desconhecido, CSQ < minCsq -> sinal insuficiente
  if (csq == 99 || csq < _cfg.minCsq) {
    _diag.lastStatus = LiteGSMStatus::ERR_SIGNAL_TOO_LOW;
    logf("[LiteGSM] [DIAG] Sinal insuficiente: CSQ=%d (min=%u)\n", csq, _cfg.minCsq);
    return false;
  }
  return true;
}

bool LiteGSM::checkLteRegistration(int* outStat)
{
  // essa funcao verifica se o modem está registrado na rede LTE (CEREG=1 ou 5)
  String res = sendATQuery("+CEREG?", 2000);
  int stat = -1;
  int comma = res.indexOf(',');

  if (comma >= 0) stat = res.substring(comma + 1).toInt();

  _diag.ceregStat = stat;

  if (outStat) *outStat = stat;

  // CEREG=1 -> Registered, home network
  // CEREG=5 -> Registered, roaming
  bool ok = (stat == 1 || stat == 5);
  if (!ok) {
    _diag.lastStatus = LiteGSMStatus::ERR_NOT_REGISTERED_LTE;
    logf("[LiteGSM] [DIAG] Nao registrado LTE (CEREG=%d)\n", stat);
  }
  return ok;
}

bool LiteGSM::checkPDPContext(bool autoReactivate)
{
  // essa funcao verifica se o contexto PDP 1 está ativo no modem (CGACT=1,1)
  String res = sendATQuery("+CGACT?", 2000);
  bool active = (res.indexOf("+CGACT: 1,1") >= 0);

  // Se o contexto PDP estiver inativo, tenta reativar automaticamente se permitido
  if (!active && autoReactivate) {
    logf("[LiteGSM] [RECOVERY] Reativando PDP 1...\n");
    if (sendATExpect("+CGACT=1,1", "OK", 10000)) active = true;
  }
  _diag.pdpActive = active;
  if (!active) {
    _diag.lastStatus = LiteGSMStatus::ERR_PDP_INACTIVE;
    logf("[LiteGSM] [DIAG] Contexto PDP inativo.\n");
  }
  return active;
}

bool LiteGSM::checkIP(String* outIp)
{
  // verifica se o ip atribuido pela operadora é valido (priv)
  String ip = getLocalIP();
  ip.trim();

  // Se o IP estiver vazio ou for "0.0.0.0", tenta obter o IP via AT+CGPADDR
  if (ip.isEmpty() || ip == "0.0.0.0")
  {
    // Se o contexto PDP não estiver ativo, tenta reativar automaticamente
    String res = sendATQuery("+CGPADDR=1", 2000);
    int comma = res.indexOf(',');

    // Se o IP estiver presente na resposta, extrai o IP e remove aspas e quebras de linha
    if (comma >= 0) {
      ip = res.substring(comma + 1);
      ip.replace("\"", "");
      int nl = ip.indexOf('\r');
      if (nl < 0) nl = ip.indexOf('\n');
      if (nl > 0) ip = ip.substring(0, nl);
      ip.trim();
    }
  }

  _diag.localIP = ip;
  if (outIp) *outIp = ip;

  bool valid = (!ip.isEmpty() && ip != "0.0.0.0" && ip.indexOf('.') > 0);
  if (!valid) {
    _diag.lastStatus = LiteGSMStatus::ERR_INVALID_IP;
    logf("[LiteGSM] [DIAG] IP Invalido: '%s'\n", ip.c_str());
  }
  return valid;
}

bool LiteGSM::checkNetOpen()
{
  // essa funcao verifica se a camada de rede do modem está aberta (NETOPEN=1)
  String res = sendATQuery("+NETOPEN?", 2000);
  _diag.netOpen = (res.indexOf("+NETOPEN: 1") >= 0);
  if (!_diag.netOpen) _diag.lastStatus = LiteGSMStatus::ERR_NET_CLOSED;
  return _diag.netOpen;
}

bool LiteGSM::checkCipSendMode(int* outMode)
{
  // essa funcao verifica se o modem está em modo de envio TCP seguro (CIPSENDMODE=1)
  String res = sendATQuery("+CIPSENDMODE?", 2000);
  int mode = -1;
  int idx = res.indexOf("+CIPSENDMODE:");

  if (idx >= 0) mode = res.substring(idx + 13).toInt();

  _diag.cipSendMode = mode;
  if (outMode) *outMode = mode;
  return (mode == 1);
}

bool LiteGSM::checkTcpSocketOpen(uint8_t mux)
{
  // essa funcao verifica se o socket TCP mux está aberto no modem (CIPOPEN)
  String res = sendATQuery("+CIPOPEN?", 2000);
  String prefix = "+CIPOPEN: " + String(mux) + ",\"TCP\"";    // cipopen: 0,"TCP","mqtt.example.com",1883,1
  bool open = (res.indexOf(prefix) >= 0);

  // Se o socket não estiver aberto, atualiza status de erro e loga
  if (!open) {
    _diag.lastStatus = LiteGSMStatus::ERR_TCP_SOCKET_DEAD;
    logf("[LiteGSM] [DIAG] Socket TCP mux=%u fechado.\n", mux);
  }
  return open;
}

bool LiteGSM::checkTcpAckBuffer(uint8_t mux, uint32_t maxUnackedBytes)
{
  // essa funcao verifica se o buffer de envio TCP do modem está congestionado (bytes não reconhecidos)

  char cmd[24];
  snprintf(cmd, sizeof(cmd), "+CIPACK=%u", mux);
  String res = sendATQuery(cmd, 2000);

  int idx = res.indexOf("+CIPACK:");
  if (idx < 0) return false;

  String vals = res.substring(idx + 8);
  vals.trim();
  int c1 = vals.indexOf(',');
  int c2 = vals.indexOf(',', c1 + 1);
  if (c1 < 0 || c2 < 0) return false;

  _diag.tcpSentBytes    = vals.substring(0, c1).toInt();
  _diag.tcpAckBytes     = vals.substring(c1 + 1, c2).toInt();
  _diag.tcpUnackedBytes = vals.substring(c2 + 1).toInt();

  // Se o número de bytes não reconhecidos for maior que o limite, considera congestionado
  if (_diag.tcpUnackedBytes > maxUnackedBytes) {
    _diag.lastStatus = LiteGSMStatus::ERR_TCP_BUFFER_CONGESTED;
    return false;
  }
  return true;
}

LiteGSMStatus LiteGSM::preFlightCheck(bool checkMqtt, bool checkRawTcp, uint8_t tcpMux)
{
  #if defined(ESP32)
    _diag.freeHeap = ESP.getFreeHeap();
  #endif

  if (_isSleeping) {
    _diag.lastStatus = LiteGSMStatus::ERR_MODEM_SLEEPING;
    return _diag.lastStatus;
  }
  // 
  drainURCs();
  if (_state == LiteGSMState::MODEM_REBOOTED) {
    _diag.lastStatus = LiteGSMStatus::ERR_MODEM_REBOOTED;
    return _diag.lastStatus;
  }

  if (!checkUART(true))        return _diag.lastStatus;   // Se a UART não responder, não adianta checar nada
  if (!checkRadioCFUN())       return _diag.lastStatus;   // Se o rádio estiver desligado, não adianta checar nada
  if (!checkSIM(3000))         return _diag.lastStatus;   // Se o SIM não estiver pronto, não adianta checar nada
  if (!checkSignal())          return _diag.lastStatus;   // Se o sinal estiver fraco, não adianta checar nada
  if (!checkLteRegistration()) return _diag.lastStatus;   //  Se não estiver registrado na rede, não adianta checar nada
  if (!checkPDPContext(false)) return _diag.lastStatus;   // Se o PDP não estiver ativo, não adianta checar nada
  if (!checkIP())              return _diag.lastStatus;   // Se o IP não estiver válido, não adianta checar nada

  // Se o usuário solicitou checagem MQTT, verifica se o serviço está ativo e conectado
  if (checkMqtt && !isMqttReallyConnected()) {
    _diag.lastStatus = LiteGSMStatus::ERR_MQTT_NOT_CONNECTED;
    return _diag.lastStatus;
  }

  // Se o usuário solicitou checagem TCP, verifica se o socket mux está aberto e com buffer de envio saudável
  if (checkRawTcp) {
    if (!checkNetOpen())                  return _diag.lastStatus;
    if (!checkTcpSocketOpen(tcpMux))      return _diag.lastStatus;
    if (!checkTcpAckBuffer(tcpMux, 1024)) return _diag.lastStatus;
  }
  //  
  _diag.lastStatus = LiteGSMStatus::OK;
  return LiteGSMStatus::OK;
}


bool LiteGSM::startMqttServiceClean()
{
  // Se o serviço MQTT já estiver iniciado, não precisa reiniciar
  if (_mqttServiceStarted) {
    return true; // Evita chamar AT+CMQTTSTART repetidamente sem necessidade
  }
  // Se o serviço MQTT não estiver iniciado, inicia-o (ou reinicia caso esteja travado)
  drainURCs();
  sendATRaw("+CMQTTSTART");
  String resp;
  int8_t r = waitResponseSafe(12000UL, &resp, "+CMQTTSTART:", "ERROR", "+CME ERROR:");

  if (r == 1) {
    int idx = resp.indexOf("+CMQTTSTART:");
    int err = (idx >= 0) ? resp.substring(idx + 12).toInt() : -1;
    logf("[LiteGSM] CMQTTSTART (servico local): err=%d (%s)\n", err, decodeMqttError(err));
    _mqttServiceStarted = (err == 0 || err == 23);
    return _mqttServiceStarted;
  }
  if (r == -1 || r == 0) {
    _mqttServiceStarted = false;
    return false;
  }
  // Segundo manual SIMCom: ERROR ocorre se o serviço já estava iniciado
  logf("[LiteGSM] CMQTTSTART ja estava ativo.\n");
  _mqttServiceStarted = true;
  return true;
}

bool LiteGSM::isMqttReallyConnected()
{
  // Verifica se o serviço MQTT está ativo e conectado ao broker
  if (!_mqttServiceStarted) {
    _diag.mqttConnected = false;
    return false;
  }
  // Verifica o status da conexão MQTT
  String res = sendATQuery("+CMQTTCONNECT?", 2000);
  String prefix = "+CMQTTCONNECT: " + String(MQTT_IDX) + ",\"";
  _diag.mqttConnected = (res.indexOf(prefix) >= 0);
  return _diag.mqttConnected;
}

bool LiteGSM::mqttConnect(const char* willTopic, const char* willMsg, uint8_t willQos)
{
  // Se o modem estiver dormindo, não adianta tentar conectar MQTT
  if (_isSleeping) {
    logf("[LiteGSM] MQTT Connect bloqueado: modem em sleep.\n");
    return false;
  }

  // Se já estiver conectado, não precisa reconectar
  if (isMqttReallyConnected()) {
    setState(LiteGSMState::MQTT_READY);
    return true;
  }

  // Se o serviço MQTT não estiver iniciado, inicia-o (ou reinicia caso esteja travado)
  LiteGSMStatus st = preFlightCheck(false, false);
  if (st != LiteGSMStatus::OK) {
    logf("[LiteGSM] MQTT Connect abortado no Pre-Flight: %s\n", statusToString(st));
    _failCount++;
    return false;
  }

  // Se o serviço MQTT não estiver iniciado, inicia-o (ou reinicia caso esteja travado)
  if (!startMqttServiceClean()) {
    _failCount++;
    return false;
  }

  // Libera apenas o client_index 0 caso exista sessão órfã
  sendATExpect("+CMQTTDISC=0,10", "+CMQTTDISC:", 2000);
  sendATExpect("+CMQTTREL=0", "OK", 2000);

  // Configura o client_index 0 com ClientID e TLS (se aplicável)
  uint8_t serverType = _cfg.useTls ? 1 : 0;
  char cmd[256];
  snprintf(cmd, sizeof(cmd), "+CMQTTACCQ=%u,\"%s\",%u",
           MQTT_IDX, _resolvedClientId.c_str(), serverType);
  if (!sendATExpect(cmd, "OK", 3000)) {
    logf("[LiteGSM] FALHA em CMQTTACCQ -> forçando reinicio do servico MQTT.\n");
    _mqttServiceStarted = false;
    _failCount++;
    return false;
  }

  // Configura versão MQTT, timeout e UTF-8
  snprintf(cmd, sizeof(cmd), "+CMQTTCFG=\"version\",%u,4", MQTT_IDX);
  sendATExpect(cmd, "OK", 2000);

  // Timeout de operação (connect/publish/subscribe) entre 20 e 120 segundos
  uint8_t opTo = constrain(_cfg.opTimeoutS, 20, 120);
  snprintf(cmd, sizeof(cmd), "+CMQTTCFG=\"optimeout\",%u,%u", MQTT_IDX, opTo);
  sendATExpect(cmd, "OK", 2000);

  // Força o modem a checar se os tópicos e payloads são UTF-8 válidos (evita travamento do modem)
  snprintf(cmd, sizeof(cmd), "+CMQTTCFG=\"checkUTF8\",%u,0", MQTT_IDX);
  sendATExpect(cmd, "OK", 2000);

  // Configura TLS se aplicável (SSL_CTX index)
  if (_cfg.useTls) {
    snprintf(cmd, sizeof(cmd), "+CMQTTSSLCFG=%u,%u", MQTT_IDX, _cfg.sslCtxIndex);
    sendATExpect(cmd, "OK", 2000);
  }

  // Configura Will Topic e Will Message se fornecidos
  if (willTopic && strlen(willTopic) > 0 && willMsg) {
    snprintf(cmd, sizeof(cmd), "+CMQTTWILLTOPIC=%u,%u", MQTT_IDX, (unsigned)strlen(willTopic));
    if (sendATExpect(cmd, ">", 3000)) {
      _serialAT.write((const uint8_t*)willTopic, strlen(willTopic));
      waitResponseSafe(3000);
    }
    snprintf(cmd, sizeof(cmd), "+CMQTTWILLMSG=%u,%u,%u", MQTT_IDX, (unsigned)strlen(willMsg), willQos);
    if (sendATExpect(cmd, ">", 3000)) {
      _serialAT.write((const uint8_t*)willMsg, strlen(willMsg));
      waitResponseSafe(3000);
    }
  }

  const char* proto = _cfg.useTls ? "ssl" : "tcp";
  uint8_t cleanSess = _cfg.cleanSession ? 1 : 0;

  // Conecta ao broker MQTT com ou sem autenticação
  if (_cfg.mqttUser && strlen(_cfg.mqttUser) > 0) {
    snprintf(cmd, sizeof(cmd), "+CMQTTCONNECT=%u,\"%s://%s:%u\",%u,%u,\"%s\",\"%s\"",
             MQTT_IDX, proto, _cfg.mqttHost, _cfg.mqttPort,
             _cfg.keepAliveS, cleanSess, _cfg.mqttUser, _cfg.mqttPass ? _cfg.mqttPass : "");
  } else {
    snprintf(cmd, sizeof(cmd), "+CMQTTCONNECT=%u,\"%s://%s:%u\",%u,%u",
             MQTT_IDX, proto, _cfg.mqttHost, _cfg.mqttPort,
             _cfg.keepAliveS, cleanSess);
  }

  // conecta ao broker MQTT (timeout de 30s, pois pode demorar dependendo do keepAlive e TLS)
  logf("[LiteGSM] Conectando Broker %s://%s:%u (clean=%u)...\n", proto, _cfg.mqttHost, _cfg.mqttPort, cleanSess);

  // Limpa URCs pendentes antes de enviar o comando
  drainURCs();
  sendATRaw(cmd);

  // Aguardando resposta do modem (30s) com WDT e escuta de URC ativos
  String resp;
  int8_t r = waitResponseSafe(30000UL, &resp, "+CMQTTCONNECT:", "ERROR", "+CME ERROR:");
  if (r == 1) {
    int idx   = resp.indexOf("+CMQTTCONNECT:");
    int comma = (idx >= 0) ? resp.indexOf(',', idx) : -1;
    int err   = (comma >= 0) ? resp.substring(comma + 1).toInt() : -1;
    _diag.lastMqttErr   = err;
    _diag.mqttConnected = (err == 0);

    logf("[LiteGSM] CMQTTCONNECT -> err=%d (%s)\n", err, decodeMqttError(err));
    if (err == 0) {
      _failCount = 0;
      setState(LiteGSMState::MQTT_READY);
      return true;
    }
  } else {
    _diag.mqttConnected = false;
    logf("[LiteGSM] CMQTTCONNECT falhou (r=%d).\n", r);
    drainURCs();
  }

  _failCount++;
  if (_state != LiteGSMState::MODEM_REBOOTED && _state != LiteGSMState::NET_DISCONNECTED) {
    setState(LiteGSMState::NET_READY);
  }
  return false;
}

bool LiteGSM::mqttDisconnect(bool stopService)
{
  // Se o modem estiver dormindo, não adianta tentar desconectar MQTT
  if (_isSleeping) {
    logf("[LiteGSM] MQTT Disconnect bloqueado: modem em sleep.\n");
    return false;
  }

  // Se não estiver conectado, não precisa desconectar
  if (isMqttReallyConnected()) {
    drainURCs();
    sendATRaw("+CMQTTDISC=0,10");
    waitResponseSafe(10000UL, nullptr, "+CMQTTDISC:", "ERROR", "+CME ERROR:");
  }

  // Libera apenas o client_index 0 caso o serviço MQTT esteja iniciado (evita erro antes do 1o connect)
  if (_mqttServiceStarted) {
    sendATExpect("+CMQTTREL=0", "OK", 2000);
  }

  // Encerra serviço MQTT somente quando explicitamente solicitado (ex.: Recuperacao N2/N3)
  if (stopService && _mqttServiceStarted) {
    drainURCs();
    sendATRaw("+CMQTTSTOP");
    waitResponseSafe(5000UL, nullptr, "+CMQTTSTOP:", "ERROR", "+CME ERROR:");
    _mqttServiceStarted = false;
  }

  // Atualiza estado interno e flags de diagnóstico
  _diag.mqttConnected = false;
  if (_state == LiteGSMState::MQTT_READY) {
    setState(LiteGSMState::NET_READY);
  }
  return true;
}


bool LiteGSM::publishQoS1(const char* topic, const String& payload, bool retain, bool skipPreFlight) {
  return publishQoS1(topic, payload.c_str(), payload.length(), retain, skipPreFlight);
}

bool LiteGSM::publishQoS1(const char* topic, const char* payload, size_t len, bool retain, bool skipPreFlight)
{
  // Se o modem estiver dormindo, não adianta tentar publicar MQTT
  if (_isSleeping) {
    logf("[LiteGSM] MQTT Publish bloqueado: modem em sleep.\n");
    return false;
  }

  // Reset flags de diagnóstico para cada tentativa de publicação
  _diag.topicPromptOk   = false;
  _diag.payloadPromptOk = false;

  // Valida parâmetros de entrada
  if (!topic || !payload || len == 0 || len > 10240) {
    _diag.lastStatus = LiteGSMStatus::ERR_PAYLOAD_TOO_LARGE;
    logf("[LiteGSM] [PUB] Abortado: tamanho invalido (%u B)\n", (unsigned)len);
    return false;
  }

  // Na parte 1 (ou publicação única) roda Pre-Flight completo; nos fragmentos 2..N checa apenas sessão MQTT
  if (!skipPreFlight) {
    LiteGSMStatus st = preFlightCheck(true, false);
    if (st != LiteGSMStatus::OK) {
      logf("[LiteGSM] [PUB] Abortado no Pre-Flight -> %s\n", statusToString(st));
      _failCount++;
      return false;
    }
  } else {
    drainURCs();
    if (_state == LiteGSMState::MODEM_REBOOTED) {
      _diag.lastStatus = LiteGSMStatus::ERR_MODEM_REBOOTED;
      _failCount++;
      return false;
    }
    if (!isMqttReallyConnected()) {
      _diag.lastStatus = LiteGSMStatus::ERR_MQTT_NOT_CONNECTED;
      logf("[LiteGSM] [PUB] Sessao MQTT caiu entre fragmentos.\n");
      _failCount++;
      return false;
    }
  }

  char cmd[64];

  // Envia tópico e aguarda prompt '>'
  size_t topicLen = strlen(topic);
  snprintf(cmd, sizeof(cmd), "+CMQTTTOPIC=%u,%u", MQTT_IDX, (unsigned)topicLen);
  if (!sendATExpect(cmd, ">", 3000)) {
    _diag.lastStatus = LiteGSMStatus::ERR_MQTT_TOPIC_REJECTED;
    logf("[LiteGSM] [PUB] Rejeitado prompt '>' em CMQTTTOPIC.\n");
    _failCount++;
    return false;
  }
  _diag.topicPromptOk = true;
  _serialAT.write((const uint8_t*)topic, topicLen);
  if (waitResponseSafe(3000) != 1) {
    _diag.lastStatus = LiteGSMStatus::ERR_MQTT_TOPIC_REJECTED;
    _failCount++;
    return false;
  }

  // Envia payload e aguarda prompt '>'
  snprintf(cmd, sizeof(cmd), "+CMQTTPAYLOAD=%u,%u", MQTT_IDX, (unsigned)len);
  if (!sendATExpect(cmd, ">", 3000)) {
    _diag.lastStatus = LiteGSMStatus::ERR_MQTT_PAYLOAD_REJECTED;
    logf("[LiteGSM] [PUB] Rejeitado prompt '>' em CMQTTPAYLOAD (%u B).\n", (unsigned)len);
    _failCount++;
    return false;
  }
  _diag.payloadPromptOk = true;
  _serialAT.write((const uint8_t*)payload, len);
  if (waitResponseSafe(5000) != 1) {
    _diag.lastStatus = LiteGSMStatus::ERR_MQTT_PAYLOAD_REJECTED;
    _failCount++;
    return false;
  }

  // Envia comando de publicação com timeout e retain
  uint8_t timeoutS = constrain(_cfg.pubTimeoutS, 1, 180);
  snprintf(cmd, sizeof(cmd), "+CMQTTPUB=%u,1,%u,%u", MQTT_IDX, timeoutS, retain ? 1 : 0);
  logf("[LiteGSM] [PUB] Enviando %u B em QoS 1 (timeout=%us)...\n", (unsigned)len, timeoutS);

  // Limpa URCs pendentes e aguarda PUBACK com proteção de WDT e URC
  drainURCs();
  sendATRaw(cmd);
  String resp;
  int8_t r = waitResponseSafe((uint32_t)(timeoutS + 5) * 1000UL, &resp, "+CMQTTPUB:", "ERROR", "+CME ERROR:");

  if (r == 1) {
    int idx   = resp.indexOf("+CMQTTPUB:");
    int comma = (idx >= 0) ? resp.indexOf(',', idx) : -1;
    int err   = (comma >= 0) ? resp.substring(comma + 1).toInt() : -1;
    _diag.lastMqttErr = err;
    logf("[LiteGSM] [PUB] CMQTTPUB: err=%d (%s) | TopicPrompt=%d PayloadPrompt=%d\n",
         err, decodeMqttError(err), _diag.topicPromptOk, _diag.payloadPromptOk);
    if (err == 0) {
      _diag.lastStatus = LiteGSMStatus::OK;
      _failCount = 0;
      return true;
    }
  } else {
    logf("[LiteGSM] [PUB] Timeout/ERROR esperando PUBACK (r=%d).\n", r);
    drainURCs();
  }

  _diag.lastStatus = LiteGSMStatus::ERR_MQTT_PUB_FAILED;
  _failCount++;
  return false;
}

bool LiteGSM::publishSmart(const char* topic, const String& payload, size_t maxChunkOverride)
{
  // Se o modem estiver dormindo, não adianta tentar publicar MQTT
  if (_isSleeping) {
    logf("[LiteGSM] MQTT Publish bloqueado: modem em sleep.\n");
    return false;
  }

  size_t limit = (maxChunkOverride > 0) ? maxChunkOverride : _cfg.maxChunkSize;
  if (limit < 128)  limit = 128;
  if (limit > 9500) limit = 9500;

  // Se o payload for menor ou igual ao limite, publica normalmente (com Pre-Flight completo)
  if (payload.length() <= limit) {
    return publishQoS1(topic, payload, false, false);
  }

  // Se o payload for maior que o limite, fragmenta em partes menores e publica cada parte
  const size_t dataPerChunk = (limit > 64) ? (limit - 64) : limit;
  const size_t totalLen     = payload.length();
  const size_t totalParts   = (totalLen + dataPerChunk - 1) / dataPerChunk;

  char msgId[12];
  snprintf(msgId, sizeof(msgId), "%04X", ++_msgSeq);

  logf("[LiteGSM] [SMART] Payload (%u B) > %u B. Fragmentando em %u partes (id=%s)\n",
       (unsigned)totalLen, (unsigned)limit, (unsigned)totalParts, msgId);

  // Envia cada parte do payload como uma mensagem MQTT separada, com informações de sequência
  for (size_t idx = 0; idx < totalParts; idx++)
  {
    size_t offset   = idx * dataPerChunk;
    size_t chunkLen = min(dataPerChunk, totalLen - offset);

    String slice = payload.substring(offset, offset + chunkLen);
    slice.replace("\\", "\\\\");
    slice.replace("\"", "\\\"");
    slice.replace("\r", "\\r");
    slice.replace("\n", "\\n");
    slice.replace("\t", "\\t");

    String frame;
    frame.reserve(slice.length() + 64);
    frame += "{\"m\":\"";
    frame += msgId;
    frame += "\",\"i\":";
    frame += String(idx + 1);
    frame += ",\"n\":";
    frame += String(totalParts);
    frame += ",\"d\":\"";
    frame += slice;
    frame += "\"}";

    // Parte 1 (idx == 0) roda Pre-Flight completo; partes 2..N fazem checagem leve
    if (!publishQoS1(topic, frame, false, (idx > 0))) {
      logf("[LiteGSM] [SMART] Falha na parte %u/%u. Abortando quadro %s.\n",
           (unsigned)(idx + 1), (unsigned)totalParts, msgId);
      return false;
    }
    safeDelay(80);
  }
  return true;
}


bool LiteGSM::sendRawTcpChecked(uint8_t mux, const uint8_t* data, size_t len, uint32_t ackTimeoutMs)
{
  // Reset flags de diagnóstico para cada tentativa de envio TCP
  _diag.lastCipSendPrompt = false;
  _diag.lastCipSendReq    = len;
  _diag.lastCipSendCnf    = 0;

  // Valida parâmetros de entrada
  if (!data || len == 0 || len > TCP_MTU) {
    _diag.lastStatus = LiteGSMStatus::ERR_PAYLOAD_TOO_LARGE;
    return false;
  }

  // Executa pre-flight check para garantir que o modem está pronto para enviar dados TCP
  if (preFlightCheck(false, true, mux) != LiteGSMStatus::OK) return false;

  char cmd[32];
  snprintf(cmd, sizeof(cmd), "+CIPSEND=%u,%u", mux, (unsigned)len);
  if (!sendATExpect(cmd, ">", 3000)) return false;

  _diag.lastCipSendPrompt = true;
  _serialAT.write(data, len);

  // Aguarda resposta do modem para +CIPSEND: ou ERROR (com timeout configurável)
  String resp;
  int8_t r = waitResponseSafe(ackTimeoutMs, &resp, "+CIPSEND:", "ERROR", "+CME ERROR:");

  if (r == 1) {
    int idx = resp.indexOf("+CIPSEND:");
    int c1  = (idx >= 0) ? resp.indexOf(',', idx) : -1;
    int c2  = (c1 >= 0) ? resp.indexOf(',', c1 + 1) : -1;
    if (c1 >= 0 && c2 >= 0) {
      int req = resp.substring(c1 + 1, c2).toInt();
      int cnf = resp.substring(c2 + 1).toInt();
      _diag.lastCipSendReq = req;
      _diag.lastCipSendCnf = cnf;
      if (cnf == req && req == (int)len) return true;

      snprintf(cmd, sizeof(cmd), "+CIPCLOSE=%u", mux);
      sendATExpect(cmd, "OK", 3000);
    }
  }
  return false;
}


bool LiteGSM::recoverConnection()
{
  // Se o modem estiver dormindo, acorda antes de tentar recuperar a conexão
  logf("[LiteGSM] [RECOVERY] Iniciando recuperacao (falhas=%u | estado=%s)...\n", _failCount, stateToString(_state));

  if (_isSleeping)  wake(false);

  // Se a UART estiver travada, tenta reiniciar o driver Serial1 do ESP32 ou resetar o modem
  // checkUART(true) já tenta 1 + ATTEMPTS_SYNC_UART comandos AT -> falha confirmada aciona rescueUART na hora
  if (!checkUART(true)) {
    _failCount++;
    _uartFails = 0;
    if (rescueUART()) {
      if (!_baseConfigApplied && !applyBaseModemSettings()) return false;
      return connectNetwork(45000UL) && mqttConnect();
    }
    return false;
  }

  // Se houve reboot recente, aguarda a janela bootStabMs antes de mandar AT+CFUN=1
  if (_state == LiteGSMState::MODEM_REBOOTED) {
    uint32_t elapsed = (uint32_t)(millis() - _rebootDetectedMs);
    if (elapsed < _cfg.bootStabMs) {
      safeDelay(_cfg.bootStabMs - elapsed);
    }
    drainURCs();
  }

  // Garante configuração base (ATE0, CMEE=2, CNMP=38) caso tenha vindo de MODEM_REBOOTED -> RECOVERING
  if (!_baseConfigApplied) {
    logf("[LiteGSM] [RECOVERY] Reaplicando configuracoes base antes da rede...\n");
    if (!applyBaseModemSettings()) {
      _failCount++;
      return false;
    }
  }
  
  // Reconexão limpa apenas da sessão MQTT (somente se LTE e PDP ainda estiverem ativos)
  if (_failCount <= 2) {
    if (!checkLteRegistration() || !checkPDPContext(false)) {
      logf("[LiteGSM] [RECOVERY N1->N2] Sem LTE/PDP -> reconectando rede...\n");
      _failCount = 3;
      return connectNetwork(45000UL, true) && mqttConnect();
    }
    logf("[LiteGSM] [RECOVERY N1] Reconectando sessao MQTT...\n");
    mqttDisconnect(false);
    return mqttConnect();
  }

  // Reinicia serviço MQTT (CMQTTSTOP) + recicla PDP/GPRS
  if (_failCount <= 4) {
    logf("[LiteGSM] [RECOVERY N2] Reciclando servico MQTT e contexto PDP...\n");
    disconnectNetwork();
    safeDelay(2000);
    return connectNetwork(45000UL, true) && mqttConnect();
  }
  
  // Ciclo suave de RF usando CFUN=4 (Modo Avião mantém SIM ativo!)
  if (_failCount <= 6) {
    logf("[LiteGSM] [RECOVERY N3] Ciclo suave de radio (CFUN=4 -> CFUN=1)...\n");
    mqttDisconnect(true);
    sendATExpect("+CFUN=4", "OK", 5000);
    safeDelay(2000);
    sendATExpect("+CFUN=1", "OK", 10000);
    safeDelay(_cfg.cfunStabMs);
    return connectNetwork(60000UL, true) && mqttConnect();
  }

  // Reset completo
  logf("[LiteGSM] [RECOVERY N4] Falha persistente -> Reset total do modem.\n");
  _failCount = 0;
  pulsePowerKey();
  return begin() && connectNetwork(60000UL) && mqttConnect();
}

String LiteGSM::getModemTime() {
  // Retorna a hora do modem no formato "yy/MM/dd,HH:mm:ss+zz" ou string vazia se falhar
  return sendATQuery("+CCLK?", 2000);
}

String LiteGSM::getTimestamp()
{
  if (_isSleeping) return "";

  String raw = getModemTime();
  int q = raw.indexOf('"');
  if (q < 0) return "";

  int yy = 0, mo = 0, dd = 0, hh = 0, mi = 0, ss = 0, tz = 0;
  char sign = '+';

  int n = sscanf(raw.c_str() + q + 1, "%2d/%2d/%2d,%2d:%2d:%2d%c%2d", &yy, &mo, &dd, &hh, &mi, &ss, &sign, &tz);

  // Rejeita resposta inválida ou relógio de fábrica
  if (n < 6 || yy < 24 || yy >= 80 || mo < 1 || mo > 12 || dd < 1 || dd > 31) return "";

  char buf[32];

  if (n == 8 && (sign == '+' || sign == '-') && tz > 0 && tz <= 96)
  {
    // SIMCom A7670 reporta fuso em quartos de hora (ex.: -12 -> -03:00)
    int tzMin = tz * 15;
    snprintf(buf, sizeof(buf), "20%02d-%02d-%02dT%02d:%02d:%02d%c%02d:%02d", yy, mo, dd, hh, mi, ss, sign, tzMin / 60, tzMin % 60);
  } else {
    snprintf(buf, sizeof(buf), "20%02d-%02d-%02dT%02d:%02d:%02dZ", yy, mo, dd, hh, mi, ss);
  }

  return String(buf);
}

void LiteGSM::printDiagnostics(uint8_t tcpMux)
{
  if (!_dbg) return;

  _dbg->println(F("\n[LiteGSM DIAGNOSTICO]"));
  _dbg->printf("FSM State   : %s | Sleeping: %d | Reboots: %u\n", stateToString(_state), _isSleeping, _diag.unexpectedReboots);
  _dbg->println("CFUN        : " + sendATQuery("+CFUN?"));                                    // Radio Functionality
  _dbg->println("CPIN        : " + sendATQuery("+CPIN?"));                                    // SIM PIN Status
  _dbg->println("CSQ         : " + String(getSignalQuality()));                        // RSSI/BER
  _dbg->println("CEREG       : " + sendATQuery("+CEREG?"));                                   // LTE Registration
  _dbg->println("CGACT       : " + sendATQuery("+CGACT?"));                                   // PDP Context
  _dbg->println("CGPADDR     : " + sendATQuery("+CGPADDR=1"));                                // IP Address
  _dbg->println("CIPSENDMODE : " + sendATQuery("+CIPSENDMODE?"));                             // TCP Send Mode
  _dbg->println("CMQTTCONNECT: " + sendATQuery("+CMQTTCONNECT?"));                            // MQTT Connection Status
  _dbg->println("CSCLK/CPSMS : " + sendATQuery("+CSCLK?") + " | " + sendATQuery("+CPSMS?"));  // Sleep Mode
  _dbg->println("CCLK (RTC)  : " + sendATQuery("+CCLK?"));

  // preserva diag.laststatus para que impressao de diag seja correta na prox leitura
  LiteGSMStatus savedStatus = _diag.lastStatus;
  if (checkNetOpen() && checkTcpSocketOpen(tcpMux)) {
    checkTcpAckBuffer(tcpMux, 0xFFFFFFFF);
    _dbg->printf("TCP AckBuf  : sent=%lu ack=%lu unacked=%lu\n", (unsigned long)_diag.tcpSentBytes, (unsigned long)_diag.tcpAckBytes, (unsigned long)_diag.tcpUnackedBytes);
  }
  _diag.lastStatus = savedStatus;

  #if defined(ESP32)
    _dbg->printf("ESP32 Heap  : %u bytes livres\n", ESP.getFreeHeap());
  #endif
  _dbg->printf("Ultimo Stat : %s | LastMqttErr: %d (%s)\n", statusToString(_diag.lastStatus), _diag.lastMqttErr, decodeMqttError(_diag.lastMqttErr));
  _dbg->println(F("--\n"));
}


const char* LiteGSM::decodeMqttError(int err)
{
  switch (err) {
    case 0:  return "OK (Sucesso)";
    case 1:  return "Falha generica";
    case 2:  return "String UTF-8 invalida";
    case 3:  return "Falha ao conectar socket";
    case 4:  return "Falha ao criar socket";
    case 5:  return "Falha ao fechar socket";
    case 6:  return "Falha ao receber mensagem";
    case 7:  return "Falha ao abrir rede (NETOPEN)";
    case 8:  return "Falha ao fechar rede";
    case 9:  return "Rede nao esta aberta";
    case 10: return "Client index invalido";
    case 11: return "Sem conexao MQTT";
    case 12: return "Parametro invalido";
    case 13: return "Operacao nao suportada";
    case 14: return "Cliente ocupado";
    case 15: return "Require connection fail";
    case 16: return "Falha ao enviar no socket";
    case 17: return "Timeout (sem resposta/PUBACK)";
    case 18: return "Topico vazio";
    case 19: return "Cliente ja em uso";
    case 20: return "Cliente nao adquirido (ACCQ)";
    case 21: return "Cliente nao liberado (REL)";
    case 22: return "Tamanho fora da faixa";
    case 23: return "Rede/servico ja aberto";
    case 24: return "Falha de pacote MQTT";
    case 25: return "Erro de DNS";
    case 26: return "Socket fechado pelo servidor";
    case 29: return "Broker indisponivel";
    case 30: return "Usuario/senha incorretos";
    case 31: return "Nao autorizado";
    default: return "Erro desconhecido";
  }
}

const char* LiteGSM::statusToString(LiteGSMStatus st) {
  switch (st) {
    case LiteGSMStatus::OK:                        return "OK";
    case LiteGSMStatus::ERR_UART_NO_RESPONSE:      return "ERR_UART_NO_RESPONSE";
    case LiteGSMStatus::ERR_RADIO_OFF:             return "ERR_RADIO_OFF";
    case LiteGSMStatus::ERR_SIM_NOT_READY:         return "ERR_SIM_NOT_READY";
    case LiteGSMStatus::ERR_SIGNAL_TOO_LOW:        return "ERR_SIGNAL_TOO_LOW";
    case LiteGSMStatus::ERR_NOT_REGISTERED_LTE:    return "ERR_NOT_REGISTERED_LTE";
    case LiteGSMStatus::ERR_PDP_INACTIVE:          return "ERR_PDP_INACTIVE";
    case LiteGSMStatus::ERR_INVALID_IP:            return "ERR_INVALID_IP";
    case LiteGSMStatus::ERR_NET_CLOSED:            return "ERR_NET_CLOSED";
    case LiteGSMStatus::ERR_TCP_SOCKET_DEAD:       return "ERR_TCP_SOCKET_DEAD";
    case LiteGSMStatus::ERR_TCP_BUFFER_CONGESTED:  return "ERR_TCP_BUFFER_CONGESTED";
    case LiteGSMStatus::ERR_MQTT_NOT_CONNECTED:    return "ERR_MQTT_NOT_CONNECTED";
    case LiteGSMStatus::ERR_MQTT_TOPIC_REJECTED:   return "ERR_MQTT_TOPIC_REJECTED";
    case LiteGSMStatus::ERR_MQTT_PAYLOAD_REJECTED: return "ERR_MQTT_PAYLOAD_REJECTED";
    case LiteGSMStatus::ERR_MQTT_PUB_FAILED:       return "ERR_MQTT_PUB_FAILED";
    case LiteGSMStatus::ERR_PAYLOAD_TOO_LARGE:     return "ERR_PAYLOAD_TOO_LARGE";
    case LiteGSMStatus::ERR_MODEM_SLEEPING:        return "ERR_MODEM_SLEEPING";
    case LiteGSMStatus::ERR_MODEM_REBOOTED:        return "ERR_MODEM_REBOOTED";
    case LiteGSMStatus::ERR_LOW_VOLTAGE:           return "ERR_LOW_VOLTAGE";
    case LiteGSMStatus::ERR_TIMEOUT:               return "ERR_TIMEOUT";
    default:                                       return "UNKNOWN";
  }
}

const char* LiteGSM::stateToString(LiteGSMState st) {
  switch (st) {
    case LiteGSMState::UNINITIALIZED:    return "UNINITIALIZED";
    case LiteGSMState::SLEEPING:         return "SLEEPING";
    case LiteGSMState::MODEM_REBOOTED:   return "MODEM_REBOOTED";
    case LiteGSMState::NET_DISCONNECTED: return "NET_DISCONNECTED";
    case LiteGSMState::NET_READY:        return "NET_READY";
    case LiteGSMState::MQTT_READY:       return "MQTT_READY";
    case LiteGSMState::RECOVERING:       return "RECOVERING";
    default:                             return "UNKNOWN";
  }
}