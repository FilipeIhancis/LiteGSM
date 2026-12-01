/****************************************************************************
*   Filipe Ihancis Teixeira
*   LiteGSM v2.0 - Modem GSM SIMCom A7670 (FSM + URC Passivo + QoS 1)
****************************************************************************/

#include "LiteGSM.h"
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

LiteGSM::LiteGSM(Stream& atSerial)
  : _serialAT(atSerial), _modem(atSerial) {}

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
  if (_state != st) {
    logf("[LiteGSM] [FSM] %s -> %s\n", stateToString(_state), stateToString(st));
    _state = st;
    _diag.state = st;
  }
}

void LiteGSM::safeDelay(uint32_t ms) {
  uint32_t start = millis();
  while ((uint32_t)(millis() - start) < ms) {
    if (_wdtCb) _wdtCb();
    yield();
  }
}

void LiteGSM::logf(const char* fmt, ...) {
  if (!_debugMode || !_dbg) return;
  char buf[256];
  va_list args;
  va_start(args, fmt);
  vsnprintf(buf, sizeof(buf), fmt, args);
  va_end(args);
  _dbg->print(buf);
}

String LiteGSM::buildDefaultClientId() {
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

// -----------------------------------------------------------------------------
// ESCUTA PASSIVA DE URCs E MÁQUINA DE ESTADOS (gsm.update())
// -----------------------------------------------------------------------------

void LiteGSM::processUrcLine(const char* line) {
  if (!line || line[0] == '\0') return;

  // URCs normais que chegam 10-15s após o boot inicial (NÃO são reboot!)
  if (strcmp(line, "PB DONE") == 0 || strcmp(line, "SMS DONE") == 0) {
    logf("[LiteGSM] [URC INFO] %s (inicializacao tardia do SIM concluida)\n", line);
    return;
  }

  // 1. Reboot real inesperado do A7670
  if (strcmp(line, "RDY") == 0 || strstr(line, "*ATREADY:") != nullptr) {
    _diag.unexpectedReboots++;
    _mqttServiceStarted = false;
    _diag.mqttConnected = false;
    _diag.lastStatus    = LiteGSMStatus::ERR_MODEM_REBOOTED;
    setState(LiteGSMState::MODEM_REBOOTED);
    logf("[LiteGSM] [URC CRITICO] Modem reiniciou sozinho! (URC='%s' | total=%u) -> Cheque VBAT/2A!\n",
         line, _diag.unexpectedReboots);
    return;
  }

  // 2. Alertas de tensão/temperatura do PMU do A7670
  if (strstr(line, "UNDER-VOLTAGE") != nullptr || strstr(line, "OVER-VOLTAGE") != nullptr) {
    _diag.lastStatus = LiteGSMStatus::ERR_LOW_VOLTAGE;
    logf("[LiteGSM] [URC ENERGIA] %s\n", line);
    return;
  }

  // 3. Queda passiva da sessão MQTT
  if (strstr(line, "+CMQTTCONNLOST:") != nullptr) {
    _diag.mqttConnected = false;
    if (_state == LiteGSMState::MQTT_READY) {
      setState(LiteGSMState::NET_READY);
    }
    logf("[LiteGSM] [URC MQTT] Conexao perdida passivamente: %s\n", line);
    return;
  }

  // 4. Perda total da camada de rede dentro da pilha MQTT
  if (strstr(line, "+CMQTTNONET") != nullptr) {
    _mqttServiceStarted = false;
    _diag.mqttConnected = false;
    setState(LiteGSMState::NET_DISCONNECTED);
    logf("[LiteGSM] [URC MQTT] +CMQTTNONET (rede caiu, servico MQTT precisa reiniciar).\n");
    return;
  }
}

void LiteGSM::drainURCs() {
  // Lê bytes pendentes da UART processando URCs em vez de descartá-los cegamente
  while (_serialAT.available()) {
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

void LiteGSM::update() {
  // Nunca envia AT nem interfere enquanto o modem está em sleep
  if (_isSleeping || _state == LiteGSMState::UNINITIALIZED) {
    return;
  }

  // 1. Camada passiva (0 comandos AT): captura reboots e quedas imediatamente
  drainURCs();

  uint32_t now = millis();

  // 2. Recuperação automática controlada por backoff (evita rajadas de AT)
  if (_cfg.autoRecoverInUpdate &&
      (_state == LiteGSMState::MODEM_REBOOTED ||
       _state == LiteGSMState::NET_DISCONNECTED ||
       _state == LiteGSMState::RECOVERING)) {
    if ((uint32_t)(now - _lastRecoveryTryMs) >= _recoveryBackoffMs) {
      _lastRecoveryTryMs = now;
      logf("[LiteGSM] [UPDATE] Executando recuperacao controlada (estado=%s, backoff=%lus)...\n",
           stateToString(_state), _recoveryBackoffMs / 1000UL);

      bool ok = false;
      if (_state == LiteGSMState::MODEM_REBOOTED) {
        ok = applyBaseModemSettings() && connectNetwork(30000UL);
      } else {
        ok = recoverConnection();
      }

      if (ok) {
        _recoveryBackoffMs = 5000UL; // Reseta backoff ao estabilizar
      } else {
        // Backoff exponencial limitado a 60s para não travar nem estressar o A7670
        _recoveryBackoffMs = min(_recoveryBackoffMs * 2UL, 60000UL);
        setState(LiteGSMState::RECOVERING);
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

    checkVoltage();

    if (!checkLteRegistration()) {
      setState(LiteGSMState::NET_DISCONNECTED);
      return;
    }

    if (_state == LiteGSMState::MQTT_READY && !isMqttReallyConnected()) {
      setState(LiteGSMState::NET_READY);
    }
  }
}

// -----------------------------------------------------------------------------
// COMANDOS AT BASE
// -----------------------------------------------------------------------------

bool LiteGSM::sendATExpect(const char* cmd, const char* expected, uint32_t timeoutMs) {
  drainURCs();
  if (!cmd || cmd[0] == '\0') {
    _serialAT.print("AT\r\n");
  } else {
    _modem.sendAT(cmd);
  }
  return (_modem.waitResponse(timeoutMs, expected) == 1);
}

String LiteGSM::sendATQuery(const char* cmd, uint32_t timeoutMs) {
  drainURCs();
  _modem.sendAT(cmd);
  String res;
  _modem.waitResponse(timeoutMs, res);
  res.trim();
  return res;
}

// -----------------------------------------------------------------------------
// CONTROLE DE HARDWARE, BOOT E DEEP SLEEP DO ESP32
// -----------------------------------------------------------------------------

bool LiteGSM::isWakingFromDeepSleep() {
#if defined(ESP32)
  esp_sleep_wakeup_cause_t cause = esp_sleep_get_wakeup_cause();
  return (cause != ESP_SLEEP_WAKEUP_UNDEFINED && g_rtcState.magic == LITEGSM_RTC_MAGIC);
#else
  return false;
#endif
}

uint32_t LiteGSM::getRtcBootCount() const {
#if defined(ESP32)
  return g_rtcState.bootCount;
#else
  return 0;
#endif
}

void LiteGSM::lockPinState(int8_t pin, uint8_t level) {
  if (pin < 0) return;
#if defined(ESP32)
  gpio_num_t g = static_cast<gpio_num_t>(pin);
  pinMode(pin, OUTPUT);
  digitalWrite(pin, level);
  if (rtc_gpio_is_valid_gpio(g)) rtc_gpio_hold_en(g);
  else                           gpio_hold_en(g);
#endif
}

void LiteGSM::lockPinHighZ(int8_t pin) {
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

void LiteGSM::unlockPinSafe(int8_t pin, uint8_t mode, uint8_t preloadedLevel) {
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

void LiteGSM::releaseSleepPinHolds(bool keepModemAsleep) {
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

bool LiteGSM::prepareForEspDeepSleep(bool disableRF, bool modemPowerCut, HardwareSerial* hwSerial) {
  logf("[LiteGSM] Preparando GPIOs e modem para ESP32 Deep Sleep...\n");

  if (!modemPowerCut) {
    sleep(disableRF);
  }

  _serialAT.flush();
  if (hwSerial) {
    hwSerial->end();
  }

#if defined(ESP32)
  g_rtcState.magic         = LITEGSM_RTC_MAGIC;
  g_rtcState.msgSeq        = _msgSeq;
  g_rtcState.failCount     = _failCount;
  g_rtcState.modemSleeping = true;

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

void LiteGSM::pulsePowerKey() {
  if (_cfg.pwrKeyPin < 0) {
    softResetModem();
    return;
  }
  logf("[LiteGSM] Pulsando PWRKEY (GPIO %d)...\n", _cfg.pwrKeyPin);
  pinMode(_cfg.pwrKeyPin, OUTPUT);
  digitalWrite(_cfg.pwrKeyPin, HIGH);
  safeDelay(300);
  digitalWrite(_cfg.pwrKeyPin, LOW);
  safeDelay(_cfg.pwrPulseMs);
  digitalWrite(_cfg.pwrKeyPin, HIGH);
  safeDelay(_cfg.bootStabMs);
  _mqttServiceStarted = false;
  _diag.mqttConnected = false;
}

bool LiteGSM::softResetModem() {
  logf("[LiteGSM] Aplicando Reset de Software (AT+CRESET)...\n");
  _mqttServiceStarted = false;
  _diag.mqttConnected = false;
  _isSleeping         = false;

  if (_cfg.dtrPin >= 0) {
    digitalWrite(_cfg.dtrPin, _cfg.dtrWakeLevel);
  }

  drainURCs();
  _serialAT.println("AT+CRESET");

  uint32_t start = millis();
  safeDelay(3000); // Aguarda o módulo realmente cair antes de testar AT
  while ((uint32_t)(millis() - start) < 25000UL) {
    safeDelay(1000);
    if (sendATExpect("", "OK", 1000)) {
      logf("[LiteGSM] Modem reiniciado apos AT+CRESET.\n");
      safeDelay(1500); // Estabilização interna pós-boot
      return applyBaseModemSettings();
    }
  }
  logf("[LiteGSM] ERRO: Modem nao respondeu apos AT+CRESET.\n");
  return false;
}

bool LiteGSM::applyBaseModemSettings() {
  sendATExpect("E0", "OK", 2000);
  sendATExpect("+CMEE=2", "OK", 2000);
  sendATExpect("+CNMP=38", "OK", 2000);       // LTE Only
  sendATExpect("+CSCLK=0", "OK", 1500);
  sendATExpect("+CEDRXS=0", "OK", 1500);
  sendATExpect("+CPSMS=0", "OK", 1500);
  sendATExpect("+CTZR=0", "OK", 1500);
  sendATExpect("+CTZU=1", "OK", 1500);

  // Só aciona CFUN=1 se o rádio já NÃO estiver em 1 (evita reinício desnecessário do RF)
  if (!checkRadioCFUN()) {
    logf("[LiteGSM] Ativando radio (AT+CFUN=1)...\n");
    if (!sendATExpect("+CFUN=1", "OK", 10000)) {
      _diag.lastStatus = LiteGSMStatus::ERR_RADIO_OFF;
      return false;
    }
    safeDelay(_cfg.cfunStabMs);
  }

  if (!checkSIM(10000UL)) {
    _diag.lastStatus = LiteGSMStatus::ERR_SIM_NOT_READY;
    return false;
  }

  checkVoltage();
  setState(LiteGSMState::NET_DISCONNECTED);
  return true;
}

bool LiteGSM::begin() {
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

  _isSleeping = false;
  drainURCs();
  safeDelay(_cfg.energyStabMs);

  bool synced = false;
  for (int i = 0; i < 10; i++) {
    if (sendATExpect("", "OK", 1000)) {
      synced = true;
      break;
    }
    safeDelay(250);
  }

  if (!synced) {
    logf("[LiteGSM] UART sem resposta. Tentando recuperacao de boot...\n");
    if (_cfg.pwrKeyPin >= 0) pulsePowerKey();
    else                     softResetModem();
    synced = checkUART(true);
  }

  if (!synced) {
    _diag.lastStatus = LiteGSMStatus::ERR_UART_NO_RESPONSE;
    logf("[LiteGSM] FALHA CRITICA: UART inacessivel.\n");
    return false;
  }

  if (!applyBaseModemSettings()) {
    return false;
  }

  logf("[LiteGSM] Modem pronto | ClientID: %s | VBAT: %u mV\n",
       _resolvedClientId.c_str(), _diag.vbatMv);
  return true;
}

bool LiteGSM::beginOrResume() {
#if defined(ESP32)
  if (isWakingFromDeepSleep()) {
    g_rtcState.bootCount++;
    _msgSeq    = g_rtcState.msgSeq;
    _failCount = g_rtcState.failCount;

    if (_resolvedClientId.isEmpty()) {
      _resolvedClientId = (_cfg.clientId && strlen(_cfg.clientId) > 0)
                          ? String(_cfg.clientId) : buildDefaultClientId();
    }

    logf("[LiteGSM] Wakeup de Deep Sleep (boot #%lu | msgSeq=%u)\n",
         g_rtcState.bootCount, _msgSeq);

    if (!_holdsReleased) {
      releaseSleepPinHolds(false);
    } else if (_cfg.dtrPin >= 0) {
      digitalWrite(_cfg.dtrPin, _cfg.dtrWakeLevel);
    }

    _isSleeping = false;
    safeDelay(_cfg.dtrWakeStabMs);
    drainURCs();

    if (checkUART(true)) {
      sendATExpect("+CSCLK=0", "OK", 1500);
      if (!checkRadioCFUN()) {
        sendATExpect("+CFUN=1", "OK", 5000);
        safeDelay(_cfg.cfunStabMs);
      }
      g_rtcState.modemSleeping = false;
      setState(checkIP() ? LiteGSMState::NET_READY : LiteGSMState::NET_DISCONNECTED);
      logf("[LiteGSM] Modem acordou intacto via DTR!\n");
      return true;
    }

    logf("[LiteGSM] Sem resposta apos DTR wake. Executando boot completo...\n");
    return begin();
  }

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

// -----------------------------------------------------------------------------
// REDE CELULAR E SLEEP/WAKE DO MODEM
// -----------------------------------------------------------------------------

bool LiteGSM::configureSafeTcpParams() {
  bool okMode = sendATExpect("+CIPSENDMODE=1", "OK", 2000);
  sendATExpect("+CIPTIMEOUT=75000,15000,20000", "OK", 2000);
  sendATExpect("+CTCPKA=1,30,3,10", "OK", 2000);
  int modeRead = -1;
  checkCipSendMode(&modeRead);
  logf("[LiteGSM] TCP Seguro -> CIPSENDMODE=%d (%s)\n", modeRead, okMode ? "OK" : "FAIL");
  return okMode;
}

bool LiteGSM::connectNetwork(uint32_t netTimeoutMs) {
  if (_isSleeping) {
    if (!wake(false)) return false;
  }
  if (!checkUART(true)) return false;

  logf("[LiteGSM] Aguardando registro LTE...\n");
  if (!_modem.waitForNetwork(netTimeoutMs)) {
    _diag.lastStatus = LiteGSMStatus::ERR_NOT_REGISTERED_LTE;
    setState(LiteGSMState::NET_DISCONNECTED);
    logf("[LiteGSM] FALHA no registro LTE.\n");
    return false;
  }

  logf("[LiteGSM] Conectando APN: %s\n", _cfg.apn);
  if (!_modem.gprsConnect(_cfg.apn, _cfg.gprsUser, _cfg.gprsPass)) {
    _diag.lastStatus = LiteGSMStatus::ERR_PDP_INACTIVE;
    setState(LiteGSMState::NET_DISCONNECTED);
    logf("[LiteGSM] FALHA ao conectar GPRS/APN.\n");
    return false;
  }

  configureSafeTcpParams();

  if (!checkIP()) {
    _diag.lastStatus = LiteGSMStatus::ERR_INVALID_IP;
    setState(LiteGSMState::NET_DISCONNECTED);
    return false;
  }

  setState(LiteGSMState::NET_READY);
  logf("[LiteGSM] Rede pronta! IP: %s | CSQ: %d | VBAT: %u mV\n",
       _diag.localIP.c_str(), _modem.getSignalQuality(), _diag.vbatMv);
  return true;
}

bool LiteGSM::disconnectNetwork() {
  mqttDisconnect(true); // Aqui sim encerra serviço MQTT
  setState(LiteGSMState::NET_DISCONNECTED);
  return _modem.gprsDisconnect();
}

bool LiteGSM::sleep(bool disableRF) {
  logf("[LiteGSM] Entrando em Sleep (disableRF=%d | dtrSleepLevel=%u)...\n",
       disableRF, _cfg.dtrSleepLevel);

  // Encerra apenas a sessão MQTT (mantém CMQTTSTART salvo se stopMqttOnSleep==false)
  mqttDisconnect(_cfg.stopMqttOnSleep);

  if (disableRF) {
    _modem.gprsDisconnect();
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

  if (_cfg.dtrPin >= 0) {
    pinMode(_cfg.dtrPin, OUTPUT);
    digitalWrite(_cfg.dtrPin, _cfg.dtrSleepLevel);
    safeDelay(300); // Margem para o modem entrar em idle e suspender a UART
  }

  _isSleeping = true;
  setState(LiteGSMState::SLEEPING);
  logf("[LiteGSM] Modem colocado em Sleep.\n");
  return true;
}

bool LiteGSM::verifySleepEntered() {
  // Use APENAS em bancada: se o modem responder AT durante sleep, o DTR está invertido ou USB conectada!
  safeDelay(1000);
  bool responded = sendATExpect("", "OK", 800);
  if (responded) {
    logf("[LiteGSM] [ALERTA SLEEP] Modem AINDA respondeu AT! Verifique:\n");
    logf("  1) Cabo USB do modulo A7670 conectado impede sleep;\n");
    logf("  2) Polaridade dtrSleepLevel/dtrWakeLevel invertida na sua placa.\n");
    return false;
  }
  logf("[LiteGSM] [SLEEP OK] UART suspensa conforme esperado (modem realmente dormiu).\n");
  return true;
}

bool LiteGSM::wake(bool wakeRF) {
  logf("[LiteGSM] Acordando modem (wakeRF=%d | dtrWakeLevel=%u)...\n",
       wakeRF, _cfg.dtrWakeLevel);

  if (_cfg.dtrPin >= 0) {
    pinMode(_cfg.dtrPin, OUTPUT);
    digitalWrite(_cfg.dtrPin, _cfg.dtrWakeLevel);
    safeDelay(_cfg.dtrWakeStabMs); // 300 ms p/ clock UART estabilizar
  }

  _isSleeping = false;
  drainURCs();

  if (!checkUART(true)) {
    setState(LiteGSMState::RECOVERING);
    return false;
  }

  sendATExpect("+CSCLK=0", "OK", 1500);

  // Se o modem reiniciou sozinho enquanto estava dormindo, reconfigura base
  if (_state == LiteGSMState::MODEM_REBOOTED) {
    logf("[LiteGSM] Reboot durante sleep detectado -> reaplicando configuracoes.\n");
    if (!applyBaseModemSettings()) return false;
  }

  if (wakeRF || !checkRadioCFUN()) {
    if (!sendATExpect("+CFUN=1", "OK", 10000)) {
      _diag.lastStatus = LiteGSMStatus::ERR_RADIO_OFF;
      return false;
    }
    safeDelay(_cfg.cfunStabMs);
  }

  _lastHealthCheckMs = millis();
  setState(checkIP() ? LiteGSMState::NET_READY : LiteGSMState::NET_DISCONNECTED);
  return true;
}

// -----------------------------------------------------------------------------
// VERIFICAÇÕES ANTI-FALSO-POSITIVO
// -----------------------------------------------------------------------------

bool LiteGSM::checkUART(bool attemptSync) {
  if (sendATExpect("", "OK", 1000)) {
    _uartFails = 0;
    _diag.uartOk = true;
    return true;
  }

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


bool LiteGSM::checkVoltage(uint16_t* outMv)
{
  String res = sendATQuery("+CBC", 2000);
  int idx = res.indexOf("+CBC:");
  if (idx < 0) return true; // Comando indisponível no momento

  // Isola apenas a linha do +CBC: (sem o "OK" ou outras linhas)
  String line = res.substring(idx + 5);
  int nl = line.indexOf('\r');
  if (nl < 0) nl = line.indexOf('\n');
  if (nl >= 0) line = line.substring(0, nl);
  line.trim();

  uint16_t mv = 0;
  if (line.indexOf("mV") >= 0) {
    // Ex.: "3854mV"
    mv = (uint16_t)line.toInt();
  } else if (line.indexOf('.') >= 0) {
    // Ex.: "3.854V"
    mv = (uint16_t)(line.toFloat() * 1000.0f);
  } else {
    int c1 = line.indexOf(',');
    int c2 = (c1 >= 0) ? line.indexOf(',', c1 + 1) : -1;
    if (c2 >= 0) {
      // Formato legado: "0,85,3854"
      mv = (uint16_t)line.substring(c2 + 1).toInt();
    } else {
      mv = (uint16_t)line.toInt();
    }
  }

  // Guarda de sanidade: < 500 mV com o modem respondendo AT é leitura inválida do ADC
  if (mv < 500) {
    logf("[LiteGSM] [DIAG] AT+CBC fora de escala (raw='%s') - ignorando alerta.\n", line.c_str());
    return true;
  }

  _diag.vbatMv = mv;
  if (outMv) *outMv = mv;

  if (mv < _cfg.minVbatMv) {
    logf("[LiteGSM] [ALERTA VBAT] Tensao baixa: %u mV (min=%u mV) - Risco de brownout!\n",
         mv, _cfg.minVbatMv);
    return false;
  }
  return true;
}

bool LiteGSM::checkRadioCFUN() {
  String res = sendATQuery("+CFUN?", 2000);
  _diag.radioOn = (res.indexOf("+CFUN: 1") >= 0);
  if (!_diag.radioOn) {
    _diag.lastStatus = LiteGSMStatus::ERR_RADIO_OFF;
    logf("[LiteGSM] [DIAG] Radio inativo: %s\n", res.c_str());
  }
  return _diag.radioOn;
}

bool LiteGSM::checkSIM(uint32_t timeoutMs) {
  uint32_t start = millis();
  while ((uint32_t)(millis() - start) < timeoutMs) {
    if (_modem.getSimStatus() == SIM_READY) {
      _diag.simReady = true;
      return true;
    }
    safeDelay(400);
  }
  _diag.simReady = false;
  _diag.lastStatus = LiteGSMStatus::ERR_SIM_NOT_READY;
  return false;
}

bool LiteGSM::checkSignal(int* outCsq) {
  int csq = _modem.getSignalQuality();
  _diag.csq = csq;
  if (outCsq) *outCsq = csq;
  if (csq == 99 || csq < _cfg.minCsq) {
    _diag.lastStatus = LiteGSMStatus::ERR_SIGNAL_TOO_LOW;
    logf("[LiteGSM] [DIAG] Sinal insuficiente: CSQ=%d (min=%u)\n", csq, _cfg.minCsq);
    return false;
  }
  return true;
}

bool LiteGSM::checkLteRegistration(int* outStat) {
  String res = sendATQuery("+CEREG?", 2000);
  int stat = -1;
  int comma = res.indexOf(',');
  if (comma >= 0) stat = res.substring(comma + 1).toInt();
  _diag.ceregStat = stat;
  if (outStat) *outStat = stat;

  bool ok = (stat == 1 || stat == 5);
  if (!ok) {
    _diag.lastStatus = LiteGSMStatus::ERR_NOT_REGISTERED_LTE;
    logf("[LiteGSM] [DIAG] Nao registrado LTE (CEREG=%d)\n", stat);
  }
  return ok;
}

bool LiteGSM::checkPDPContext(bool autoReactivate) {
  String res = sendATQuery("+CGACT?", 2000);
  bool active = (res.indexOf("+CGACT: 1,1") >= 0);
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

bool LiteGSM::checkIP(String* outIp) {
  String ip = _modem.getLocalIP();
  ip.trim();

  if (ip.isEmpty() || ip == "0.0.0.0") {
    String res = sendATQuery("+CGPADDR=1", 2000);
    int comma = res.indexOf(',');
    if (comma >= 0) {
      ip = res.substring(comma + 1);
      ip.replace("\"", "");
      int nl = ip.indexOf('\r');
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

bool LiteGSM::checkNetOpen() {
  String res = sendATQuery("+NETOPEN?", 2000);
  _diag.netOpen = (res.indexOf("+NETOPEN: 1") >= 0);
  if (!_diag.netOpen) _diag.lastStatus = LiteGSMStatus::ERR_NET_CLOSED;
  return _diag.netOpen;
}

bool LiteGSM::checkCipSendMode(int* outMode) {
  String res = sendATQuery("+CIPSENDMODE?", 2000);
  int mode = -1;
  int idx = res.indexOf("+CIPSENDMODE:");
  if (idx >= 0) mode = res.substring(idx + 13).toInt();
  _diag.cipSendMode = mode;
  if (outMode) *outMode = mode;
  return (mode == 1);
}

bool LiteGSM::checkTcpSocketOpen(uint8_t mux) {
  String res = sendATQuery("+CIPOPEN?", 2000);
  String prefix = "+CIPOPEN: " + String(mux) + ",\"TCP\"";
  bool open = (res.indexOf(prefix) >= 0);
  if (!open) {
    _diag.lastStatus = LiteGSMStatus::ERR_TCP_SOCKET_DEAD;
    logf("[LiteGSM] [DIAG] Socket TCP mux=%u fechado.\n", mux);
  }
  return open;
}

bool LiteGSM::checkTcpAckBuffer(uint8_t mux, uint32_t maxUnackedBytes) {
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

  if (_diag.tcpUnackedBytes > maxUnackedBytes) {
    _diag.lastStatus = LiteGSMStatus::ERR_TCP_BUFFER_CONGESTED;
    return false;
  }
  return true;
}

LiteGSMStatus LiteGSM::preFlightCheck(bool checkMqtt, bool checkRawTcp, uint8_t tcpMux) {
#if defined(ESP32)
  _diag.freeHeap = ESP.getFreeHeap();
#endif

  if (_isSleeping) {
    _diag.lastStatus = LiteGSMStatus::ERR_MODEM_SLEEPING;
    return _diag.lastStatus;
  }

  drainURCs();
  if (_state == LiteGSMState::MODEM_REBOOTED) {
    _diag.lastStatus = LiteGSMStatus::ERR_MODEM_REBOOTED;
    return _diag.lastStatus;
  }

  if (!checkUART(true))        return _diag.lastStatus;
  if (!checkRadioCFUN())       return _diag.lastStatus;
  if (!checkSIM(3000))         return _diag.lastStatus;
  if (!checkSignal())          return _diag.lastStatus;
  if (!checkLteRegistration()) return _diag.lastStatus;
  if (!checkPDPContext(false)) return _diag.lastStatus;
  if (!checkIP())              return _diag.lastStatus;

  if (checkMqtt && !isMqttReallyConnected()) {
    _diag.lastStatus = LiteGSMStatus::ERR_MQTT_NOT_CONNECTED;
    return _diag.lastStatus;
  }

  if (checkRawTcp) {
    if (!checkNetOpen())                  return _diag.lastStatus;
    if (!checkTcpSocketOpen(tcpMux))      return _diag.lastStatus;
    if (!checkTcpAckBuffer(tcpMux, 1024)) return _diag.lastStatus;
  }

  _diag.lastStatus = LiteGSMStatus::OK;
  return LiteGSMStatus::OK;
}

// -----------------------------------------------------------------------------
// PILHA MQTT NATIVA (QoS 1 REAL — SEM THRASHING DE CMQTTSTOP)
// -----------------------------------------------------------------------------

bool LiteGSM::startMqttServiceClean() {
  if (_mqttServiceStarted) {
    return true; // Evita chamar AT+CMQTTSTART repetidamente sem necessidade
  }

  drainURCs();
  _modem.sendAT("+CMQTTSTART");
  int8_t r = _modem.waitResponse(12000UL, GF("+CMQTTSTART:"), GF("ERROR"));
  if (r == 1) {
    String tail = _serialAT.readStringUntil('\n');
    int err = tail.toInt();
    logf("[LiteGSM] CMQTTSTART (servico local) -> err=%d (%s)\n", err, decodeMqttError(err));
    _mqttServiceStarted = (err == 0 || err == 23);
    return _mqttServiceStarted;
  }

  // Segundo manual SIMCom: ERROR ocorre se o serviço já estava iniciado
  logf("[LiteGSM] CMQTTSTART ja estava ativo.\n");
  _mqttServiceStarted = true;
  return true;
}

bool LiteGSM::isMqttReallyConnected() {
  String res = sendATQuery("+CMQTTCONNECT?", 2000);
  String prefix = "+CMQTTCONNECT: " + String(MQTT_IDX) + ",\"";
  _diag.mqttConnected = (res.indexOf(prefix) >= 0);
  return _diag.mqttConnected;
}

bool LiteGSM::mqttConnect(const char* willTopic, const char* willMsg, uint8_t willQos) {
  if (_isSleeping) {
    logf("[LiteGSM] MQTT Connect bloqueado: modem em sleep.\n");
    return false;
  }

  if (isMqttReallyConnected()) {
    setState(LiteGSMState::MQTT_READY);
    return true;
  }

  LiteGSMStatus st = preFlightCheck(false, false);
  if (st != LiteGSMStatus::OK) {
    logf("[LiteGSM] MQTT Connect abortado no Pre-Flight: %s\n", statusToString(st));
    return false;
  }

  if (!startMqttServiceClean()) {
    _failCount++;
    return false;
  }

  // Libera apenas o client_index 0 caso exista sessão órfã
  sendATExpect("+CMQTTDISC=0,10", "+CMQTTDISC:", 2000);
  sendATExpect("+CMQTTREL=0", "OK", 2000);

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

  snprintf(cmd, sizeof(cmd), "+CMQTTCFG=\"version\",%u,4", MQTT_IDX);
  sendATExpect(cmd, "OK", 2000);

  uint8_t opTo = constrain(_cfg.opTimeoutS, 20, 120);
  snprintf(cmd, sizeof(cmd), "+CMQTTCFG=\"optimeout\",%u,%u", MQTT_IDX, opTo);
  sendATExpect(cmd, "OK", 2000);

  snprintf(cmd, sizeof(cmd), "+CMQTTCFG=\"checkUTF8\",%u,0", MQTT_IDX);
  sendATExpect(cmd, "OK", 2000);

  if (_cfg.useTls) {
    snprintf(cmd, sizeof(cmd), "+CMQTTSSLCFG=%u,%u", MQTT_IDX, _cfg.sslCtxIndex);
    sendATExpect(cmd, "OK", 2000);
  }

  if (willTopic && strlen(willTopic) > 0 && willMsg) {
    snprintf(cmd, sizeof(cmd), "+CMQTTWILLTOPIC=%u,%u", MQTT_IDX, (unsigned)strlen(willTopic));
    if (sendATExpect(cmd, ">", 3000)) {
      _serialAT.write((const uint8_t*)willTopic, strlen(willTopic));
      _modem.waitResponse(3000);
    }
    snprintf(cmd, sizeof(cmd), "+CMQTTWILLMSG=%u,%u,%u", MQTT_IDX, (unsigned)strlen(willMsg), willQos);
    if (sendATExpect(cmd, ">", 3000)) {
      _serialAT.write((const uint8_t*)willMsg, strlen(willMsg));
      _modem.waitResponse(3000);
    }
  }

  const char* proto = _cfg.useTls ? "ssl" : "tcp";
  uint8_t cleanSess = _cfg.cleanSession ? 1 : 0;

  if (_cfg.mqttUser && strlen(_cfg.mqttUser) > 0) {
    snprintf(cmd, sizeof(cmd), "+CMQTTCONNECT=%u,\"%s://%s:%u\",%u,%u,\"%s\",\"%s\"",
             MQTT_IDX, proto, _cfg.mqttHost, _cfg.mqttPort,
             _cfg.keepAliveS, cleanSess, _cfg.mqttUser, _cfg.mqttPass ? _cfg.mqttPass : "");
  } else {
    snprintf(cmd, sizeof(cmd), "+CMQTTCONNECT=%u,\"%s://%s:%u\",%u,%u",
             MQTT_IDX, proto, _cfg.mqttHost, _cfg.mqttPort,
             _cfg.keepAliveS, cleanSess);
  }

  logf("[LiteGSM] Conectando Broker %s://%s:%u (clean=%u)...\n",
       proto, _cfg.mqttHost, _cfg.mqttPort, cleanSess);

  drainURCs();
  _modem.sendAT(cmd);
  int8_t r = _modem.waitResponse(30000UL, GF("+CMQTTCONNECT:"), GF("ERROR"));
  if (r == 1) {
    String tail = _serialAT.readStringUntil('\n');
    int comma = tail.indexOf(',');
    int err = (comma >= 0) ? tail.substring(comma + 1).toInt() : -1;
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
    logf("[LiteGSM] CMQTTCONNECT timeout/ERROR (checando se modem reiniciou)...\n");
    drainURCs();
    checkVoltage();
  }

  _failCount++;
  setState(LiteGSMState::NET_READY);
  return false;
}

bool LiteGSM::mqttDisconnect(bool stopService) {
  if (isMqttReallyConnected()) {
    drainURCs();
    _modem.sendAT("+CMQTTDISC=0,10");
    _modem.waitResponse(10000UL, GF("+CMQTTDISC:"), GF("ERROR"));
  }
  sendATExpect("+CMQTTREL=0", "OK", 2000);

  if (stopService && _mqttServiceStarted) {
    drainURCs();
    _modem.sendAT("+CMQTTSTOP");
    _modem.waitResponse(5000UL, GF("+CMQTTSTOP:"), GF("ERROR"));
    _mqttServiceStarted = false;
  }

  _diag.mqttConnected = false;
  if (_state == LiteGSMState::MQTT_READY) {
    setState(LiteGSMState::NET_READY);
  }
  return true;
}

bool LiteGSM::publishQoS1(const char* topic, const String& payload, bool retain) {
  return publishQoS1(topic, payload.c_str(), payload.length(), retain);
}

bool LiteGSM::publishQoS1(const char* topic, const char* payload, size_t len, bool retain) {
  _diag.topicPromptOk   = false;
  _diag.payloadPromptOk = false;

  if (!topic || !payload || len == 0 || len > 10240) {
    _diag.lastStatus = LiteGSMStatus::ERR_PAYLOAD_TOO_LARGE;
    logf("[LiteGSM] [PUB] Abortado: tamanho invalido (%u B)\n", (unsigned)len);
    return false;
  }

  LiteGSMStatus st = preFlightCheck(true, false);
  if (st != LiteGSMStatus::OK) {
    logf("[LiteGSM] [PUB] Abortado no Pre-Flight -> %s\n", statusToString(st));
    _failCount++;
    return false;
  }

  char cmd[64];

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
  if (_modem.waitResponse(3000) != 1) {
    _diag.lastStatus = LiteGSMStatus::ERR_MQTT_TOPIC_REJECTED;
    _failCount++;
    return false;
  }

  snprintf(cmd, sizeof(cmd), "+CMQTTPAYLOAD=%u,%u", MQTT_IDX, (unsigned)len);
  if (!sendATExpect(cmd, ">", 3000)) {
    _diag.lastStatus = LiteGSMStatus::ERR_MQTT_PAYLOAD_REJECTED;
    logf("[LiteGSM] [PUB] Rejeitado prompt '>' em CMQTTPAYLOAD (%u B).\n", (unsigned)len);
    _failCount++;
    return false;
  }
  _diag.payloadPromptOk = true;
  _serialAT.write((const uint8_t*)payload, len);
  if (_modem.waitResponse(5000) != 1) {
    _diag.lastStatus = LiteGSMStatus::ERR_MQTT_PAYLOAD_REJECTED;
    _failCount++;
    return false;
  }

  uint8_t timeoutS = constrain(_cfg.pubTimeoutS, 1, 180);
  snprintf(cmd, sizeof(cmd), "+CMQTTPUB=%u,1,%u,%u", MQTT_IDX, timeoutS, retain ? 1 : 0);
  logf("[LiteGSM] [PUB] Enviando %u B em QoS 1 (timeout=%us)...\n", (unsigned)len, timeoutS);

  drainURCs();
  _modem.sendAT(cmd);
  int8_t r = _modem.waitResponse((uint32_t)(timeoutS + 5) * 1000UL, GF("+CMQTTPUB:"), GF("ERROR"));
  if (r == 1) {
    String tail = _serialAT.readStringUntil('\n');
    int comma = tail.indexOf(',');
    int err = (comma >= 0) ? tail.substring(comma + 1).toInt() : -1;
    _diag.lastMqttErr = err;
    logf("[LiteGSM] [PUB] CMQTTPUB -> err=%d (%s) | TopicPrompt=%d PayloadPrompt=%d\n",
         err, decodeMqttError(err), _diag.topicPromptOk, _diag.payloadPromptOk);
    if (err == 0) {
      _diag.lastStatus = LiteGSMStatus::OK;
      _failCount = 0;
      return true;
    }
  } else {
    logf("[LiteGSM] [PUB] Timeout/ERROR esperando PUBACK.\n");
    drainURCs();
  }

  _diag.lastStatus = LiteGSMStatus::ERR_MQTT_PUB_FAILED;
  _failCount++;
  return false;
}

bool LiteGSM::publishSmart(const char* topic, const String& payload, size_t maxChunkOverride) {
  size_t limit = (maxChunkOverride > 0) ? maxChunkOverride : _cfg.maxChunkSize;
  if (limit < 128)  limit = 128;
  if (limit > 9500) limit = 9500;

  if (payload.length() <= limit) {
    return publishQoS1(topic, payload, false);
  }

  const size_t dataPerChunk = (limit > 64) ? (limit - 64) : limit;
  const size_t totalLen     = payload.length();
  const size_t totalParts   = (totalLen + dataPerChunk - 1) / dataPerChunk;

  char msgId[12];
  snprintf(msgId, sizeof(msgId), "%04X", ++_msgSeq);

  logf("[LiteGSM] [SMART] Payload (%u B) > %u B. Fragmentando em %u partes (id=%s)\n",
       (unsigned)totalLen, (unsigned)limit, (unsigned)totalParts, msgId);

  for (size_t idx = 0; idx < totalParts; idx++) {
    size_t offset   = idx * dataPerChunk;
    size_t chunkLen = min(dataPerChunk, totalLen - offset);

    String slice = payload.substring(offset, offset + chunkLen);
    slice.replace("\\", "\\\\");
    slice.replace("\"", "\\\"");

    String frame;
    frame.reserve(chunkLen + 64);
    frame += "{\"m\":\"";
    frame += msgId;
    frame += "\",\"i\":";
    frame += String(idx + 1);
    frame += ",\"n\":";
    frame += String(totalParts);
    frame += ",\"d\":\"";
    frame += slice;
    frame += "\"}";

    if (!publishQoS1(topic, frame, false)) {
      logf("[LiteGSM] [SMART] Falha na parte %u/%u. Abortando quadro %s.\n",
           (unsigned)(idx + 1), (unsigned)totalParts, msgId);
      return false;
    }
    safeDelay(80);
  }
  return true;
}

bool LiteGSM::sendRawTcpChecked(uint8_t mux, const uint8_t* data, size_t len, uint32_t ackTimeoutMs) {
  _diag.lastCipSendPrompt = false;
  _diag.lastCipSendReq    = len;
  _diag.lastCipSendCnf    = 0;

  if (!data || len == 0 || len > TCP_MTU) {
    _diag.lastStatus = LiteGSMStatus::ERR_PAYLOAD_TOO_LARGE;
    return false;
  }
  if (preFlightCheck(false, true, mux) != LiteGSMStatus::OK) return false;

  char cmd[32];
  snprintf(cmd, sizeof(cmd), "+CIPSEND=%u,%u", mux, (unsigned)len);
  if (!sendATExpect(cmd, ">", 3000)) return false;

  _diag.lastCipSendPrompt = true;
  _serialAT.write(data, len);

  int8_t r = _modem.waitResponse(ackTimeoutMs, GF("+CIPSEND:"), GF("ERROR"));
  if (r == 1) {
    String tail = _serialAT.readStringUntil('\n');
    int c1 = tail.indexOf(',');
    int c2 = tail.indexOf(',', c1 + 1);
    if (c1 >= 0 && c2 >= 0) {
      int req = tail.substring(c1 + 1, c2).toInt();
      int cnf = tail.substring(c2 + 1).toInt();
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
  logf("[LiteGSM] [RECOVERY] Iniciando recuperacao (falhas=%u | estado=%s)...\n",
       _failCount, stateToString(_state));

  if (_isSleeping)  wake(false);


if (!checkUART(true)) {
    _failCount++;
    if (_uartFails >= ATTEMPTS_SYNC_UART) {
        _uartFails = 0;
        if (rescueUART()) return connectNetwork(45000UL) && mqttConnect();
    }
    return false;
}

  // Nível 1: Reconexão limpa apenas da sessão MQTT
  if (_failCount <= 2) {
    logf("[LiteGSM] [RECOVERY N1] Reconectando sessao MQTT...\n");
    mqttDisconnect(false);
    return mqttConnect();
  }

  // Nível 2: Reinicia serviço MQTT (CMQTTSTOP) + recicla PDP/GPRS
  if (_failCount <= 4) {
    logf("[LiteGSM] [RECOVERY N2] Reciclando servico MQTT e contexto PDP...\n");
    disconnectNetwork();
    safeDelay(2000);
    return connectNetwork(45000UL) && mqttConnect();
  }

  // Nível 3: Ciclo suave de RF usando CFUN=4 (Modo Avião mantém SIM ativo!)
  if (_failCount <= 6) {
    logf("[LiteGSM] [RECOVERY N3] Ciclo suave de radio (CFUN=4 -> CFUN=1)...\n");
    mqttDisconnect(true);
    sendATExpect("+CFUN=4", "OK", 5000);
    safeDelay(2000);
    sendATExpect("+CFUN=1", "OK", 10000);
    safeDelay(_cfg.cfunStabMs);
    return connectNetwork(60000UL) && mqttConnect();
  }

  // Nível 4: Reset completo
  logf("[LiteGSM] [RECOVERY N4] Falha persistente -> Reset total do modem.\n");
  _failCount = 0;
  pulsePowerKey();
  return begin() && connectNetwork(60000UL) && mqttConnect();
}

// -----------------------------------------------------------------------------
// DIAGNÓSTICO E TABELAS
// -----------------------------------------------------------------------------

String LiteGSM::getModemTime() {
  return sendATQuery("+CCLK?", 2000);
}

void LiteGSM::printDiagnostics(uint8_t tcpMux) {
  if (!_dbg) return;
  checkVoltage();
  _dbg->println(F("\n========== [LiteGSM DIAGNOSTICO] =========="));
  _dbg->printf("FSM State   : %s | Sleeping: %d | Reboots: %u\n",
               stateToString(_state), _isSleeping, _diag.unexpectedReboots);
  _dbg->printf("VBAT (CBC)  : %u mV\n", _diag.vbatMv);
  _dbg->println("CFUN        : " + sendATQuery("+CFUN?"));
  _dbg->println("CPIN        : " + sendATQuery("+CPIN?"));
  _dbg->println("CSQ         : " + String(_modem.getSignalQuality()));
  _dbg->println("CEREG       : " + sendATQuery("+CEREG?"));
  _dbg->println("CGACT       : " + sendATQuery("+CGACT?"));
  _dbg->println("CGPADDR     : " + sendATQuery("+CGPADDR=1"));
  _dbg->println("CIPSENDMODE : " + sendATQuery("+CIPSENDMODE?"));
  _dbg->println("CMQTTCONNECT: " + sendATQuery("+CMQTTCONNECT?"));
  _dbg->println("CSCLK/CPSMS : " + sendATQuery("+CSCLK?") + " | " + sendATQuery("+CPSMS?"));
  _dbg->println("CCLK (RTC)  : " + sendATQuery("+CCLK?"));
  checkTcpAckBuffer(tcpMux, 0xFFFFFFFF);
#if defined(ESP32)
  _dbg->printf("ESP32 Heap  : %u bytes livres\n", ESP.getFreeHeap());
#endif
  _dbg->printf("Ultimo Stat : %s | LastMqttErr: %d (%s)\n",
               statusToString(_diag.lastStatus), _diag.lastMqttErr,
               decodeMqttError(_diag.lastMqttErr));
  _dbg->println(F("===========================================\n"));
}

const char* LiteGSM::decodeMqttError(int err) {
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

const char* LiteGSM::statusToString(LiteGSMStatus st){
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