/****************************************************************************
*   Filipe Ihancis Teixeira
*   Modem GSM A7670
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


LiteGSM::LiteGSM(Stream& atSerial) : _serialAT(atSerial), _modem(atSerial) {}


void LiteGSM::setConfig(const LiteGSMConfig& cfg)
{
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


void LiteGSM::safeDelay(uint32_t ms) {
  uint32_t start = millis();
  while ((uint32_t)(millis() - start) < ms) {
    if (_wdtCb) _wdtCb();
    yield();
  }
}


void LiteGSM::flushUART() {
  while (_serialAT.available()) {
    _serialAT.read();
  }
}


void LiteGSM::logf(const char* fmt, ...)
{
    if(!_debugMode || !_dbg) return;
    
    char buf[256];
    va_list args;
    va_start(args, fmt);
    vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);
    _dbg->print(buf);
}


String LiteGSM::buildDefaultClientId()
{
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

  if (rtc_gpio_is_valid_gpio(g)) {
    rtc_gpio_hold_en(g);
  } else {
    gpio_hold_en(g);
  }
#endif
}

void LiteGSM::lockPinHighZ(int8_t pin) {
  if (pin < 0) return;
#if defined(ESP32)
  gpio_num_t g = static_cast<gpio_num_t>(pin);
  if (rtc_gpio_is_valid_gpio(g)) {
    rtc_gpio_isolate(g); // Desconecta pull-up/down e circuitos internos (consumo mínimo)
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

  // 1. Pré-carrega a direção e o nível ANTES de soltar o latch (elimina glitch)
  if (mode == OUTPUT) {
    pinMode(pin, OUTPUT);
    digitalWrite(pin, preloadedLevel);
  } else {
    pinMode(pin, mode);
  }

  // 2. Libera o hold do pino (RTC ou Digital)
  if (rtc_gpio_is_valid_gpio(g)) {
    rtc_gpio_hold_dis(g);
  } else {
    gpio_hold_dis(g);
  }
#endif
}

void LiteGSM::releaseSleepPinHolds(bool keepModemAsleep)
{
    #if defined(ESP32)
        uint8_t dtrTarget = keepModemAsleep ? _cfg.dtrSleepLevel : _cfg.dtrWakeLevel;
        unlockPinSafe(_cfg.dtrPin, OUTPUT, dtrTarget);
        unlockPinSafe(_cfg.uartTxPin, OUTPUT, HIGH);
        unlockPinSafe(_cfg.uartRxPin, INPUT, LOW);

        if (_cfg.pwrKeyPin >= 0) {
            unlockPinSafe(_cfg.pwrKeyPin, OUTPUT, HIGH);
        }

        gpio_deep_sleep_hold_dis();
        _holdsReleased = true; // Impede que beginOrResume() reexecute pinMode nos pinos UART
    #endif
}


bool LiteGSM::prepareForEspDeepSleep(bool disableRF, bool modemPowerCut, HardwareSerial* hwSerial)
{
    logf("[LiteGSM] Preparando GPIOs e modem para ESP32 Deep Sleep...\n");

    if (!modemPowerCut) {
    mqttDisconnect();
    if (disableRF) {
        _modem.gprsDisconnect();
        safeDelay(300);
        sendATExpect("+CFUN=4", "OK", 3000);
    }
    if (!sendATExpect("+CSCLK=1", "OK", 2000)) {
        logf("[LiteGSM] Aviso: CSCLK=1 sem OK — forcando nivel DTR mesmo assim.\n");
    }
    if (_cfg.dtrPin >= 0) {
        pinMode(_cfg.dtrPin, OUTPUT);
        digitalWrite(_cfg.dtrPin, _cfg.dtrSleepLevel);
        safeDelay(100);
    }
    }

    // Drena e encerra o periférico UART ANTES de travar TX/RX como GPIO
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


bool LiteGSM::beginOrResume()
{
    #if defined(ESP32)
        if (isWakingFromDeepSleep())
        {
            g_rtcState.bootCount++;
            _msgSeq    = g_rtcState.msgSeq;
            _failCount = g_rtcState.failCount;

            if (_resolvedClientId.isEmpty()) {
                _resolvedClientId = (_cfg.clientId && strlen(_cfg.clientId) > 0) ? String(_cfg.clientId) : buildDefaultClientId();
            }

            logf("[LiteGSM] Wakeup de Deep Sleep (boot #%lu | msgSeq=%u)\n",
                    g_rtcState.bootCount, _msgSeq);

            // Só solta os holds se ainda não foram soltos antes de SerialAT.begin()
            if (!_holdsReleased) {
                releaseSleepPinHolds(false);
            } else if (_cfg.dtrPin >= 0) {
                digitalWrite(_cfg.dtrPin, _cfg.dtrWakeLevel);
            }

            safeDelay(_cfg.dtrWakeStabMs);
            flushUART();

            if (checkUART(true)) {
                sendATExpect("+CSCLK=0", "OK", 1500);
                sendATExpect("+CFUN=1", "OK", 5000);
                g_rtcState.modemSleeping = false;
                logf("[LiteGSM] Modem acordou intacto via DTR!\n");
                return true;
            }

            logf("[LiteGSM] Modem nao respondeu apos DTR wake. Executando boot completo...\n");
            return begin();
        }
        // Cold Boot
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


bool LiteGSM::sendATExpect(const char* cmd, const char* expected, uint32_t timeoutMs)
{
    flushUART();
    if (!cmd || cmd[0] == '\0') {
    _serialAT.print("AT\r\n");
    } else {
    _modem.sendAT(cmd);
    }
    return (_modem.waitResponse(timeoutMs, expected) == 1);
}


String LiteGSM::sendATQuery(const char* cmd, uint32_t timeoutMs)
{
    flushUART();
    _modem.sendAT(cmd);
    String res;
    _modem.waitResponse(timeoutMs, res);
    res.trim();
    return res;
}

void LiteGSM::pulsePowerKey()
{
    if (_cfg.pwrKeyPin < 0) {
        //logf("[LiteGSM] PWRKEY desabilitado. Executando AT+CRESET.\n");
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
}

bool LiteGSM::softResetModem()
{
    logf("[LiteGSM] Aplicando Reset de Software (AT+CRESET)...\n");
    sendATExpect("&F", "OK", 2000);
    flushUART();
    _serialAT.println("AT+CRESET");

    uint32_t start = millis();
    while ((uint32_t)(millis() - start) < 25000UL)
    {
        safeDelay(1000);
        
        if (sendATExpect("", "OK", 1000)) {
            logf("[LiteGSM] Modem reiniciado com sucesso.\n");
            sendATExpect("E0", "OK", 1500);
            sendATExpect("+CSCLK=0", "OK", 1500);
            sendATExpect("+CEDRXS=0", "OK", 1500);
            sendATExpect("+CPSMS=0", "OK", 1500);
            sendATExpect("+CFUN=1", "OK", 5000);
            safeDelay(_cfg.cfunStabMs);
            return true;
        }
    }
    logf("[LiteGSM] ERRO: Modem nao respondeu apos AT+CRESET.\n");
    return false;
}

bool LiteGSM::begin()
{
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

    flushUART();
    safeDelay(_cfg.energyStabMs);

    // 1. Sincronia UART
    bool synced = false;
    for (int i = 0; i < 10; i++) {
        if (sendATExpect("", "OK", 1000)) {
            synced = true;
            break;
        }
        safeDelay(200);
    }

    if (!synced) {
        logf("[LiteGSM] UART sem resposta. Tentando recuperacao de boot...\n");
        if (_cfg.pwrKeyPin >= 0) {
            pulsePowerKey();
        } else {
            softResetModem();
        }
        synced = checkUART(true);
    }

    if (!synced) {
        _diag.lastStatus = LiteGSMStatus::ERR_UART_NO_RESPONSE;
        logf("[LiteGSM] FALHA CRITICA: UART inacessivel.\n");
        return false;
    }

    // 2. Configurações de estabilidade do A7670
    sendATExpect("E0", "OK", 2000);             // Echo OFF
    sendATExpect("+CMEE=2", "OK", 2000);        // Erros detalhados
    sendATExpect("+CNMP=38", "OK", 2000);       // LTE Only
    sendATExpect("+CSCLK=0", "OK", 1500);       // Desativa sleep UART durante init
    sendATExpect("+CEDRXS=0", "OK", 1500);      // Desativa eDRX
    sendATExpect("+CPSMS=0", "OK", 1500);       // Desativa PSM
    sendATExpect("+CTZR=0", "OK", 1500);        // Sem URC de timezone sujando UART
    sendATExpect("+CTZU=1", "OK", 1500);        // Auto-sync RTC via operadora

    if (!sendATExpect("+CFUN=1", "OK", 10000)) {
        _diag.lastStatus = LiteGSMStatus::ERR_RADIO_OFF;
        logf("[LiteGSM] ERRO: Falha ao ativar radio (CFUN=1).\n");
        return false;
    }
    safeDelay(_cfg.cfunStabMs);

    if (!checkSIM(10000UL)) {
        _diag.lastStatus = LiteGSMStatus::ERR_SIM_NOT_READY;
        logf("[LiteGSM] ERRO: SIM Card nao esta pronto.\n");
        return false;
    }

    logf("[LiteGSM] Modem inicializado | ClientID: %s\n", _resolvedClientId.c_str());
    return true;
}

bool LiteGSM::configureSafeTcpParams()
{
    // CIPSENDMODE=0 na tinygsm
    // forçar CIPSENDMODE=1 (aguarda TCP ACK real do peer) e TCP Keep-Alive
    bool okMode = sendATExpect("+CIPSENDMODE=1", "OK", 2000);
    sendATExpect("+CIPTIMEOUT=75000,15000,20000", "OK", 2000);

    // TCP Keep-Alive: ativo=1, idle=30s, retries=3, interval=10s
    sendATExpect("+CTCPKA=1,30,3,10", "OK", 2000);

    int modeRead = -1;
    checkCipSendMode(&modeRead);
    logf("[LiteGSM] TCP Seguro -> CIPSENDMODE=%d (%s)\n", modeRead, okMode ? "OK" : "FAIL");
    return okMode;
}

bool LiteGSM::connectNetwork(uint32_t netTimeoutMs)
{
    if (!checkUART(true)) return false;

    logf("[LiteGSM] Aguardando registro na rede LTE...\n");

    if (!_modem.waitForNetwork(netTimeoutMs)) {
        _diag.lastStatus = LiteGSMStatus::ERR_NOT_REGISTERED_LTE;
        logf("[LiteGSM] FALHA no registro LTE.\n");
        return false;
    }

    logf("[LiteGSM] Conectando APN: %s\n", _cfg.apn);

    if (!_modem.gprsConnect(_cfg.apn, _cfg.gprsUser, _cfg.gprsPass)) {
        _diag.lastStatus = LiteGSMStatus::ERR_PDP_INACTIVE;
        logf("[LiteGSM] FALHA ao conectar GPRS/APN.\n");
        return false;   
    }

    // Reaplica CIPSENDMODE=1 porque gprsConnect() do TinyGSM força 0
    configureSafeTcpParams();

    if (!checkIP()) {
        _diag.lastStatus = LiteGSMStatus::ERR_INVALID_IP;
        return false;
    }

    logf("[LiteGSM] Rede pronta! IP: %s | CSQ: %d\n", _diag.localIP.c_str(), _modem.getSignalQuality());
    return true;
}

bool LiteGSM::disconnectNetwork() {
  mqttDisconnect();
  return _modem.gprsDisconnect();
}

bool LiteGSM::checkUART(bool attemptSync)
{
    if (sendATExpect("", "OK", 1000)) {
        _uartFails = 0;
        _diag.uartOk = true;
        return true;
    }

    if (attemptSync) {
        for (int i = 0; i < ATTEMPTS_SYNC_UART; i++) {
            _serialAT.println();
            safeDelay(100);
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
    logf("[LiteGSM] [DIAG] UART Timeout (%u/3)\n", _uartFails);
    return false;
}

bool LiteGSM::checkRadioCFUN()
{
    String res = sendATQuery("+CFUN?", 2000);
    _diag.radioOn = (res.indexOf("+CFUN: 1") >= 0);

    if (!_diag.radioOn) {
        _diag.lastStatus = LiteGSMStatus::ERR_RADIO_OFF;
        logf("[LiteGSM] [DIAG] Radio inativo: %s\n", res.c_str());
    }
    return _diag.radioOn;
}

bool LiteGSM::checkSIM(uint32_t timeoutMs)
{
    uint32_t start = millis();
    while ((uint32_t)(millis() - start) < timeoutMs) {
        SimStatus st = _modem.getSimStatus();
        if (st == SIM_READY) {
            _diag.simReady = true;
            return true;
        }
        safeDelay(400);
    }
    _diag.simReady = false;
    _diag.lastStatus = LiteGSMStatus::ERR_SIM_NOT_READY;
    return false;
}

bool LiteGSM::checkSignal(int* outCsq)
{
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

bool LiteGSM::checkLteRegistration(int* outStat)
{
    String res = sendATQuery("+CEREG?", 2000);
    int stat = -1;
    int comma = res.indexOf(',');
    if (comma >= 0) {
    stat = res.substring(comma + 1).toInt();
    }
    _diag.ceregStat = stat;
    if (outStat) *outStat = stat;

    // 1 = Registrado rede home
    // 5 = Registrado em roaming
    bool ok = (stat == 1 || stat == 5);
    if (!ok) {
        _diag.lastStatus = LiteGSMStatus::ERR_NOT_REGISTERED_LTE;
        logf("[LiteGSM] [DIAG] Nao registrado LTE (CEREG stat=%d)\n", stat);
    }
    return ok;
}

bool LiteGSM::checkPDPContext(bool autoReactivate)
{
    String res = sendATQuery("+CGACT?", 2000);
    bool active = (res.indexOf("+CGACT: 1,1") >= 0);

    if (!active && autoReactivate) {
        logf("[LiteGSM] [RECOVERY] PDP 1 inativo. Reativando...\n");
        if (sendATExpect("+CGACT=1,1", "OK", 10000)) {
            active = true;
        }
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
    String ip = _modem.getLocalIP();
    ip.trim();

    // Fallback direto via AT+CGPADDR=1
    // sem IP privado já realiza fallback
    if (ip.isEmpty() || ip == "0.0.0.0")
    {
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

bool LiteGSM::checkNetOpen()
{
    String res = sendATQuery("+NETOPEN?", 2000);
    _diag.netOpen = (res.indexOf("+NETOPEN: 1") >= 0);

    if (!_diag.netOpen) {
        _diag.lastStatus = LiteGSMStatus::ERR_NET_CLOSED;
    }
    return _diag.netOpen;
}

bool LiteGSM::checkCipSendMode(int* outMode)
{
    String res = sendATQuery("+CIPSENDMODE?", 2000);
    int mode = -1;
    int idx = res.indexOf("+CIPSENDMODE:");
    if (idx >= 0) {
        mode = res.substring(idx + 13).toInt();
    }
    _diag.cipSendMode = mode;
    if (outMode) *outMode = mode;
    return (mode == 1);
}

bool LiteGSM::checkTcpSocketOpen(uint8_t mux)
{
    String res = sendATQuery("+CIPOPEN?", 2000);
    String prefix = "+CIPOPEN: " + String(mux) + ",\"TCP\"";
    bool open = (res.indexOf(prefix) >= 0);

    if (!open) {
        _diag.lastStatus = LiteGSMStatus::ERR_TCP_SOCKET_DEAD;
        logf("[LiteGSM] [DIAG] Socket TCP mux=%u fechado.\n", mux);
    }
    return open;
}

bool LiteGSM::checkTcpAckBuffer(uint8_t mux, uint32_t maxUnackedBytes)
{
    char cmd[24];
    snprintf(cmd, sizeof(cmd), "+CIPACK=%u", mux);
    String res = sendATQuery(cmd, 2000);

    // +CIPACK: <txlen>,<acklen>,<nacklen>
    int idx = res.indexOf("+CIPACK:");
    if (idx < 0) {
        logf("[LiteGSM] [DIAG] CIPACK indisponivel para mux=%u\n", mux);
        return false;
    }

    String vals = res.substring(idx + 8);
    vals.trim();
    int c1 = vals.indexOf(',');
    int c2 = vals.indexOf(',', c1 + 1);
    if (c1 < 0 || c2 < 0) return false;

    _diag.tcpSentBytes    = vals.substring(0, c1).toInt();
    _diag.tcpAckBytes     = vals.substring(c1 + 1, c2).toInt();
    _diag.tcpUnackedBytes = vals.substring(c2 + 1).toInt();

    logf("[LiteGSM] [DIAG] CIPACK(%u) -> Sent=%lu | Ack=%lu | Unacked=%lu\n", mux, _diag.tcpSentBytes, _diag.tcpAckBytes, _diag.tcpUnackedBytes);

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

    if (!checkUART(true))          return _diag.lastStatus;
    if (!checkRadioCFUN())         return _diag.lastStatus;
    if (!checkSIM(3000))           return _diag.lastStatus;
    if (!checkSignal())            return _diag.lastStatus;
    if (!checkLteRegistration())   return _diag.lastStatus;
    if (!checkPDPContext(false))   return _diag.lastStatus;
    if (!checkIP())                return _diag.lastStatus;

    if (checkMqtt && !isMqttReallyConnected()) {
        _diag.lastStatus = LiteGSMStatus::ERR_MQTT_NOT_CONNECTED;
        return _diag.lastStatus;
    }

    if (checkRawTcp) {
        if (!checkNetOpen())                   return _diag.lastStatus;
        if (!checkTcpSocketOpen(tcpMux))       return _diag.lastStatus;
        if (!checkTcpAckBuffer(tcpMux, 1024))  return _diag.lastStatus;
    }

    _diag.lastStatus = LiteGSMStatus::OK;
    return LiteGSMStatus::OK;
}


bool LiteGSM::startMqttServiceClean()
{
    // Verifica se o serviço já está rodando
    // reinicialização limpa
    flushUART();
    _modem.sendAT("+CMQTTSTART");
    int8_t r = _modem.waitResponse(10000UL, GF("+CMQTTSTART:"), GF("ERROR"));

    if (r == 1) {
        String tail = _serialAT.readStringUntil('\n');
        int err = tail.toInt();
        logf("[LiteGSM] CMQTTSTART -> err=%d (%s)\n", err, decodeMqttError(err));
        return (err == 0);
    }
    // Se retornou ERROR, pode já estar iniciado
    // tenta prosseguir (pode ja estar ativo)
    logf("[LiteGSM] CMQTTSTART retornou ERROR. Prosseguindo...\n");
    return true;
}

bool LiteGSM::isMqttReallyConnected()
{
    // Consulta direta no firmware do modem
    String res = sendATQuery("+CMQTTCONNECT?", 2000);

    // Conectado:    +CMQTTCONNECT: 0,"tcp://host:port",60,0,...
    // Desconectado: +CMQTTCONNECT: 0
    String prefix = "+CMQTTCONNECT: " + String(MQTT_IDX) + ",\"";
    _diag.mqttConnected = (res.indexOf(prefix) >= 0);

    return _diag.mqttConnected;
}

bool LiteGSM::mqttConnect(const char* willTopic, const char* willMsg, uint8_t willQos)
{
    if (isMqttReallyConnected()) {
    return true;
    }

    // Valida camadas inferiores antes de abrir sessão MQTT
    LiteGSMStatus st = preFlightCheck(false, false);
    if (st != LiteGSMStatus::OK) {
    logf("[LiteGSM] MQTT Connect abortado no Pre-Flight: %s\n", statusToString(st));
    return false;
    }

    startMqttServiceClean();

    // Libera cliente anterior (caso tenha)
    sendATExpect("+CMQTTDISC=0,30", "+CMQTTDISC:", 3000);
    sendATExpect("+CMQTTREL=0", "OK", 2000);

    // client_index 0 (0=TCP, 1=SSL/TLS)
    uint8_t serverType = _cfg.useTls ? 1 : 0;
    char cmd[256];
    snprintf(cmd, sizeof(cmd), "+CMQTTACCQ=%u,\"%s\",%u",
            MQTT_IDX, _resolvedClientId.c_str(), serverType);
    if (!sendATExpect(cmd, "OK", 3000)) {
    logf("[LiteGSM] FALHA em CMQTTACCQ.\n");
    return false;
    }

    // Configurações MQTT 3.1.1 + optimeout + UTF8 flexível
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

    // Last Will and Testament 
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

    // Monta URL tcp://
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

    flushUART();
    _modem.sendAT(cmd);
    int8_t r = _modem.waitResponse(30000UL, GF("+CMQTTCONNECT:"), GF("ERROR"));
    if (r == 1) {
    String tail = _serialAT.readStringUntil('\n');
    int comma = tail.indexOf(',');
    int err = (comma >= 0) ? tail.substring(comma + 1).toInt() : -1;
    _diag.lastMqttErr = err;
    _diag.mqttConnected = (err == 0);
    logf("[LiteGSM] CMQTTCONNECT -> err=%d (%s)\n", err, decodeMqttError(err));
    if (err == 0) {
        _failCount = 0;
        return true;
    }
    } else {
    _diag.mqttConnected = false;
    logf("[LiteGSM] CMQTTCONNECT falhou/timeout.\n");
    }

    _failCount++;
    return false;
}

bool LiteGSM::mqttDisconnect()
{
    if (isMqttReallyConnected()) {
        flushUART();
        _modem.sendAT("+CMQTTDISC=0,30");
        _modem.waitResponse(10000UL, GF("+CMQTTDISC:"), GF("ERROR"));
    }
    sendATExpect("+CMQTTREL=0", "OK", 2000);
    flushUART();
    _modem.sendAT("+CMQTTSTOP");
    _modem.waitResponse(5000UL, GF("+CMQTTSTOP:"), GF("ERROR"));
    _diag.mqttConnected = false;
    return true;
}

bool LiteGSM::publishQoS1(const char* topic, const String& payload, bool retain) {
  return publishQoS1(topic, payload.c_str(), payload.length(), retain);
}

bool LiteGSM::publishQoS1(const char* topic, const char* payload, size_t len, bool retain)
{
    _diag.topicPromptOk   = false;
    _diag.payloadPromptOk = false;

    if (!topic || !payload || len == 0 || len > 10240) {
        _diag.lastStatus = LiteGSMStatus::ERR_PAYLOAD_TOO_LARGE;
        logf("[LiteGSM] [PUB] Abortado: tamanho invalido (%u B | max 10240 B)\n", (unsigned)len);
        return false;
    }

    // barreira anti-falso-positivo
    LiteGSMStatus st = preFlightCheck(true, false);
    if (st != LiteGSMStatus::OK) {
        logf("[LiteGSM] [PUB] Abortado no Pre-Flight -> %s\n", statusToString(st));
        _failCount++;
        return false;
    }

    char cmd[64];

    // define Tópico
    size_t topicLen = strlen(topic);
    snprintf(cmd, sizeof(cmd), "+CMQTTTOPIC=%u,%u", MQTT_IDX, (unsigned)topicLen);

    if (!sendATExpect(cmd, ">", 3000)) {
        _diag.lastStatus = LiteGSMStatus::ERR_MQTT_TOPIC_REJECTED;
        logf("[LiteGSM] [PUB] Modem REJEITOU prompt '>' em CMQTTTOPIC.\n");
        _failCount++;
        return false;
    }
    _diag.topicPromptOk = true;
    _serialAT.write((const uint8_t*)topic, topicLen);

    if (_modem.waitResponse(3000) != 1) {
        _diag.lastStatus = LiteGSMStatus::ERR_MQTT_TOPIC_REJECTED;
        logf("[LiteGSM] [PUB] Erro ao confirmar bytes do topico.\n");
        _failCount++;
        return false;
    }

    // define Payload (audita prompt '>')
    snprintf(cmd, sizeof(cmd), "+CMQTTPAYLOAD=%u,%u", MQTT_IDX, (unsigned)len);
    if (!sendATExpect(cmd, ">", 3000)) {
        _diag.lastStatus = LiteGSMStatus::ERR_MQTT_PAYLOAD_REJECTED;
        logf("[LiteGSM] [PUB] Modem REJEITOU prompt '>' em CMQTTPAYLOAD (%u B).\n", (unsigned)len);
        _failCount++;
        return false;
    }
    _diag.payloadPromptOk = true;
    _serialAT.write((const uint8_t*)payload, len);

    if (_modem.waitResponse(5000) != 1) {
        _diag.lastStatus = LiteGSMStatus::ERR_MQTT_PAYLOAD_REJECTED;
        logf("[LiteGSM] [PUB] Erro ao confirmar gravacao do payload na UART.\n");
        _failCount++;
        return false;
    }

    // dispara publicação em QoS 1 e aguarda PUBACK real do broker
    uint8_t timeoutS = constrain(_cfg.pubTimeoutS, 1, 180);
    snprintf(cmd, sizeof(cmd), "+CMQTTPUB=%u,1,%u,%u", MQTT_IDX, timeoutS, retain ? 1 : 0);
    logf("[LiteGSM] [PUB] Enviando %u B em QoS 1 (timeout=%us)...\n", (unsigned)len, timeoutS);

    flushUART();
    _modem.sendAT(cmd);
    int8_t r = _modem.waitResponse((uint32_t)(timeoutS + 5) * 1000UL, GF("+CMQTTPUB:"), GF("ERROR"));

    if (r == 1)
    {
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
        logf("[LiteGSM] [PUB] Timeout ou ERROR aguardando PUBACK do broker.\n");
    }

    _diag.lastStatus = LiteGSMStatus::ERR_MQTT_PUB_FAILED;
    _failCount++;
    return false;
}


bool LiteGSM::publishSmart(const char* topic, const String& payload, size_t maxChunkOverride)
{
    // realiza fragmentacao automatica

    size_t limit = (maxChunkOverride > 0) ? maxChunkOverride : _cfg.maxChunkSize;
    if (limit < 128) limit = 128;
    if (limit > 9500) limit = 9500;     // Margem de segurança abaixo dos 10240 B do A7670

    // Se couber inteiro dentro do limite definido, publica direto sem overhead
    if (payload.length() <= limit) {
        return publishQoS1(topic, payload, false);
    }

    // Reserva margem para o envelope JSON {"m":"XXXX","i":12,"n":12,"d":"..."} (~48 B)
    const size_t dataPerChunk = (limit > 64) ? (limit - 64) : limit;
    const size_t totalLen     = payload.length();
    const size_t totalParts   = (totalLen + dataPerChunk - 1) / dataPerChunk;

    char msgId[12];
    snprintf(msgId, sizeof(msgId), "%04X", ++_msgSeq);

    logf("[LiteGSM] [SMART] Payload (%u B) > limite (%u B). Fragmentando em %u partes (id=%s)\n",(unsigned)totalLen, (unsigned)limit, (unsigned)totalParts, msgId);

    for (size_t idx = 0; idx < totalParts; idx++)
    {
        size_t offset = idx * dataPerChunk;
        size_t chunkLen = min(dataPerChunk, totalLen - offset);

        // Escapa aspas/barras caso o payload não seja Base64 puro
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

        logf("[LiteGSM] [SMART] Parte %u/%u (%u B)...\n",
                (unsigned)(idx + 1), (unsigned)totalParts, (unsigned)frame.length());

        if (!publishQoS1(topic, frame, false)) {
            logf("[LiteGSM] [SMART] Falha na parte %u/%u. Abortando quadro (id=%s).\n", (unsigned)(idx + 1), (unsigned)totalParts, msgId);
            return false; 
        }
        safeDelay(80);
    }
    logf("[LiteGSM] [SMART] Quadro %s completo e confirmado (QoS 1)!\n", msgId);
    return true;
}


bool LiteGSM::sendRawTcpChecked(uint8_t mux, const uint8_t* data, size_t len, uint32_t ackTimeoutMs)
{
    _diag.lastCipSendPrompt = false;
    _diag.lastCipSendReq    = len;
    _diag.lastCipSendCnf    = 0;

    if (!data || len == 0 || len > TCP_MTU) {
        logf("[LiteGSM] [CIPSEND] Rejeitado: %u B excede limite MTU A7670.\n", (unsigned)len);
        _diag.lastStatus = LiteGSMStatus::ERR_PAYLOAD_TOO_LARGE;
        return false;
    }

    if (preFlightCheck(false, true, mux) != LiteGSMStatus::OK) {
        return false;
    }

    char cmd[32];
    snprintf(cmd, sizeof(cmd), "+CIPSEND=%u,%u", mux, (unsigned)len);
    if (!sendATExpect(cmd, ">", 3000)) {
        logf("[LiteGSM] [CIPSEND] Modem NAO aceitou comando (sem prompt '>').\n");
        return false;
    }

    _diag.lastCipSendPrompt = true;
    _serialAT.write(data, len);

    // CIPSENDMODE=1, +CIPSEND: <mux>,<req>,<cnf> só chega após TCP ACK do servidor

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

        logf("[LiteGSM] [CIPSEND] Prompt=OK | Req=%d | Cnf=%d | Modo=%d\n",
            req, cnf, _diag.cipSendMode);

        if (cnf == req && req == (int)len) {
        return true;
        }
        // Regra SIMCom: se cnf != req, o socket tornou-se inutilizável -> fecha imediatamente
        logf("[LiteGSM] [CIPSEND] ERRO FATAL no socket (cnf!=req). Fechando mux=%u.\n", mux);
        snprintf(cmd, sizeof(cmd), "+CIPCLOSE=%u", mux);
        sendATExpect(cmd, "OK", 3000);
        return false;
    }
    }

    logf("[LiteGSM] [CIPSEND] Timeout/ERROR esperando confirmacao TCP ACK.\n");
    return false;
}


bool LiteGSM::recoverConnection()
{
    logf("[LiteGSM] [RECOVERY] Iniciando recuperacao (falhas=%u)...\n", _failCount);

    if (!checkUART(true)) {
    if (_uartFails >= ATTEMPTS_SYNC_UART) {
        pulsePowerKey();
        _uartFails = 0;
    }
    return false;
    }

    // Reconexão limpa do MQTT
    if (_failCount <= 2) {
        logf("[LiteGSM] [RECOVERY N1] Reconectando sessao MQTT\n");
        mqttDisconnect();
        return mqttConnect();
    }

    // Recicla PDP / GPRS
    if (_failCount <= 4) {
        logf("[LiteGSM] [RECOVERY N2] Reciclando contexto PDP/GPRS\n");
        disconnectNetwork();
        safeDelay(2000);
        if (connectNetwork())   return mqttConnect();
        return false;
    }

    // Ciclo suave de RF (CFUN=0 -> CFUN=1)
    if (_failCount <= 6) {
        logf("[LiteGSM] [RECOVERY N3] Ciclo de radio (CFUN=0/1)\n");
        sendATExpect("+CFUN=0", "OK", 5000);
        safeDelay(1500);
        sendATExpect("+CFUN=1", "OK", 10000);
        safeDelay(_cfg.cfunStabMs);
        if (connectNetwork())   return mqttConnect();
        return false;
    }

    // Reset completo (AT+CRESET ou PWRKEY se habilitado)
    logf("[LiteGSM] [RECOVERY N4] Falha persistente. Reset total do modem...\n");
    _failCount = 0;

    pulsePowerKey(); // Chama AT+CRESET automaticamente se pwrKeyPin < 0

    if (begin() && connectNetwork())  return mqttConnect();
    return false;
}

bool LiteGSM::sleep(bool disableRF)
{
    logf("[LiteGSM] Entrando em Sleep (disableRF=%d)...\n", disableRF);

    // Sempre fecha MQTT antes de dormir para evitar sessão órfã
    mqttDisconnect();

    if (disableRF) {
        _modem.gprsDisconnect();
        safeDelay(500);
        if (!sendATExpect("+CFUN=4", "OK", 3000)) {
            logf("[LiteGSM] Erro ao entrar em modo aviao (CFUN=4).\n");
            return false;
        }
    }

    if (!sendATExpect("+CSCLK=1", "OK", 2000)) {
        logf("[LiteGSM] Erro em CSCLK=1.\n");
        return false;
    }

    if (_cfg.dtrPin >= 0) {
        digitalWrite(_cfg.dtrPin, _cfg.dtrSleepLevel);
        safeDelay(100);
    }
    logf("[LiteGSM] Modem em Sleep.\n");
    return true;
}


bool LiteGSM::wake(bool wakeRF)
{
    logf("[LiteGSM] Acordando modem (wakeRF=%d)...\n", wakeRF);

    if (_cfg.dtrPin >= 0) {
    digitalWrite(_cfg.dtrPin, _cfg.dtrWakeLevel);
    safeDelay(50);
    }
    flushUART();

    if (!checkUART(true)) return false;
    sendATExpect("+CSCLK=0", "OK", 1500);

    if (wakeRF) {
    if (!sendATExpect("+CFUN=1", "OK", 10000)) return false;
    safeDelay(_cfg.cfunStabMs);
    return begin();
    }
    return true;
}

String LiteGSM::getModemTime() {
    return sendATQuery("+CCLK?", 2000);
}

void LiteGSM::printDiagnostics(uint8_t tcpMux)
{
    if (!_dbg) return;

    _dbg->println(F("\n[LiteGSM DIAGNOSTICO]"));
    _dbg->println("CFUN        : " + sendATQuery("+CFUN?"));
    _dbg->println("CPIN        : " + sendATQuery("+CPIN?"));
    _dbg->println("CSQ         : " + String(_modem.getSignalQuality()));
    _dbg->println("CEREG       : " + sendATQuery("+CEREG?"));
    _dbg->println("CGACT       : " + sendATQuery("+CGACT?"));
    _dbg->println("CGPADDR     : " + sendATQuery("+CGPADDR=1"));
    _dbg->println("NETOPEN     : " + sendATQuery("+NETOPEN?"));
    _dbg->println("CIPSENDMODE : " + sendATQuery("+CIPSENDMODE?"));
    _dbg->println("CIPOPEN     : " + sendATQuery("+CIPOPEN?"));
    checkTcpAckBuffer(tcpMux, 0xFFFFFFFF);
    _dbg->println("CMQTTCONNECT: " + sendATQuery("+CMQTTCONNECT?"));
    _dbg->println("CPSMS/CSCLK : " + sendATQuery("+CPSMS?") + " | " + sendATQuery("+CSCLK?"));
    _dbg->println("CCLK (RTC)  : " + sendATQuery("+CCLK?"));
    #if defined(ESP32)
        _dbg->printf("ESP32 Heap  : %u bytes livres\n", ESP.getFreeHeap());
    #endif
    _dbg->printf("Ultimo Stat : %s | LastMqttErr: %d (%s)\n", statusToString(_diag.lastStatus), _diag.lastMqttErr, decodeMqttError(_diag.lastMqttErr));
    _dbg->println(F("--\n"));
}

const char* LiteGSM::decodeMqttError(int err)
{
  switch (err) {
    case 0:  return "OK (Sucesso / PUBACK recebido)";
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
    case 17: return "Timeout (sem PUBACK/resposta)";
    case 18: return "Topico vazio";
    case 19: return "Cliente ja em uso";
    case 20: return "Cliente nao adquirido (ACCQ)";
    case 21: return "Cliente nao liberado (REL)";
    case 22: return "Tamanho fora da faixa";
    case 23: return "Rede ja esta aberta";
    case 24: return "Falha de pacote MQTT";
    case 25: return "Erro de DNS";
    default: return "Erro desconhecido";
  }
}

const char* LiteGSM::statusToString(LiteGSMStatus st)
{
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
    case LiteGSMStatus::ERR_TIMEOUT:               return "ERR_TIMEOUT";
    default:                                       return "UNKNOWN";
  }
}