/****************************************************************************
*   Filipe Ihancis Teixeira
*   Modem GSM A7670
****************************************************************************/

#pragma once

#include <Arduino.h>

#if defined(ESP32)
  #include <driver/gpio.h>
  #include <driver/rtc_io.h>
  #include <esp_sleep.h>
#endif


#if !defined(TINY_GSM_MODEM_SIM800) && \
    !defined(TINY_GSM_MODEM_SIM7000) && \
    !defined(TINY_GSM_MODEM_SIM7600) && \
    !defined(TINY_GSM_MODEM_A7672X)
  #define TINY_GSM_MODEM_SIM7600
#endif

#include <TinyGsmClient.h>

#ifndef TINY_GSM_RX_BUFFER
  #define TINY_GSM_RX_BUFFER 1024
#endif

#include <TinyGsmClient.h>

// Definições
#define TCP_MTU             1500
#define ATTEMPTS_SYNC_UART  3


// Códigos de status
enum class LiteGSMStatus : uint8_t
{
  OK = 0,
  ERR_UART_NO_RESPONSE,
  ERR_RADIO_OFF,                
  ERR_SIM_NOT_READY,
  ERR_SIGNAL_TOO_LOW,
  ERR_NOT_REGISTERED_LTE,
  ERR_PDP_INACTIVE,
  ERR_INVALID_IP,
  ERR_NET_CLOSED,
  ERR_TCP_SOCKET_DEAD,
  ERR_TCP_BUFFER_CONGESTED,
  ERR_MQTT_NOT_CONNECTED,
  ERR_MQTT_TOPIC_REJECTED,
  ERR_MQTT_PAYLOAD_REJECTED,
  ERR_MQTT_PUB_FAILED,
  ERR_PAYLOAD_TOO_LARGE,
  ERR_TIMEOUT
};


// Configurações do objeto LiteGSM
struct LiteGSMConfig
{
  // Pinos (-1 desabilita gpio)
  int8_t  pwrKeyPin       = -1;         // -1 = PWRKEY aterrado
  int8_t  dtrPin          = 5;          // Pino SLEEP/DTR (-1 se não usado)
  uint8_t dtrSleepLevel   = LOW;        // Ajuste conforme fabricante do modulo
  uint8_t dtrWakeLevel    = HIGH;       // Ajuste conforme fabricante do modulo

  // Pinos UART (opcionais, mas recomendados para blindagem no Deep Sleep)
  int8_t  uartRxPin       = 16;     // -1 se não quiser que LiteGSM gerencie RX no sleep
  int8_t  uartTxPin       = 17;     // -1 se não quiser que LiteGSM gerencie TX no sleep
  uint32_t dtrWakeStabMs  = 300;    // Estabilização da UART após pulsar DTR (ms)

  // Configurações Rede Celular
  const char* apn         = "timbrasil.br";
  const char* gprsUser    = "tim";
  const char* gprsPass    = "tim";
  uint8_t     minCsq      = 8;          // Sinal mínimo aceitável (0..31) para tentar publicação mqtt

  // Configurações Broker MQTT (pilha nativa AT+CMQTT*)
  const char* mqttHost    = "broker.hivemq.com";
  uint16_t    mqttPort    = 1883;
  const char* mqttUser    = "";
  const char* mqttPass    = "";
  const char* clientId    = "";         // Se vazio, gera MAC do ESP32
  uint16_t    keepAliveS  = 60;
  uint8_t     pubTimeoutS = 30;         // Timeout esperando PUBACK (QoS 1)
  uint8_t     opTimeoutS  = 30;         // AT+CMQTTCFG="optimeout" (20..120s)
  bool        cleanSession = false;     // false recomendado para QoS 1 com Client ID fixo
  bool        useTls      = false;      // true = MQTTS nativo (porta 8883) , usa-se espencrypt
  uint8_t     sslCtxIndex = 0;

  // Fragmentação de aplicação (publishSmart)
  size_t      maxChunkSize = 1200;      // Limite por frame MQTT (<= 10240 B no CMQTT)

  // Tempos (deterministicos)
  uint32_t    energyStabMs = 3000;
  uint32_t    cfunStabMs   = 5000;
  uint32_t    pwrPulseMs   = 1500;
  uint32_t    bootStabMs   = 8000;
};

 
// Estrutura de telemetria e diagnose
// OBS: Checar datasheet AX (na pasta)
struct LiteGSMDiag
{
  bool          uartOk             = false;
  bool          radioOn            = false;
  bool          simReady           = false;
  int           csq                = 99;
  int           ceregStat          = -1;            // 1=Home, 5=Roaming
  bool          pdpActive          = false;
  String        localIP            = "0.0.0.0";
  bool          netOpen            = false;
  int           cipSendMode        = -1;            // Esperado: 1
  bool          mqttConnected      = false;

  // MQTT nativo (QoS 1)
  bool          topicPromptOk      = false;
  bool          payloadPromptOk    = false;
  int           lastMqttErr        = 0;   // Código <err> do manual A7670

  // socket TCP / CIPSEND
  bool          lastCipSendPrompt  = false;
  int           lastCipSendReq     = 0;
  int           lastCipSendCnf     = 0;
  uint32_t      tcpSentBytes       = 0;
  uint32_t      tcpAckBytes        = 0;
  uint32_t      tcpUnackedBytes    = 0;
  
  uint32_t      freeHeap           = 0;
  LiteGSMStatus lastStatus         = LiteGSMStatus::OK;
};

using WdtFeedCallback = void (*)();


class LiteGSM
{
public:
  
    explicit LiteGSM(Stream& atSerial);

    // Configuração e depuração
    void setConfig(const LiteGSMConfig& cfg);
    void setDebug(bool enabled, Stream* debugStream = &Serial);
    void setWdtCallback(WdtFeedCallback cb);

    // Ciclo de vida do hardware e rede
    bool begin();
    bool connectNetwork(uint32_t netTimeoutMs = 60000UL);
    bool disconnectNetwork();
    bool softResetModem();                  // AT+CRESET
    void pulsePowerKey();                   // Só atua se pwrKeyPin >= 0
    bool sleep(bool disableRF = false);
    bool wake(bool wakeRF = false);

    // Sessão MQTT Nativa (AT+CMQTT*)
    bool mqttConnect(const char* willTopic = nullptr, const char* willMsg = nullptr, uint8_t willQos = 1);
    bool mqttDisconnect();
    bool isMqttReallyConnected();   // Consulta direta AT+CMQTTCONNECT? (sem cache!)

    // Publicação com (QoS 1)
    bool publishQoS1(const char* topic, const char* payload, size_t len, bool retain = false);
    bool publishQoS1(const char* topic, const String& payload, bool retain = false);

    // Publicação inteligente com frag automatica
    bool publishSmart(const char* topic, const String& payload, size_t maxChunkOverride = 0);

    // Camada anti falso positivo
    bool checkUART(bool attemptSync = true);
    bool checkRadioCFUN();
    bool checkSIM(uint32_t timeoutMs = 10000UL);
    bool checkSignal(int* outCsq = nullptr);
    bool checkLteRegistration(int* outStat = nullptr);
    bool checkPDPContext(bool autoReactivate = false);
    bool checkIP(String* outIp = nullptr);
    bool checkNetOpen();
    bool checkCipSendMode(int* outMode = nullptr);
    bool checkTcpSocketOpen(uint8_t mux = 0);
    bool checkTcpAckBuffer(uint8_t mux = 0, uint32_t maxUnackedBytes = 0);

    LiteGSMStatus preFlightCheck(bool checkMqtt = true, bool checkRawTcp = false, uint8_t tcpMux = 0);

    // diagnose de CIPSEND (caso abra socket TCP raw via AT+CIPOPEN)
    bool sendRawTcpChecked(uint8_t mux, const uint8_t* data, size_t len, uint32_t ackTimeoutMs = 15000UL);

    // Recuperação escalonada (Níveis 1 a 4)
    bool recoverConnection();

    // Diagnóstico e utilitários
    void   printDiagnostics(uint8_t tcpMux = 0);
    String sendATQuery(const char* cmd, uint32_t timeoutMs = 3000UL);
    bool   sendATExpect(const char* cmd, const char* expected = "OK", uint32_t timeoutMs = 2000UL);
    String getModemTime(); // AT+CCLK?
    const LiteGSMDiag& getLastDiag() const { return _diag; }
    uint16_t getConsecutiveFails() const   { return _failCount; }

    static const char* decodeMqttError(int err);
    static const char* statusToString(LiteGSMStatus st);

    // Ciclo de vida ciente de Deep Sleep / Light Sleep do ESP32
    bool beginOrResume();     // Substitui begin() no setup() ,  detecta Cold Boot vs Wakeup
    
    bool prepareForEspDeepSleep(bool disableRF = false, bool modemPowerCut = false, HardwareSerial* hwSerial = nullptr);
    void releaseSleepPinHolds(bool keepModemAsleep = false);

    // Utilitários de trava segura (funcionam tanto para RTC GPIO quanto para Digital GPIO)
    static void lockPinState(int8_t pin, uint8_t level);
    static void lockPinHighZ(int8_t pin);
    static void unlockPinSafe(int8_t pin, uint8_t mode, uint8_t preloadedLevel);
    static bool isWakingFromDeepSleep();
    uint32_t    getRtcBootCount() const;

    // Acesso direto ao TinyGsm subjacente (GPS, HTTP, FS, etc.)
    TinyGsm& rawModem() { return _modem; }

private:

    bool _holdsReleased = false;
    
    Stream&         _serialAT;
    TinyGsm         _modem;
    LiteGSMConfig   _cfg;
    LiteGSMDiag     _diag;
    Stream*         _dbg        = &Serial;
    bool            _debugMode  = false;
    WdtFeedCallback _wdtCb      = nullptr;

    uint8_t         _uartFails  = 0;
    uint16_t        _failCount  = 0;
    uint16_t        _msgSeq     = 0;
    String          _resolvedClientId;
    static constexpr uint8_t MQTT_IDX = 0;

    void safeDelay(uint32_t ms);
    void flushUART();
    String buildDefaultClientId();
    bool configureSafeTcpParams();
    bool startMqttServiceClean();
    void logf(const char* fmt, ...);
};