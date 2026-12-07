/****************************************************************************
*   Filipe Ihancis Teixeira
*   LiteGSM v2.0 - Modem GSM SIMCom A7670 (FSM + URC Passivo + QoS 1)
****************************************************************************/

#pragma once

#include <Arduino.h>

#if defined(ESP32)
  #include <driver/gpio.h>
  #include <driver/rtc_io.h>
  #include <esp_sleep.h>
#endif

/*

// TESTE SEM UTILIZAR A TINYGSM

// IMPORTANTE: Buffer RX DEVE ser definido ANTES do primeiro include da TinyGSM
#ifndef TINY_GSM_RX_BUFFER
  #define TINY_GSM_RX_BUFFER 1024
#endif

// Seleciona o driver A7670 por padrão (TinyGSM-fork)
#if !defined(TINY_GSM_MODEM_A7670) && \
    !defined(TINY_GSM_MODEM_A7672X) && \
    !defined(TINY_GSM_MODEM_SIM7600) && \
    !defined(TINY_GSM_MODEM_SIM800) && \
    !defined(TINY_GSM_MODEM_SIM7000)
  #define TINY_GSM_MODEM_A7670
#endif

#include <TinyGsmClient.h>
*/

// Definições
#define TCP_MTU             1500
#define ATTEMPTS_SYNC_UART  3

// Estados da Máquina de Estados (FSM) gerenciada pelo gsm.update()
enum LiteGSMState : uint8_t {
  UNINITIALIZED = 0,
  SLEEPING,
  MODEM_REBOOTED,       // Detectado via URC RDY / *ATREADY / PB DONE
  NET_DISCONNECTED,     // Sem registro LTE, sem IP ou +CMQTTNONET
  NET_READY,            // LTE + IP OK, aguardando sessão MQTT
  MQTT_READY,           // Tudo operacional para publicar em QoS 1
  RECOVERING            // Em janela de backoff aguardando próxima tentativa
};

// Códigos de status semânticos
enum class LiteGSMStatus : uint8_t {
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
  ERR_MODEM_SLEEPING,
  ERR_MODEM_REBOOTED,
  ERR_LOW_VOLTAGE,
  ERR_TIMEOUT
};

struct LiteGSMConfig
{
  // Pinos (-1 desabilita controle por GPIO)
  int8_t  pwrKeyPin       = -1;         // -1 = PWRKEY aterrado (usa AT+CRESET)
  int8_t  dtrPin          = 5;          // Pino SLEEP/DTR (-1 se não usado)
  
  // Padrão configurado para breakout BK-A7670 (transistor Q4 inverte o pino SLEEP/DTR):
  // LOW = Sleep | HIGH = Wake. Inverta para HIGH/LOW se usar módulo A7670 nu (sem inversor).
  uint8_t dtrSleepLevel   = LOW;
  uint8_t dtrWakeLevel    = HIGH;

  // Pinos UART (blindagem no ESP32 Deep Sleep)
  int8_t  uartRxPin       = 16;
  int8_t  uartTxPin       = 17;
  uint32_t dtrWakeStabMs  = 300;        // Tempo mínimo p/ clock UART acordar após DTR

  // Rede Celular
  const char* apn         = "timbrasil.br";
  const char* gprsUser    = "tim";
  const char* gprsPass    = "tim";
  uint8_t     minCsq      = 8;

  // Broker MQTT (pilha nativa AT+CMQTT*)
  const char* mqttHost    = "broker.hivemq.com";
  uint16_t    mqttPort    = 1883;
  const char* mqttUser    = "";
  const char* mqttPass    = "";
  const char* clientId    = "";         // Vazio = MAC determinístico do ESP32 (mac address)
  uint16_t    keepAliveS  = 60;
  uint8_t     pubTimeoutS = 30;
  uint8_t     opTimeoutS  = 30;
  bool        cleanSession = false;
  bool        useTls      = false;
  uint8_t     sslCtxIndex = 0;
  // Gestão de estabilidade do serviço MQTT e gsm.update()
  bool        stopMqttOnSleep       = false;    // false evita derrubar/recriar stack a cada ciclo
  uint32_t    healthCheckIntervalMs = 30000UL;  // Intervalo entre checagens ativas no update()
  bool        autoRecoverInUpdate   = true;     // Permite recuperação controlada com backoff no update()
  // Fragmentação de aplicação (publishSmart)
  size_t      maxChunkSize = 1200;

  // Tempos
  uint32_t    energyStabMs = 3000;
  uint32_t    cfunStabMs   = 5000;
  uint32_t    pwrPulseMs   = 1500;
  uint32_t    bootStabMs   = 8000;
};

struct LiteGSMDiag
{
  LiteGSMState  state              = LiteGSMState::UNINITIALIZED;
  bool          uartOk             = false;       // UART respondeu AT
  bool          radioOn            = false;       // +CFUN=1
  bool          simReady           = false;       // +CPIN=READY
  int           csq                = 99;          // 99 = sem sinal | 0-31 = CSQ
  int           ceregStat          = -1;          // -1 = desconhecido | 0-5 = CEREG status
  bool          pdpActive          = false;       // +CGACT=1
  String        localIP            = "0.0.0.0";   // IP obtido via +CGPADDR
  bool          netOpen            = false;       // +CIPSTATUS=0,1,2,3,4,5
  int           cipSendMode        = -1;          // -1 = desconhecido | 0=Normal | 1=Prompt | 2=Raw
  bool          mqttConnected      = false;       // +CMQTTCONN:0,0
  uint16_t      vbatMv             = 0;           // Tensão interna do módulo (AT+CBC)
  uint16_t      unexpectedReboots  = 0;           // Contador de reboots detectados via URC
  // MQTT QoS 1
  bool          topicPromptOk      = false;     // +CMQTTTOPIC:0,> recebido
  bool          payloadPromptOk    = false;     // +CMQTTPAYLOAD:0,> recebido
  int           lastMqttErr        = 0;         // Último erro retornado pelo broker (0=OK)
  // Auditoria TCP/CIPSEND
  bool          lastCipSendPrompt  = false;   
  int           lastCipSendReq     = 0;    
  int           lastCipSendCnf     = 0;   
  uint32_t      tcpSentBytes       = 0;  
  uint32_t      tcpAckBytes        = 0;       
  uint32_t      tcpUnackedBytes    = 0;   
  // memoria
  uint32_t      freeHeap           = 0;                   
  LiteGSMStatus lastStatus         = LiteGSMStatus::OK;
};

using WdtFeedCallback = void (*)();

class LiteGSM
{
public:

  explicit LiteGSM(Stream& atSerial);

  void setConfig(const LiteGSMConfig& cfg);
  void setDebug(bool enabled, Stream* debugStream = &Serial);
  void setWdtCallback(WdtFeedCallback cb);

  // monitoramento nao bloqueante
  void update();

  // cuclo de vida do hardware e rede
  bool begin();
  bool beginOrResume();
  bool connectNetwork(uint32_t netTimeoutMs = 60000UL, bool forceReconnect = false);
  bool disconnectNetwork();
  bool softResetModem();
  void pulsePowerKey();
  bool sleep(bool disableRF = false);
  bool sleepKeepingNetwork(bool stopMqttService = false);
  bool wake(bool wakeRF = false);

  // Sessão MQTT Nativa do modulo gsm a7670
  bool mqttConnect(const char* willTopic = nullptr, const char* willMsg = nullptr, uint8_t willQos = 1);
  bool mqttDisconnect(bool stopService = false);
  bool isMqttReallyConnected();

  // Publicação QoS 1 e fragmentação inteligente
  //bool publishQoS1(const char* topic, const char* payload, size_t len, bool retain = false);
  //bool publishQoS1(const char* topic, const String& payload, bool retain = false);
  bool publishQoS1(const char* topic, const char* payload, size_t len, bool retain = false, bool skipPreFlight = false);
  bool publishQoS1(const char* topic, const String& payload, bool retain = false, bool skipPreFlight = false);
  bool publishSmart(const char* topic, const String& payload, size_t maxChunkOverride = 0);

  // ver net/mqtt
  bool isNetReady()  const { return _state == NET_READY || _state == MQTT_READY; }
  bool isMqttReady() const { return _state == MQTT_READY; }

  // camada para ver. de falsos positivos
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
  bool sendRawTcpChecked(uint8_t mux, const uint8_t* data, size_t len, uint32_t ackTimeoutMs = 15000UL);
  
  // recuperacao da conexao (pensando no futuro ja)
  bool recoverConnection();

  // ESP32 Deep Sleep seguro
  bool prepareForEspDeepSleep(bool disableRF = false, bool modemPowerCut = false, HardwareSerial* hwSerial = nullptr);
  void releaseSleepPinHolds(bool keepModemAsleep = false);
  static void lockPinState(int8_t pin, uint8_t level);
  static void lockPinHighZ(int8_t pin);
  static void unlockPinSafe(int8_t pin, uint8_t mode, uint8_t preloadedLevel);
  static bool isWakingFromDeepSleep();
  uint32_t    getRtcBootCount() const;

  // Diagnóstico e utilitários
  void    printDiagnostics(uint8_t tcpMux = 0);
  void    sendATRaw( const char* cmd );   // envio à uart
  String  sendATQuery(const char* cmd, uint32_t timeoutMs = 3000UL);
  bool    sendATExpect(const char* cmd, const char* expected = "OK", uint32_t timeoutMs = 2000UL);
  String  getModemTime();
  int     getSignalQuality();
  String  getLocalIP();
  String  getTimestamp();

  const LiteGSMDiag& getLastDiag() const          { return _diag; }
  LiteGSMState       getState() const             { return _state; }
  bool               isSleeping() const           { return _isSleeping; }
  uint16_t           getConsecutiveFails() const  { return _failCount; }

  static const char* decodeMqttError(int err);
  static const char* statusToString(LiteGSMStatus st);
  static const char* stateToString(LiteGSMState st);

  //TinyGsm& rawModem() { return _modem; }

  bool rescueUART();
  void attachHardwareSerial(HardwareSerial* hwSerial, uint32_t baud = 115200);

private:

  Stream&         _serialAT;
  //TinyGsm         _modem;
  LiteGSMConfig   _cfg;
  LiteGSMDiag     _diag;
  Stream*         _dbg        = &Serial;
  bool            _debugMode  = false;
  WdtFeedCallback _wdtCb      = nullptr;

  HardwareSerial* _hwSerial = nullptr;
  uint32_t        _uartBaud = 115200;

  LiteGSMState    _state              = LiteGSMState::UNINITIALIZED;
  bool            _holdsReleased      = false;
  bool            _isSleeping         = false;
  bool            _mqttServiceStarted = false;
  bool            _baseConfigApplied  = false;
  bool            _expectingReboot    = false;
  uint32_t        _rebootDetectedMs   = 0;

  uint8_t         _uartFails          = 0;
  uint16_t        _failCount          = 0;
  uint16_t        _msgSeq             = 0;

  // Temporização do update() (throttling + backoff)
  uint32_t        _lastHealthCheckMs  = 0;
  uint32_t        _lastRecoveryTryMs  = 0;
  uint32_t        _recoveryBackoffMs  = 5000UL;

  // Buffer estático p/ parser de URCs (zero fragmentação de heap)
  char            _urcLine[128]       = {0};
  size_t          _urcPos             = 0;

  String          _resolvedClientId;
  static constexpr uint8_t MQTT_IDX   = 0;

  int8_t waitResponseSafe(uint32_t timeoutMs,
                          String* outData = nullptr,
                          const char* r1 = "OK",
                          const char* r2 = "ERROR",
                          const char* r3 = "+CME ERROR:");

  void safeDelay(uint32_t ms);
  void drainURCs();
  void processUrcLine(const char* line);
  void setState(LiteGSMState st);
  bool applyBaseModemSettings();
  String buildDefaultClientId();
  bool configureSafeTcpParams();
  bool startMqttServiceClean();
  void logf(const char* fmt, ...);
};