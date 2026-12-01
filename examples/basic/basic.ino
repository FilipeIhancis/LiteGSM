/***********************************************************
- FILIPE IHANCIS TEIXEIRA
- filipeihancist@gmail.com
 ***********************************************************/

#define TINY_GSM_MODEM_A7670
#include <Arduino.h>
#include "neotimer.h"
#include "ESPEncrypt.h"
#include "LiteGSM.h"
#include <esp_task_wdt.h>

#define SerialAT      Serial1
#define MODEM_RX      16        // Conectar ao TX do modem
#define MODEM_TX      17        // Conectar ao RX do modem
#define MODEM_SLEEP   5
#define MQTT_TOPIC    "ihancis/lab_a7670/testeGSM"
#define AES_KEY       "7cc7f46dd4a82b10b23388c7eda6379b"

Neotimer   publishTimer(60000); // pub a cada 1 minuto
ESPEncrypt crypto(AES_KEY);
LiteGSM    gsm(SerialAT);

/**************************************************************************************************************************/
void configGSM()
{
    LiteGSMConfig cfg;

    cfg.pwrKeyPin     = -1;                  // PWRKEY aterrado -> usa AT+CRESET
    cfg.dtrPin        = MODEM_SLEEP;         // GPIO sleep do modem
    cfg.uartRxPin     = MODEM_RX;
    cfg.uartTxPin     = MODEM_TX;
    cfg.dtrSleepLevel = LOW;                // Padrão SIMCom A7670: HIGH = sleep
    cfg.dtrWakeLevel  = HIGH;                 // Padrão SIMCom A7670: LOW  = wake

    cfg.apn           = "timbrasil.br";
    cfg.gprsUser      = "tim";
    cfg.gprsPass      = "tim";
    cfg.minCsq        = 8;

    cfg.mqttHost      = "broker.hivemq.com";
    cfg.mqttPort      = 1883;
    cfg.mqttUser      = "";
    cfg.mqttPass      = "";
    cfg.clientId      = "";                  // Vazio = MAC determinístico do ESP32
    cfg.cleanSession  = false;
    cfg.maxChunkSize  = 1200;

    gsm.setConfig(cfg);
    gsm.setDebug(true, &Serial);

    // Solta holds dos pinos ANTES de chamar SerialAT.begin()
    gsm.releaseSleepPinHolds(false);
}

/**************************************************************************************************************************/
void setup()
{
    Serial.begin(115200);

    // 1º: configura parâmetros e libera holds (ANTES da UART!)
    configGSM();

    // 2º: agora sim anexa os pinos 16 e 17 à UART1
    SerialAT.begin(115200, SERIAL_8N1, MODEM_RX, MODEM_TX);
    gsm.attachHardwareSerial(&SerialAT, 115200);

    // 3º: inicializa modem, rede e conecta MQTT
    if (gsm.beginOrResume()) {
        if (gsm.connectNetwork()) {
            gsm.mqttConnect();
        }
        gsm.printDiagnostics();
    }

    // NÃO chama gsm.sleep(false) aqui porque o loop() está em modo contínuo!
    publishTimer.start();
}

/**************************************************************************************************************************/
void loop()
{
    gsm.update(); // Escuta URCs passivamente (0 spam AT) e checa saúde a cada 30s

    if (publishTimer.repeat()) {
        if (gsm.getState() == LiteGSMState::NET_READY) {
            gsm.mqttConnect();
        }
        if (gsm.getState() == LiteGSMState::MQTT_READY) {
            String json = "{\"id\":\"E01\",\"sens\":{\"temp_C\":23.5,\"umidade_perc\":62}}";
            String criptografado = crypto.encryptString(json);

            if (gsm.publishSmart(MQTT_TOPIC, criptografado)) {
                Serial.println("[APP] Entrega confirmada (PUBACK QoS 1)!");
            } else {
                Serial.printf("[APP] Falha (%s) -> gravar backup local\n",
                              LiteGSM::statusToString(gsm.getLastDiag().lastStatus));
            }
        }
    }
}