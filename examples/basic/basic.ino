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

Neotimer   publishTimer(30000);     // pub a cada 30 seg
ESPEncrypt crypto(AES_KEY);
LiteGSM    gsm(SerialAT);

// teste payload grande:
#include "PayloadTesteAccel.h"


/**************************************************************************************************************************/
void configGSM()
{
    LiteGSMConfig cfg;
    cfg.pwrKeyPin     = -1;                  // PWRKEY aterrado -> usa AT+CRESET
    cfg.dtrPin        = MODEM_SLEEP;         // GPIO sleep do modem
    cfg.uartRxPin     = MODEM_RX;
    cfg.uartTxPin     = MODEM_TX;
    cfg.dtrSleepLevel = LOW;
    cfg.dtrWakeLevel  = HIGH;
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
    cfg.autoRecoverInUpdate = false;

    gsm.setConfig(cfg);
    gsm.setDebug(true, &Serial);

    // Solta holds dos pinos ANTES de chamar SerialAT.begin()
    gsm.releaseSleepPinHolds(false);
}

/**************************************************************************************************************************/
void setup()
{
    Serial.begin(115200);

    // configura parâmetros e libera holds
    configGSM();

    // sem teto para tx de bytes
    crypto.setMaxOutputSize(0);

    // anexa os pinos 16 e 17 à UART1
    SerialAT.begin(115200, SERIAL_8N1, MODEM_RX, MODEM_TX);
    gsm.attachHardwareSerial(&SerialAT, 115200);

    // inicializa modem e firma apenas a rede GPRS/LTE
    if (gsm.beginOrResume())
    {
        if (gsm.getState() != LiteGSMState::NET_READY) {
            gsm.connectNetwork();
        }
        gsm.printDiagnostics();

        // Deixa GPRS/LTE firmado, sem socket MQTT e com o modem em sleep
        gsm.sleepKeepingNetwork(false);
    } else {
        Serial.printf("[APP] FALHA no beginOrResume()\n Status: %s\n", LiteGSM::statusToString(gsm.getLastDiag().lastStatus));
        gsm.printDiagnostics(); // Mostra CPIN, CSQ, CEREG e CFUN mesmo quando o setup falha
    }

    // NÃO chama gsm.sleep(false) aqui porque o loop() está em modo contínuo!
    publishTimer.start();
}

/**************************************************************************************************************************/
void loop()
{
    gsm.update();       // Em sleep retorna imediatamente (0 comandos AT)

    // publicação a cada 30 segundos
    if (publishTimer.repeat())
    {
        Serial.println();

        // acorda modem via DTR mantendo o GPRS/LTE intacto
        if (!gsm.wake(false)) {
            Serial.println("[APP] Falha ao acordar modem -> tentando recuperacao...");
            gsm.recoverConnection();
        }

        // renegocia APN/GPRS se a rede tiver caído durante o sleep
        if (gsm.getState() != LiteGSMState::NET_READY && gsm.getState() != LiteGSMState::MQTT_READY) {
            gsm.connectNetwork();
        }

        // abre mqtt 
        if (gsm.getState() == LiteGSMState::NET_READY) {
            gsm.mqttConnect();
        }

        // publica em qos1
        if (gsm.getState() == LiteGSMState::MQTT_READY)
        {
            // Criptografa o payload JSON antes de publicar
            //String json = "{\"id\":\"E01\",\"sens\":{\"temp_C\":23.5,\"umidade_perc\":62}}";
            String json = FPSTR(JSON_TESTE_ACCEL_GRANDE);
            String criptografado = crypto.encryptString(json);

            // Publica o payload criptografado em QoS 1 (espera PUBACK do broker)
            if (gsm.publishSmart(MQTT_TOPIC, criptografado)) {
                Serial.println("[APP] Entrega confirmada (PUBACK QoS 1)!");
            } else {
                Serial.printf("[APP] Falha (%s): gravar backup local\n", LiteGSM::statusToString(gsm.getLastDiag().lastStatus));
            }
        } else {
            Serial.printf("[APP] Sem MQTT (%s): gravar backup local\n", LiteGSM::statusToString(gsm.getLastDiag().lastStatus));
        }

        // desconecta MQTT (fecha socket) e volta para sleep mantendo GPRS/LTE
        gsm.sleepKeepingNetwork(false);
        Serial.println();
    }
}