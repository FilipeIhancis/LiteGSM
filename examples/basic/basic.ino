/***********************************************************
 * FILIPE IHANCIS TEIXEIRA
 * filipeihancist@gmail.com
 ***********************************************************/

#include <Arduino.h>
#include "neotimer.h"
#include "ESPEncrypt.h"
#include "LiteGSM.h"
#include <esp_task_wdt.h>


#define SerialAT      Serial1
#define MODEM_RX      16
#define MODEM_TX      17
#define MODEM_SLEEP   5

#define MQTT_TOPIC    "ihancis/testeGSM"
#define AES_KEY       "7cc7f46dd4a82b10b23388c7eda6379b"

Neotimer   publishTimer(20000);
ESPEncrypt crypto(AES_KEY);
LiteGSM    gsm(SerialAT);


/**************************************************************************************************************************/
void alimentarWdt() {
  //esp_task_wdt_reset();
}

/**************************************************************************************************************************/
void configGSM()
{
    LiteGSMConfig cfg;
    cfg.pwrKeyPin     = -1;                  // PWRKEY aterrado -> usa AT+CRESET
    cfg.dtrPin        = MODEM_SLEEP;
    cfg.dtrSleepLevel = LOW;                 // Ajuste conforme sua placa BK-A7670
    cfg.dtrWakeLevel  = HIGH;
    cfg.apn           = "timbrasil.br";
    cfg.gprsUser      = "tim";
    cfg.gprsPass      = "tim";
    cfg.minCsq        = 8;
    cfg.mqttHost      = "broker.hivemq.com";
    cfg.mqttPort      = 1883;
    cfg.mqttUser      = "user-aqui";
    cfg.mqttPass      = "password_aqui";
    cfg.clientId      = "";                  // Vazio = ID determinístico pelo MAC do ESP32
    cfg.cleanSession  = false;               // Sessão persistente para QoS 1
    cfg.maxChunkSize  = 1200;                // Acima disso, fragmenta auto p/ Node-RED

    gsm.setConfig(cfg);
    gsm.setDebug(true, &Serial);
    // gsm.setWdtCallback(alimentarWdt);     //

    if (gsm.begin() && gsm.connectNetwork()) {
    gsm.printDiagnostics();
    gsm.mqttConnect("ihancis/status", "{\"online\":false}", 1);
    }

    gsm.sleep(false);
}

/**************************************************************************************************************************/
void setup()
{
    Serial.begin(115200);
    SerialAT.begin(115200, SERIAL_8N1, MODEM_RX, MODEM_TX);

    configGSM();
    publishTimer.start();
}

/**************************************************************************************************************************/
void loop()
{
    if (publishTimer.repeat())
    {
        if (gsm.wake(false))
        {
            if (gsm.preFlightCheck(false) != LiteGSMStatus::OK) {
                gsm.recoverConnection();
            }

            if (gsm.mqttConnect())
            {
                String json = "{\"id\":\"E01\",\"sens\":{\"temp_C\":23.5,\"umidade_perc\":62}}";
                String criptografado = crypto.encryptString(json);

                // Publica em QoS 1 (com fragmentação automática se > maxChunkSize)
                if (gsm.publishSmart(MQTT_TOPIC, criptografado)) {
                    Serial.println("[APP] Entrega confirmada pelo broker (PUBACK QoS 1)!");
                } else {
                    Serial.printf("[APP] Falha real (%s).\n", LiteGSM::statusToString(gsm.getLastDiag().lastStatus));
                    // OBS: SALVAR BACKUP AQUI
                    gsm.recoverConnection();
                }
            }
        }
        gsm.sleep(false);
    }
}