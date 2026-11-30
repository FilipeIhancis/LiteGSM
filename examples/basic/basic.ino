/***********************************************************
- FILIPE IHANCIS TEIXEIRA
- filipeihancist@gmail.com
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
#define MQTT_TOPIC    "ihancis/lab_a7670/testeGSM"
#define AES_KEY       "7cc7f46dd4a82b10b23388c7eda6379b"

Neotimer   publishTimer(20000);
ESPEncrypt crypto(AES_KEY);
LiteGSM    gsm(SerialAT);

/**************************************************************************************************************************/
void alimentarWdt() {
  // esp_task_wdt_reset(); // Descomentar quando esp_task_wdt estiver ativo
}

/**************************************************************************************************************************/
void iniciarDeepSleep(uint64_t tempoSegundos)
{
    // Coloca modem em sleep, encerra SerialAT e trava DTR/TX/RX na ordem segura
    gsm.prepareForEspDeepSleep(false /*disableRF*/, false /*modemPowerCut*/, &SerialAT);

    // Travar pinos externos se precisar
    // LiteGSM::lockPinState(14, LOW);

    Serial.flush();
    esp_sleep_enable_timer_wakeup(tempoSegundos * 1000000ULL);
    esp_deep_sleep_start();
}

/**************************************************************************************************************************/
void configGSM()
{
    LiteGSMConfig cfg;

    cfg.pwrKeyPin     = -1;                     // PWRKEY aterrado -> usa AT+CRESET
    cfg.dtrPin        = MODEM_SLEEP;            // GPIO sleep do modem
    cfg.uartRxPin     = MODEM_RX;
    cfg.uartTxPin     = MODEM_TX;
    cfg.dtrSleepLevel = LOW;                    // Confirme se sua BK-A7670 inverte DTR (chip puro: HIGH=sleep)
    cfg.dtrWakeLevel  = HIGH;                   // Chip puro: LOW=wake

    cfg.apn           = "timbrasil.br";
    cfg.gprsUser      = "tim";
    cfg.gprsPass      = "tim";
    cfg.minCsq        = 8;

    cfg.mqttHost      = "broker.hivemq.com";
    cfg.mqttPort      = 1883;
    cfg.mqttUser      = "";                     // Vazio para HiveMQ público (ou preencha credenciais reais)
    cfg.mqttPass      = "";
    cfg.clientId      = "";                     // Vazio = MAC determinístico do ESP32
    cfg.cleanSession  = false;                  // Sessão persistente para QoS 1
    cfg.maxChunkSize  = 1200;

    gsm.setConfig(cfg);
    gsm.setDebug(true, &Serial);
    // gsm.setWdtCallback(alimentarWdt);

    // Solta holds dos pinos ANTES de chamar SerialAT.begin()
    gsm.releaseSleepPinHolds(false);
}

/**************************************************************************************************************************/
void setup()
{
    Serial.begin(115200);

    // configura parâmetros e libera holds de GPIO
    configGSM();

    // sobe a UART1 com os pinos livres e estáveis
    SerialAT.begin(115200, SERIAL_8N1, MODEM_RX, MODEM_TX);

    // decide automaticamente entre Cold Boot (begin) e Wakeup rápido (resume)
    if (gsm.beginOrResume()) {
        if (gsm.preFlightCheck(false) != LiteGSMStatus::OK) {
            gsm.connectNetwork();
        }
        gsm.printDiagnostics();
    }

    // coloca o modem para dormir até o primeiro disparo do publishTimer
    gsm.sleep(false);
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

                if (gsm.publishSmart(MQTT_TOPIC, criptografado)) {
                    Serial.println("[APP] Entrega confirmada pelo broker (PUBACK QoS 1)!");
                } else {
                    Serial.printf("[APP] Falha real (%s).\n",
                                  LiteGSM::statusToString(gsm.getLastDiag().lastStatus));
                    // OBS: SALVAR BACKUP AQUI
                    gsm.recoverConnection();
                }
            }
        }
        gsm.sleep(false);
    }
}