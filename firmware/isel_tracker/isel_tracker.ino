// Author: Eduardo S. Ferreira (ISEL), 2026
/*
 * ============================================================
 *  ISEL Asset Tracker para Velocipedes, v1.1-TESTES OTIMIZADO
 *  Projeto de Licenciatura LEETC, ISEL 2025/2026
 *
 *  Alteracoes face a v1.0:
 *    1. Persistencia de sessao LoRaWAN em RTC RAM (hibrido OTAA->ABP)
 *       elimina o JOIN a cada wake (principal consumidor de energia)
 *    2. Unconfirmed uplinks (poupa retransmissoes e downlink budget)
 *    3. TX_COMPLETE_WAIT_MS: 10s -> 6s
 *    4. LIS3DH ODR 1Hz -> 50Hz, settling time 1200ms -> 200ms
 *    5. GPS flush 3s -> 500ms (depende do GPS_MIN_SATS para validar)
 *    6. Watchdog hardware (180 s)
 *    7. Backoff exponencial nas retentativas de JOIN (15s, 30s, 60s)
 *    8. Offset de calibracao da bateria (VBAT_OFFSET_MV)
 *    9. Payload com JOIN/TTFF em uint16_t (1 byte extra cada)
 *   10. Contador de TX falhados em RTC RAM
 *   11. Refactor LIS3DH em accelConfigure() unico
 *   12. Remocao de codigo morto (appTxDutyCycle)
 *
 *  Hardware: Heltec Wireless Tracker V1.1 (sem alteracoes)
 * ============================================================
 */

#include "LoRaWan_APP.h"
#include "HT_TinyGPS++.h"
#include <Wire.h>
#include "driver/rtc_io.h"
#include "esp_private/esp_clk.h"
#include "soc/rtc.h"
#include "esp_task_wdt.h"
#include <nvs_flash.h>
#include <Preferences.h>
#include <string.h>
#include <stdlib.h>

// Variaveis internas da biblioteca Heltec LoRaWAN (todas RTC_DATA_ATTR
// na lib, preservadas atraves de deep sleep).
extern RTC_DATA_ATTR bool IsLoRaMacNetworkJoined;
// LoRaMacState e o estado da maquina LoRaMac. LORAMAC_IDLE = 0 significa
// que nao ha TX/RX em curso, McpsConfirm correu, UpLinkCounter incrementou.
extern uint32_t LoRaMacState;
// UpLinkCounter e o FCntUp. Usado para diagnostico no Serial.
extern uint32_t UpLinkCounter;


// ============================================================
//  OPCOES DE COMPILACAO
// ============================================================
#define DEBUG_SERIAL          true
// SESSION_PERSISTENCE: persistencia OTAA pura (nao hibrido com ABP).
//
// Estrategia: a biblioteca Heltec_ESP32_Dev-Boards declara todas as
// variaveis criticas de sessao (LoRaMacNwkSKey, LoRaMacAppSKey,
// LoRaMacDevAddr, UpLinkCounter, IsLoRaMacNetworkJoined) como
// RTC_DATA_ATTR, e LoRaMacInitialization respeita IsLoRaMacNetworkJoined
// (so reseta o estado se false). Em deep sleep wake, toda a sessao
// OTAA esta preservada; basta saltar o estado JOIN e ir directamente
// para SEND. NAO trocamos para modo ABP (overTheAirActivation continua
// true), apenas evitamos o LoRaWAN.join() porque ja estamos joined.
//
// IMPORTANTE: para garantir que o UpLinkCounter incrementa ANTES do
// deep sleep (evitar duplicado de FCnt no TTN), aguardamos que o
// LoRaMacState volte a LORAMAC_IDLE depois de cada TX. Isto garante
// que McpsConfirm correu e o counter foi incrementado.
#define SESSION_PERSISTENCE   true
#define ENABLE_WDT            true   // Watchdog hardware


// ============================================================
//  CREDENCIAIS TTN OTAA (preencher com valores reais)
// ============================================================
// Credenciais OTAA definidas em secrets.h (nao versionado).
// Copiar secrets.example.h para secrets.h e preencher com os valores da TTN.
#include "secrets.h"
uint8_t devEui[] = SECRET_DEV_EUI;
uint8_t appEui[] = SECRET_JOIN_EUI;
uint8_t appKey[] = SECRET_APP_KEY;

// Chaves de sessao (ABP). Inicialmente zero, sao preenchidas em runtime
// a partir da RTC RAM apos o primeiro JOIN OTAA bem sucedido.
uint8_t  nwkSKey[16] = { 0 };
uint8_t  appSKey[16] = { 0 };
uint32_t devAddr     = 0x00000000;


// ============================================================
//  PARAMETROS LORAWAN
// ============================================================
uint16_t userChannelsMask[6] = { 0x00FF, 0x0000, 0x0000,
                                  0x0000, 0x0000, 0x0000 };
LoRaMacRegion_t loraWanRegion = ACTIVE_REGION;
DeviceClass_t   loraWanClass  = CLASS_A;
bool overTheAirActivation     = true;   // pode ser alterado em runtime se houver sessao em cache
// ADR DESLIGADO: este e um dispositivo MOVEL (bicicleta). O ADR pressupoe um
// link estavel e ajusta o SF pelo historico de SNR/RSSI; numa bicicleta as
// condicoes mudam a cada minuto e o ADR pode baixar para SF7 perto de um
// gateway e depois perder uplinks ao entrar numa zona fraca antes de reagir.
// A boa pratica LoRaWAN para nos moveis e ADR off + SF fixo. Usamos SF10 fixo
// (setDefaultDR(2)): bom alcance/robustez para posicoes desconhecidas, com
// custo de energia desprezavel (o GPS domina o ciclo) e FUP folgado (~61
// uplinks/dia a 25-32B). SF12 nao compensa (airtime ~2s, FUP ~15/dia, mais
// colisoes em ambiente urbano denso).
bool loraWanAdr               = false;
bool isTxConfirmed            = false;  // OTIMIZACAO: unconfirmed por defeito
uint8_t appPort               = 1;
uint8_t confirmedNbTrials     = 1;      // irrelevante em unconfirmed
// Nota: appTxDutyCycle e referenciado por printDevParam() na biblioteca
// Heltec_ESP32_Dev-Boards. Tem de existir como simbolo global mesmo nao sendo
// usado funcionalmente (a temporizacao do ciclo e gerida via deep sleep).
uint32_t appTxDutyCycle       = 15000;


// ============================================================
//  PINOS DO HARDWARE
// ============================================================
#define PIN_VEXT        3
#define PIN_BAT_ADC     1
#define PIN_ADC_CTRL    2
#define PIN_ACCEL_INT1  6
#define PIN_ACCEL_SDA   4
#define PIN_ACCEL_SCL   5
#define PIN_GPS_RX      33
#define PIN_GPS_TX      34
#define PIN_DISP_BL     21


// ============================================================
//  PARAMETROS DO SISTEMA
// ============================================================
// GPS_TIMEOUT_S: limite total. Aumentado para 100s porque um cold start
// (efemerides perdidas no deep sleep, pois o VEXT desliga o GPS) tem TTFF
// tipico de 30-35s, e o recetor precisa de margem para estabilizar.
#define GPS_TIMEOUT_S          100
// GPS_TIMEOUT_EARLY_S: ponto de decisao adaptativa. Antecipado de 50s para 30s
// porque o early-abort passou a basear-se em SINAL real (SNR dos satelites),
// que aparece poucos segundos depois de haver ceu. Aos 30s ja da para decidir
// se ha satelites com sinal sem cortar cold starts legitimos no exterior.
#define GPS_TIMEOUT_EARLY_S    30
#define GPS_CACHE_MAX_S        3600
#define GPS_MIN_SATS           4         // sats USADOS no fix (GGA) para aceitar a posicao
// Early-abort por SINAL (NOVO): conta satelites cujo SNR (C/N0) das tramas GSV
// esta acima de GPS_SNR_MIN_DBHZ. Se ao checkpoint houver menos de
// GPS_MIN_SATS_SIGNAL satelites com sinal, aborta (provavel indoor) para poupar
// bateria. Substitui o criterio antigo que so verificava se o modulo "comunica"
// (charsProcessed), que nunca abortava indoor porque o UC6580 debita NMEA na
// mesma sem sinal de satelite.
#define GPS_SNR_MIN_DBHZ       20        // SNR minimo (dBHz) para contar um satelite "com sinal"
#define GPS_MIN_SATS_SIGNAL    1         // satelites com sinal minimos ao checkpoint para prolongar
// GPS_EARLY_ABORT_ON_MOTION: se o early-abort por falta de sinal se aplica
// tambem a wakes por MOVIMENTO. Por defeito false: numa viagem (wake=motion) a
// bicicleta esta em uso e provavelmente no exterior, por isso damos o tempo
// todo (GPS_TIMEOUT_S) para apanhar o fix do percurso, em vez de abortar aos
// 30s e perder pontos a meio. O abort agressivo por falta de sinal fica
// reservado a wakes por TIMER/outros (provavelmente parada/arrumada indoor).
// O abort por "modulo morto" (chars < 500) aplica-se sempre, em qualquer wake.
#define GPS_EARLY_ABORT_ON_MOTION  false
#define GPS_FLUSH_MS           500       // antes: 3000
// Manter o GPS LIGADO durante uma viagem (movimento sustentado) para evitar o
// cold start a cada ciclo. Com o Vext cortado no deep sleep, o UC6580 perde as
// efemerides e cada fix e um cold start, que em movimento (multipath, geometria
// a mudar) raramente fecha nos 100s. Mantendo o Vext ligado entre os TX de 7 min
// enquanto ha movimento, o GPS fica quente e re-fixa em segundos (hot start).
// Custo: ~40 mA continuos durante a viagem; so se aplica em movimento e em
// sleeps curtos (<= GPS_WARM_MAX_SLEEP_S). Parado, o Vext e cortado normalmente.
#define GPS_KEEP_WARM_IN_MOTION  true
#define GPS_WARM_MAX_SLEEP_S     600     // so manter quente em sleeps <= 10 min
#define SLEEP_DURATION_S       18000   // heartbeat base (5h)
// Heartbeat adaptativo: com a bicicleta parada ha muito tempo (varios
// heartbeats por timer sem qualquer movimento), estende o intervalo entre
// reportes para poupar wakes. O IMU continua armado, por isso o movimento e
// sempre apanhado de imediato. Conta-se em rtc_idleHeartbeats (reset a 0 em
// qualquer wake por movimento ou cold boot).
#define HEARTBEAT_IDLE_TIER1   3       // apos 3 heartbeats parados -> TIER1
#define HEARTBEAT_IDLE_TIER2   6       // apos 6 heartbeats parados -> TIER2
#define HEARTBEAT_TIER1_S      43200   // 12h
#define HEARTBEAT_TIER2_S      86400   // 24h
// Saltar o GPS em wakes por TIMER (heartbeat): um wake por timer significa que
// o IMU nao disparou, logo a bicicleta nao se moveu e a posicao nao mudou.
// Nesses ciclos nao ligamos o GPS (o maior consumidor) e enviamos so ALIVE com
// estado/bateria. O movimento dispara sempre GPS (wake por IMU).
#define SKIP_GPS_ON_TIMER_HEARTBEAT  true
// Reboot limpo por gesto USB: ligar/desligar cabo USB N vezes em X segundos.
// Cada conexao/desconexao USB gera um ESP_RST_USB. Contamos esses eventos em
// NVS (persiste atraves dos resets). Ao N-esimo evento dentro da janela X,
// chama esp_restart() para forcar um arranque limpo. Preserva sessao LoRaWAN
// e contadores historicos; apenas reinicia o firmware. Util quando o device
// parece preso num estado intermedio.
#define FACTORY_RESET_USB_COUNT     3      // numero de USB events
#define FACTORY_RESET_USB_WINDOW_S  10     // janela em segundos
#define MIN_SLEEP_S            420         // debounce apos TX bem sucedido (7 min)
// Debounce curto de recuperacao: aplicado quando o ultimo ciclo FALHOU
// (JOIN falhado ou sem sessao para enviar). Permite que o proximo movimento
// dispare nova tentativa quase de imediato, em vez de esperar os 7 min.
// 15s evita um loop puro de boots em movimento continuo (cada JOIN ja
// demora 60s, logo na pratica tenta a cada ~75s).
#define MIN_SLEEP_RETRY_S      15
#define JOIN_TIMEOUT_MS        60000UL   // 60 s por tentativa
#define TX_COMPLETE_WAIT_MS    6000UL    // antes: 10000
#define ACCEL_THRESHOLD_MG     16        // 1 LSB em +-2g = 16 mg (apenas informativo)
// Voltamos a ODR=1Hz e HP settle 1200ms (configuracao do v1.0). A 50Hz o IMU
// capturava ruido transitorio com a mesma sensibilidade THS, causando wakes
// espurios. A 1Hz a sensibilidade ao movimento mantem-se igual mas as
// amostras espacadas filtram naturalmente transitorios curtos.
#define ACCEL_HP_SETTLE_MS     1200
// Sensibilidade REDUZIDA para mitigar wakes espurios (drenagem de bateria
// observada: ~5,5%/dia vs <2%/dia esperado). Valores anteriores: THS=5 (80 mg,
// sensibilidade maxima v1.0), DUR=0 (instantaneo).
//   THS=16 -> 16 * 16 mg = 256 mg: bem acima da vibracao ambiente, mas uma
//             bicicleta a andar gera muito mais, logo nao perde movimento real.
//   DUR=5  -> 5 / ODR(50Hz) = 100 ms: o movimento tem de persistir 100 ms
//             acima do threshold, filtrando transientes curtos (porta a bater,
//             toque pontual).
// Sensibilidade ajustada para apanhar movimento suave (caminhada com o device
// no bolso) SEM tropecar na salvaguarda de INT1-stuck.
//   THS=8 -> 8 * 16 mg = 128 mg: threshold HW sensivel.
//   DUR=5 -> 100 ms: NAO usar DUR=0. Com DUR=0 (instantaneo) qualquer
//            micro-transiente (assentamento do filtro HP, ruido) faz o INT1
//            latch e o firmware classifica-o como "INT1 stuck LOW", desativando
//            o wake por IMU (recuperacao 60s) -> a deteccao de movimento fica
//            DESLIGADA e a bateria drena. DUR>0 filtra esses transientes.
//            Afinacao: se a caminhada nao for apanhada com DUR=5, baixar para
//            DUR=3 ou 2 (com serie ligado, confirmar que NAO volta o INT1 stuck).
#define ACCEL_INT_THS_LSB      8         // 128 mg
#define ACCEL_INT_DUR          5         // 100 ms (DUR=0 causava INT1 stuck em repouso)

// Verificacao de movimento em software apos wake por IMU.
// O HW continua sensivel ao maximo (80 mg). Apos cada wake por IMU, o
// firmware amostra o acelerometro durante MOTION_VERIFY_WINDOW_MS e mede
// a variabilidade peak-to-peak somada nas 3 axes. Se for inferior a
// MOTION_VERIFY_P2P_THRESHOLD, classifica como falso positivo e volta a
// dormir sem fazer ciclo TX (poupa ~550 mAs por evento espurio).
#define MOTION_VERIFY_WINDOW_MS    500
#define MOTION_VERIFY_SAMPLES      20
// Threshold de movimento valido (raw counts a +-2g, 1g ~ 16384, 100 mg ~ 1638):
//   SUM: soma X+Y+Z, captura movimentos diffusos
//   AXIS: maximo P2P em qualquer eixo isolado, captura toques numa direccao
// Considera-se movimento real se SUM > SUM_THRESHOLD OU MAX_AXIS > AXIS_THRESHOLD.
//
// Ambiente observado nos testes: SUM 1900-2300, max axis 1088 (Z, dominado
//   por drift gravitacional).
// Sacudidelas reais: SUM 67000-107000, max axis 21000-46000.
//
// SUM=2400 fica acima do ambiente (2300) sem grande margem.
// AXIS=1500 fica bem acima do max axis ambiente (1088), captura um movimento
//   de ~90 mg num so eixo. Toque ou inclinacao subtil passam.
// Thresholds SUBIDOS para dar mais margem face ao ruido ambiente.
// Ambiente observado: SUM 1900-2300, max axis 1088. Sacudidelas reais:
// SUM 67000-107000, max axis 21000-46000. Valores anteriores (2400/1500)
// ficavam colados ao ruido (2300/1088). Com 6000/3000 ficamos ~10x abaixo
// de uma sacudidela real, sem risco de perder movimento legitimo.
// Ajustados para apanhar CAMINHADA sem deixar passar o ruido ambiente parado.
// Ambiente parado observado: SUM ~1900-2300, max axis ~1088. Caminhada e bem
// mais energetica que o ambiente parado, por isso 3000/1500 (acima do ambiente,
// com margem) apanha a caminhada e continua a rejeitar a vibracao parada.
// Afinacao fina: ler no Serial "[IMU] FIFO verify ... total=X max_axis=Y" a
// caminhar e pôr o threshold um pouco abaixo desses valores.
#define MOTION_VERIFY_P2P_THRESHOLD    3000    // acima do ambiente (~2300), apanha caminhada
#define MOTION_VERIFY_AXIS_THRESHOLD   1500    // acima do ambiente por eixo (~1088)
#define VBAT_FULL              4.2f
#define VBAT_EMPTY             3.0f
#define VBAT_LOW               3.12f
#define VBAT_SCALE             4.9f
#define VBAT_OFFSET_MV         0.0f      // calibracao empirica: medir V_bat real e ajustar
#define WDT_TIMEOUT_S          300       // 5 min, da margem para JOIN lento + backoff

// JOIN strategy: 1 tentativa de 60s. Se falhar, deep sleep 5h ate proxima
// oportunidade. Em zona sem gateway, isto evita drenar bateria com retries
// imediatos. Em zona normal, JOIN bem-sucedido completa em <30s.
// Backoffs reservados para configuracoes mais agressivas (nao usado com
// JOIN_MAX_RETRIES = 1).
static const uint32_t JOIN_BACKOFFS_S[] = { 15, 30, 60 };
#define JOIN_MAX_RETRIES       1

// Backlight
#define BL_LEDC_FREQ           10000
#define BL_LEDC_RES            8
#define BL_DUTY_OFF            0


// ============================================================
//  REGISTOS LIS3DH
// ============================================================
#define LIS3DH_I2C_ADDR  0x18
#define LIS3DH_WHO_AM_I  0x0F
#define LIS3DH_CTRL1     0x20
#define LIS3DH_CTRL2     0x21
#define LIS3DH_CTRL3     0x22
#define LIS3DH_CTRL4     0x23
#define LIS3DH_CTRL5     0x24
#define LIS3DH_REFERENCE 0x26
#define LIS3DH_INT1_CFG  0x30
#define LIS3DH_INT1_SRC  0x31
#define LIS3DH_INT1_THS  0x32
#define LIS3DH_CTRL6     0x25
#define LIS3DH_INT1_DUR  0x33
#define LIS3DH_FIFO_CTRL 0x2E
#define LIS3DH_FIFO_SRC  0x2F
#define LIS3DH_OUT_X_L   0x28


// ============================================================
//  RTC RAM
// ============================================================
RTC_DATA_ATTR bool     rtc_gpsFix     = false;
RTC_DATA_ATTR float    rtc_lat        = 0.0f;
RTC_DATA_ATTR float    rtc_lon        = 0.0f;
RTC_DATA_ATTR float    rtc_alt        = 0.0f;
RTC_DATA_ATTR uint8_t  rtc_sats       = 0;
RTC_DATA_ATTR uint32_t rtc_gpsAgeS    = 0;
RTC_DATA_ATTR uint32_t rtc_txCount    = 0;
RTC_DATA_ATTR uint32_t rtc_fcnt       = 0;
RTC_DATA_ATTR uint64_t rtc_sleepEntryUs = 0;
// rtc_lastTxTicks: timestamp do ultimo TX em TICKS do slow clock (nao us).
// A conversao ticks->us depende da calibracao do slow clock que pode variar
// entre boots, introduzindo erro proporcional ao valor de ticks acumulado.
// Guardar ticks puros e converter apenas o delta (valor pequeno) elimina
// este erro de calibracao.
RTC_DATA_ATTR uint64_t rtc_lastTxTicks = 0;
RTC_DATA_ATTR uint8_t  rtc_pendingWakeReason = 0xFF;
// Contador de heartbeats consecutivos por timer SEM movimento, para o
// heartbeat adaptativo. Reset a 0 em qualquer wake por movimento ou cold boot.
RTC_DATA_ATTR uint16_t rtc_idleHeartbeats = 0;
// rtc_lastTxOk: true se o ultimo ciclo conseguiu transmitir (sessao valida +
// LoRaWAN.send). false se falhou (JOIN falhado / sem sessao). Controla a
// agressividade do debounce: apos sucesso usa MIN_SLEEP_S (7 min); apos
// falha usa MIN_SLEEP_RETRY_S (15s) para recuperar depressa com movimento.
RTC_DATA_ATTR bool     rtc_lastTxOk = false;
// rtc_int1Stuck: true se o ULTIMO goDeepSleep detetou o INT1 preso em LOW
// (movimento continuo). Capturado no momento do sleep, quando SABEMOS que ha
// movimento. Usado no wake seguinte para garantir o TX dos 7 min em movimento
// sustentado, sem depender de re-ler o pino (que e fragil por timing).
RTC_DATA_ATTR bool     rtc_int1Stuck = false;
// rtc_gpsWarm: true se o ultimo goDeepSleep manteve o Vext/GPS ligado (hot
// start). No boot seguinte liberta-se o hold do pino Vext para voltar a
// controla-lo, sabendo que o GPS ja esta ligado e a track-ar.
RTC_DATA_ATTR bool     rtc_gpsWarm = false;
// rtc_posIsCurrent: a posicao em cache (rtc_lat/lon) corresponde ao local ONDE
// O DEVICE ESTA AGORA. So e verdade se nao houve movimento desde o ultimo fix.
// Posto a false no inicio de um ciclo por movimento (o device deslocou-se), e a
// true sempre que se obtem um fix fresco (a cache passa a ser a posicao actual).
// CRITICO: "cache recente" (< 1h) NAO implica "cache actual": um fix obtido em
// andamento, ate 7 min antes de parar, nao e o local onde o device parou. So
// este flag permite saltar o GPS num heartbeat parado em seguranca.
RTC_DATA_ATTR bool     rtc_posIsCurrent = false;
// rtc_lastTimerTxTicks: ticks do ultimo TX por TIMER (heartbeat 5h).
// SEPARADO de rtc_lastTxTicks que tambem inclui TXs por motion. Permite ao
// timer 5h funcionar como floor independente dos TXs por motion: em uso
// intenso (motion contínuo), os TXs frequentes por motion NAO atrasam o
// heartbeat. Se o utilizador esta indoor com vibracao ambiente a disparar
// motion regularmente, o timer 5h continua a disparar de 5 em 5 horas.
RTC_DATA_ATTR uint64_t rtc_lastTimerTxTicks = 0;

// Diagnostico de crash (WDT, panic). Estas variaveis sobrevivem a reset
// porque estao em RTC RAM. Permitem ao proximo TX reportar em que estado
// da FSM estava quando crashou, qual era o wake reason desse ciclo e
// quanto tempo demorou ate ao crash. Sem estas, a TTN so ve "wake_code=5"
// sem mais contexto sobre o que falhou.
//   rtc_lastFsmState: 0xFF = primeiro boot, 0xFE = sleep limpo (sem crash),
//                     0xFD = entrou em setup mas ainda nao chegou ao loop,
//                     valor da enum DEVICE_STATE_* caso contrario.
//   rtc_lastWakeCause: wake reason do ciclo onde aconteceu o crash.
//   rtc_cycleStartTicks: ticks do slow clock no inicio do ciclo, para
//                        calcular crash_duration_s no boot seguinte.
RTC_DATA_ATTR uint8_t  rtc_lastFsmState    = 0xFF;
RTC_DATA_ATTR uint8_t  rtc_lastWakeCause   = 0xFF;
RTC_DATA_ATTR uint64_t rtc_cycleStartTicks = 0;

// Globals preenchidas em setup() se o boot atual foi por reset (WDT/panic).
// Sao consumidas em prepareTxFrame para incluir no payload.
uint8_t  g_crashState    = 0xFE;   // 0xFE = sem crash
uint8_t  g_crashWake     = 0xFF;
uint8_t  g_crashDurationS = 0;     // clamped a 255s

// Contadores de resets persistentes em NVS (flash). Ao contrario da RTC
// RAM, o NVS sobrevive a cold boots e brownouts. Permite confirmar por
// telemetria quantos brownouts/WDT/power-ons aconteceram, mesmo quando o
// device reinicia antes de completar um TX (ex: brownout por vibracao).
// Todos clamped a 255 no payload.
Preferences g_prefs;
uint16_t g_cntBrownout = 0;
uint16_t g_cntWdt      = 0;
uint16_t g_cntPoweron  = 0;
uint16_t g_cntOther    = 0;   // sw-reset, panic, deepsleep, etc.
uint16_t g_cntBoot     = 0;   // total de boots

// Telemetria
RTC_DATA_ATTR int8_t   rtc_lastRssi   = 0;
RTC_DATA_ATTR int8_t   rtc_lastSnrX4  = 0;
RTC_DATA_ATTR uint16_t rtc_txFailCount = 0;    // NOVO: contador de TX falhados

// Sessao LoRaWAN persistida (NOVO: para evitar re-JOIN a cada wake)
RTC_DATA_ATTR bool     rtc_sessionValid = false;
RTC_DATA_ATTR uint32_t rtc_devAddr      = 0;
RTC_DATA_ATTR uint32_t rtc_netId        = 0;          // NetID atribuido pelo TTN
RTC_DATA_ATTR uint8_t  rtc_nwkSKey[16]  = { 0 };
RTC_DATA_ATTR uint8_t  rtc_appSKey[16]  = { 0 };
RTC_DATA_ATTR uint32_t rtc_upCounter    = 0;
RTC_DATA_ATTR uint32_t rtc_downCounter  = 0;


// Timestamp monotonico que persiste atraves de deep sleep.
// Retorna microsegundos absolutos. CUIDADO: o valor depende da calibracao
// actual do slow clock. Diferencas entre dois valores guardados em boots
// diferentes podem ter erro grande. Para calcular elapsed correctamente,
// guardar ticks puros e usar rtcDeltaTicksToS() para converter o delta.
static uint64_t rtcTimeUs() {
    return rtc_time_slowclk_to_us(rtc_time_get(), esp_clk_slowclk_cal_get());
}

// Conversao precisa de um delta de ticks para segundos.
// Usa a calibracao actual do slow clock; o delta sendo pequeno (poucos
// ticks comparado com o total acumulado), o erro de calibracao tem
// impacto desprezavel no resultado em segundos.
static uint32_t rtcDeltaTicksToS(uint64_t delta_ticks) {
    uint64_t us = rtc_time_slowclk_to_us(delta_ticks, esp_clk_slowclk_cal_get());
    return (uint32_t)(us / 1000000ULL);
}


// ============================================================
//  OBJECTOS GLOBAIS
// ============================================================
TinyGPSPlus gps;

static bool     g_loraJoined  = false;
static uint8_t  g_joinAttempt = 0;       // 0..JOIN_MAX_RETRIES (NOVO)
static bool     g_imuPresent  = true;
static uint8_t  g_wakeReason  = 3;
static bool     g_gpsFix      = false;
static uint8_t  g_gpsSats     = 0;
static float    g_lat         = 0.0f;
static float    g_lon         = 0.0f;
static float    g_alt         = 0.0f;
static float    g_vbat        = 0.0f;
static uint32_t g_bootTime    = 0;
static uint32_t g_joinTimeoutBase = 0;
static uint32_t g_sendDoneAt  = 0;

static uint32_t g_joinStartMs = 0;
static uint16_t g_joinS       = 0;
static uint16_t g_ttffS       = 0;       // ALTERADO: agora uint16_t (era uint8_t)

static bool     g_usingPersistedSession = false;  // true se booted com sessao em RTC


// ============================================================
//  WATCHDOG
// ============================================================

static void wdtBegin() {
#if ENABLE_WDT
  #if defined(ESP_IDF_VERSION_MAJOR) && (ESP_IDF_VERSION_MAJOR >= 5)
    // Arduino-ESP32 v3.x (ESP-IDF v5.x)
    esp_task_wdt_config_t wdt_cfg = {
        .timeout_ms = WDT_TIMEOUT_S * 1000U,
        .idle_core_mask = (1U << 0),
        .trigger_panic = true,
    };
    // O Arduino framework ja inicializa o TWDT no arranque. Se init devolver
    // ESP_ERR_INVALID_STATE ("already initialized"), aplicamos o nosso
    // timeout via reconfigure, evitando o erro no log.
    esp_err_t wdtErr = esp_task_wdt_init(&wdt_cfg);
    if (wdtErr == ESP_ERR_INVALID_STATE) {
        esp_task_wdt_reconfigure(&wdt_cfg);
    }
  #else
    // Arduino-ESP32 v2.x (ESP-IDF v4.x)
    esp_task_wdt_init(WDT_TIMEOUT_S, true);
  #endif
    esp_task_wdt_add(NULL);
#endif
}

static void wdtFeed() {
#if ENABLE_WDT
    esp_task_wdt_reset();
#endif
}


// ============================================================
//  CONTADORES DE RESET (NVS, persistem a cold boots/brownouts)
// ============================================================
// Le os contadores de reset do NVS. Se o boot atual NAO foi wake de
// deep sleep (ou seja, foi um reset real: brownout, WDT, power-on, etc.),
// incrementa o contador apropriado e grava. Wakes de deep sleep nao
// escrevem (poupam flash) mas lem os valores para incluir no payload.
static void updateResetCounters() {
    esp_reset_reason_t rr = esp_reset_reason();

    // Wake normal de deep sleep: so ler, nao escrever.
    if (rr == ESP_RST_DEEPSLEEP) {
        g_prefs.begin("tracker", true);   // read-only
        g_cntBrownout = g_prefs.getUShort("bo",   0);
        g_cntWdt      = g_prefs.getUShort("wdt",  0);
        g_cntPoweron  = g_prefs.getUShort("po",   0);
        g_cntOther    = g_prefs.getUShort("oth",  0);
        g_cntBoot     = g_prefs.getUShort("boot", 0);
        g_prefs.end();
        return;
    }

    // Reset real (cold boot): incrementar e gravar.
    g_prefs.begin("tracker", false);      // read-write
    g_cntBrownout = g_prefs.getUShort("bo",   0);
    g_cntWdt      = g_prefs.getUShort("wdt",  0);
    g_cntPoweron  = g_prefs.getUShort("po",   0);
    g_cntOther    = g_prefs.getUShort("oth",  0);
    g_cntBoot     = g_prefs.getUShort("boot", 0);

    g_cntBoot++;
    switch (rr) {
        case ESP_RST_BROWNOUT:
            g_cntBrownout++; g_prefs.putUShort("bo", g_cntBrownout); break;
        case ESP_RST_TASK_WDT:
        case ESP_RST_INT_WDT:
        case ESP_RST_WDT:
            g_cntWdt++;      g_prefs.putUShort("wdt", g_cntWdt); break;
        case ESP_RST_POWERON:
            g_cntPoweron++;  g_prefs.putUShort("po", g_cntPoweron); break;
        default:
            g_cntOther++;    g_prefs.putUShort("oth", g_cntOther); break;
    }
    g_prefs.putUShort("boot", g_cntBoot);
    g_prefs.end();

#if DEBUG_SERIAL
    Serial.printf("[NVS] Cold boot rr=%d | brownout=%u wdt=%u poweron=%u other=%u boot=%u\n",
                  (int)rr, g_cntBrownout, g_cntWdt, g_cntPoweron, g_cntOther, g_cntBoot);
#endif
}


// ============================================================
//  REBOOT LIMPO (gesto USB: 3 ciclos em 10s)
// ============================================================
// Simples esp_restart(). Preserva tudo o que esta em RTC RAM (sessao
// LoRaWAN, UpLinkCounter, crash diag, etc.) e em NVS (contadores de reset
// historicos). Apenas forca um arranque limpo do firmware, util quando o
// device parece preso num estado intermedio. No proximo boot,
// esp_reset_reason() = ESP_RST_SW, wake_reason = 7 (sw-reset).
static void cleanReboot() {
#if DEBUG_SERIAL
    Serial.println("");
    Serial.println("[REBOOT] Gesto USB detetado, a reiniciar para arranque limpo.");
    Serial.println("[REBOOT] Sessao LoRaWAN e contadores preservados.");
    Serial.flush();
#endif

    // Limpar SO o contador do gesto USB no NVS, para a sequencia nao
    // permanecer registada. Tudo o resto (brownout, wdt, poweron, boot,
    // sessao LoRaWAN) fica intacto.
    g_prefs.begin("tracker", false);
    g_prefs.remove("usb_seq");
    g_prefs.remove("usb_first");
    g_prefs.end();

    // Feedback visual: piscar LED 5x rapido (~1 segundo).
    pinMode(LED, OUTPUT);
    for (int i = 0; i < 5; i++) {
        digitalWrite(LED, HIGH); delay(100);
        digitalWrite(LED, LOW);  delay(100);
    }

#if DEBUG_SERIAL
    Serial.println("[REBOOT] esp_restart()");
    Serial.flush();
    delay(200);
#endif

    esp_restart();
}

// Verifica se este boot por ESP_RST_USB faz parte de uma sequencia de
// FACTORY_RESET_USB_COUNT eventos USB em FACTORY_RESET_USB_WINDOW_S segundos.
// Usa NVS para persistir o contador entre USB resets (o reset USB apaga RTC RAM
// mas preserva NVS). Se completar a sequencia, chama cleanReboot() (nao volta).
static void handleUsbResetSequence() {
    g_prefs.begin("tracker", false);
    uint8_t  seq         = g_prefs.getUChar ("usb_seq",   0);
    uint64_t first_ticks = g_prefs.getULong64("usb_first", 0);

    uint64_t now_ticks = rtc_time_get();

    // Detetar inicio de nova sequencia:
    //   - primeiro USB reset (seq=0), OU
    //   - slow clock foi reiniciado por power-on real (now < first), OU
    //   - passou mais que FACTORY_RESET_USB_WINDOW_S desde o primeiro.
    bool new_sequence = false;
    if (seq == 0) {
        new_sequence = true;
    } else if (now_ticks < first_ticks) {
        new_sequence = true;
    } else {
        uint64_t delta = now_ticks - first_ticks;
        uint32_t delta_s = rtcDeltaTicksToS(delta);
        if (delta_s > FACTORY_RESET_USB_WINDOW_S) {
            new_sequence = true;
        }
    }

    if (new_sequence) {
        seq = 1;
        first_ticks = now_ticks;
    } else {
        seq++;
    }

    g_prefs.putUChar ("usb_seq",   seq);
    g_prefs.putULong64("usb_first", first_ticks);
    g_prefs.end();

#if DEBUG_SERIAL
    Serial.printf("[USB-SEQ] USB reset #%u/%u na janela de %ds\n",
                  seq, FACTORY_RESET_USB_COUNT, FACTORY_RESET_USB_WINDOW_S);
    if (seq + 1 == FACTORY_RESET_USB_COUNT) {
        Serial.println("[USB-SEQ] Mais 1 ciclo USB dispara reboot limpo.");
    }
    Serial.flush();
#endif

    if (seq >= FACTORY_RESET_USB_COUNT) {
        cleanReboot();   // nao retorna
    }
}


// ============================================================
//  BACKLIGHT
// ============================================================

void backlightInit() {
    ledcDetach(PIN_DISP_BL);
    pinMode(PIN_DISP_BL, OUTPUT);
    digitalWrite(PIN_DISP_BL, LOW);
}

void backlightOff() {
    ledcDetach(PIN_DISP_BL);
    pinMode(PIN_DISP_BL, OUTPUT);
    digitalWrite(PIN_DISP_BL, LOW);
}


// ============================================================
//  BATERIA (com offset de calibracao)
// ============================================================

float readBatteryVoltage() {
    pinMode(PIN_ADC_CTRL, OUTPUT);
    digitalWrite(PIN_ADC_CTRL, HIGH);
    delay(5);

    analogReadResolution(12);
    uint32_t sum = 0;
    for (int i = 0; i < 8; i++) {
        sum += analogReadMilliVolts(PIN_BAT_ADC);
        delay(1);
    }
    float mv = sum / 8.0f;

    digitalWrite(PIN_ADC_CTRL, LOW);

    // Aplicar offset de calibracao (em mV, antes da multiplicacao pelo divisor)
    float vbat = ((mv + VBAT_OFFSET_MV) / 1000.0f) * VBAT_SCALE;

#if DEBUG_SERIAL
    Serial.printf("[BAT] ADC %.0f mV (offset %.0f) -> %.3f V\n",
                  mv, VBAT_OFFSET_MV, vbat);
#endif
    return vbat;
}


// ============================================================
//  LIS3DH (refactored: configuracao unica)
// ============================================================

static void lis3dh_write(uint8_t reg, uint8_t val) {
    Wire.beginTransmission(LIS3DH_I2C_ADDR);
    Wire.write(reg);
    Wire.write(val);
    Wire.endTransmission();
}

static uint8_t lis3dh_read(uint8_t reg) {
    Wire.beginTransmission(LIS3DH_I2C_ADDR);
    Wire.write(reg);
    Wire.endTransmission(false);
    Wire.requestFrom((uint8_t)LIS3DH_I2C_ADDR, (uint8_t)1);
    return Wire.available() ? Wire.read() : 0xFF;
}

/* Configuracao do LIS3DH para deteccao de movimento.
 * ODR = 50 Hz LP. FIFO em Stream mode acumula continuamente as ultimas
 * 32 amostras (= 640 ms de historico a 50 Hz). Assim, quando o INT1
 * dispara e o ESP32 acorda, o FIFO contem as amostras do toque que
 * causou o trigger, mesmo que ja tenha terminado.
 *
 * CTRL2 = 0x09: HP filter ligado ao INT1 generator (HPIS1=1) E ao
 * pipeline de dados que vai para o FIFO (FDS=1). Assim o FIFO armazena
 * dados ja filtrados pela HP, removendo o componente DC de gravidade.
 */
static void accelConfigure() {
    // Desativar FIFO antes de reconfigurar (procedimento do datasheet)
    lis3dh_write(LIS3DH_CTRL5, 0x00);
    lis3dh_write(LIS3DH_FIFO_CTRL, 0x00);  // Bypass

    lis3dh_write(LIS3DH_CTRL1, 0x4F);   // ODR=50Hz LP, XYZ enable
    lis3dh_write(LIS3DH_CTRL2, 0x09);   // HP filter no INT1 + FDS (HP no FIFO)
    lis3dh_write(LIS3DH_CTRL3, 0x40);   // I1_IA1 -> INT1 pin
    lis3dh_write(LIS3DH_CTRL4, 0x80);   // BDU=1, +-2g
    lis3dh_write(LIS3DH_CTRL6, 0x02);   // INT1 active LOW
    lis3dh_write(LIS3DH_INT1_CFG, 0x2A); // OR: ZH | YH | XH
    lis3dh_write(LIS3DH_INT1_THS, ACCEL_INT_THS_LSB);
    lis3dh_write(LIS3DH_INT1_DUR, ACCEL_INT_DUR);

    // Ativar FIFO em Stream mode (FM=10, sempre tem as ultimas 32 amostras)
    lis3dh_write(LIS3DH_FIFO_CTRL, 0x80);
    // Re-ativar CTRL5: FIFO_EN (bit 6) + LIR_INT1 (bit 3)
    lis3dh_write(LIS3DH_CTRL5, 0x48);

    lis3dh_read(LIS3DH_REFERENCE);       // reset HP filter
    delay(ACCEL_HP_SETTLE_MS);
    lis3dh_read(LIS3DH_INT1_SRC);        // clear pending
}

void accelInit() {
    Wire.begin(PIN_ACCEL_SDA, PIN_ACCEL_SCL);
    delay(10);

    uint8_t whoAmI = lis3dh_read(LIS3DH_WHO_AM_I);
    g_imuPresent = (whoAmI == 0x33);
#if DEBUG_SERIAL
    Serial.printf("[IMU] WHO_AM_I = 0x%02X (%s)\n",
                  whoAmI, g_imuPresent ? "OK" : "NAO LIGADO");
#endif
    if (!g_imuPresent) return;
    accelConfigure();
}

bool accelClearAndCheck() {
    uint8_t src = lis3dh_read(LIS3DH_INT1_SRC);
    return (src & 0x40) != 0;
}

/* Verifica em software se ha movimento real lendo o FIFO do LIS3DH.
 * O FIFO em Stream mode contem as ultimas 32 amostras a 50 Hz (= 640 ms
 * de historico). Assim, mesmo que o toque que disparou o INT1 ja tenha
 * terminado antes do ESP32 acordar, as amostras dessa motion estao no FIFO.
 *
 * Como CTRL2 FDS=1, as amostras armazenadas ja estao com HP filter
 * aplicado, removendo o componente DC de gravidade. P2P puro reflete
 * apenas a variacao dinamica de aceleracao.
 *
 * Pressupoe que I2C/Wire ja esta inicializado. */
static bool verifyMotionInSoftware() {
    if (!g_imuPresent) return true;   // sem IMU, assume movimento real

    // Quantas amostras estao no FIFO?
    uint8_t fifo_src = lis3dh_read(LIS3DH_FIFO_SRC);
    uint8_t num_samples = fifo_src & 0x1F;          // FSS bits
    if (fifo_src & 0x40) num_samples = 32;          // OVRN: FIFO cheio
    if (num_samples == 0) {
#if DEBUG_SERIAL
        Serial.println("[IMU] FIFO vazio, assumir movimento (fail-safe)");
#endif
        return true;
    }

    int16_t x_min = 32767, x_max = -32768;
    int16_t y_min = 32767, y_max = -32768;
    int16_t z_min = 32767, z_max = -32768;
    uint8_t samplesRead = 0;

    // Drenar o FIFO. Cada leitura de OUT_X_L|0x80 (auto-increment) com
    // 6 bytes retorna uma amostra (X, Y, Z em 2's complement, 16-bit
    // left-aligned). Cada read POP uma amostra do FIFO.
    for (uint8_t i = 0; i < num_samples; i++) {
        Wire.beginTransmission(LIS3DH_I2C_ADDR);
        Wire.write(LIS3DH_OUT_X_L | 0x80);
        if (Wire.endTransmission(false) != 0) break;
        if (Wire.requestFrom((uint8_t)LIS3DH_I2C_ADDR, (uint8_t)6) < 6) break;

        int16_t x = (int16_t)(Wire.read() | (Wire.read() << 8));
        int16_t y = (int16_t)(Wire.read() | (Wire.read() << 8));
        int16_t z = (int16_t)(Wire.read() | (Wire.read() << 8));

        if (x < x_min) x_min = x; if (x > x_max) x_max = x;
        if (y < y_min) y_min = y; if (y > y_max) y_max = y;
        if (z < z_min) z_min = z; if (z > z_max) z_max = z;
        samplesRead++;
    }

    if (samplesRead < 3) {
#if DEBUG_SERIAL
        Serial.printf("[IMU] FIFO apenas %d amostras, assumir movimento\n",
                      samplesRead);
#endif
        return true;
    }

    int32_t p2p_x = x_max - x_min;
    int32_t p2p_y = y_max - y_min;
    int32_t p2p_z = z_max - z_min;
    int32_t p2p_total = p2p_x + p2p_y + p2p_z;
    int32_t p2p_max_axis = p2p_x;
    if (p2p_y > p2p_max_axis) p2p_max_axis = p2p_y;
    if (p2p_z > p2p_max_axis) p2p_max_axis = p2p_z;

    bool real = (p2p_total > MOTION_VERIFY_P2P_THRESHOLD)
             || (p2p_max_axis > MOTION_VERIFY_AXIS_THRESHOLD);

#if DEBUG_SERIAL
    Serial.printf("[IMU] FIFO verify (%d samples, 640ms historico): "
                  "P2P X=%ld Y=%ld Z=%ld total=%ld max_axis=%ld "
                  "thr_sum=%d thr_axis=%d -> %s\n",
                  samplesRead, p2p_x, p2p_y, p2p_z, p2p_total, p2p_max_axis,
                  MOTION_VERIFY_P2P_THRESHOLD, MOTION_VERIFY_AXIS_THRESHOLD,
                  real ? "REAL" : "ESPURIO");
#endif

    return real;
}


// ============================================================
//  PERSISTENCIA DE SESSAO LORAWAN
//  Estrategia: OTAA no primeiro boot, ABP nos boots seguintes
//  Apos OTAA bem sucedido, as chaves derivadas sao extraidas via
//  MIB e guardadas em RTC RAM. No wake seguinte, o firmware
//  configura ABP com essas chaves e nao precisa de re-JOIN.
// ============================================================

#if SESSION_PERSISTENCE

/* Extrai as chaves de sessao apos OTAA join bem sucedido e guarda em RTC RAM.
 * Chamada apenas uma vez, logo apos a primeira TX. */
static bool saveSessionToRTC() {
    MibRequestConfirm_t mibReq;
    bool ok = true;

    mibReq.Type = MIB_DEV_ADDR;
    if (LoRaMacMibGetRequestConfirm(&mibReq) == LORAMAC_STATUS_OK) {
        rtc_devAddr = mibReq.Param.DevAddr;
    } else { ok = false; }

    mibReq.Type = MIB_NET_ID;
    if (LoRaMacMibGetRequestConfirm(&mibReq) == LORAMAC_STATUS_OK) {
        rtc_netId = mibReq.Param.NetID;
    }

    mibReq.Type = MIB_NWK_SKEY;
    if (LoRaMacMibGetRequestConfirm(&mibReq) == LORAMAC_STATUS_OK
        && mibReq.Param.NwkSKey != NULL) {
        memcpy(rtc_nwkSKey, mibReq.Param.NwkSKey, 16);
    } else {
        ok = false;
#if DEBUG_SERIAL
        Serial.println("[SESS] saveSession: MIB_NWK_SKEY get falhou ou NULL");
#endif
    }

    mibReq.Type = MIB_APP_SKEY;
    if (LoRaMacMibGetRequestConfirm(&mibReq) == LORAMAC_STATUS_OK
        && mibReq.Param.AppSKey != NULL) {
        memcpy(rtc_appSKey, mibReq.Param.AppSKey, 16);
    } else {
        ok = false;
#if DEBUG_SERIAL
        Serial.println("[SESS] saveSession: MIB_APP_SKEY get falhou ou NULL");
#endif
    }

    mibReq.Type = MIB_UPLINK_COUNTER;
    if (LoRaMacMibGetRequestConfirm(&mibReq) == LORAMAC_STATUS_OK) {
        rtc_upCounter = mibReq.Param.UpLinkCounter;
    }

    mibReq.Type = MIB_DOWNLINK_COUNTER;
    if (LoRaMacMibGetRequestConfirm(&mibReq) == LORAMAC_STATUS_OK) {
        rtc_downCounter = mibReq.Param.DownLinkCounter;
    }

    rtc_sessionValid = ok;

#if DEBUG_SERIAL
    if (ok) {
        // Fingerprint das chaves (primeiros e ultimos 2 bytes) para verificar
        // consistencia entre boots sem expor as chaves completas no log.
        Serial.printf("[SESS] Guardada: DevAddr=%08lX NetID=%06lX up=%lu down=%lu "
                      "nwkSKey=%02X%02X..%02X%02X appSKey=%02X%02X..%02X%02X\n",
                      (unsigned long)rtc_devAddr,
                      (unsigned long)rtc_netId,
                      (unsigned long)rtc_upCounter,
                      (unsigned long)rtc_downCounter,
                      rtc_nwkSKey[0], rtc_nwkSKey[1], rtc_nwkSKey[14], rtc_nwkSKey[15],
                      rtc_appSKey[0], rtc_appSKey[1], rtc_appSKey[14], rtc_appSKey[15]);
    } else {
        Serial.println("[SESS] Falha ao extrair chaves via MIB");
    }
#endif
    return ok;
}

/* Restaura sessao apos LoRaWAN.init().
 *
 * Esta versao faz MIB Set explicito para TODOS os parametros da sessao:
 * DevAddr, NetID, NwkSKey, AppSKey, counters, joined flag. Os globais
 * sao apenas a fonte inicial; a biblioteca usa o estado interno definido
 * via MIB para construir frames e calcular MIC.
 *
 * Importante para evitar MIC mismatch no servidor TTN. */
static bool restoreSessionFromRTC() {
    if (!rtc_sessionValid) {
#if DEBUG_SERIAL
        Serial.println("[SESS] restoreSession: rtc_sessionValid=false");
#endif
        return false;
    }

    MibRequestConfirm_t mibReq;
    LoRaMacStatus_t st;
    bool ok = true;

    mibReq.Type = MIB_NET_ID;
    mibReq.Param.NetID = rtc_netId;
    st = LoRaMacMibSetRequestConfirm(&mibReq);
    if (st != LORAMAC_STATUS_OK) {
        ok = false;
#if DEBUG_SERIAL
        Serial.printf("[SESS] FALHA MIB_NET_ID (%d)\n", st);
#endif
    }

    mibReq.Type = MIB_DEV_ADDR;
    mibReq.Param.DevAddr = rtc_devAddr;
    st = LoRaMacMibSetRequestConfirm(&mibReq);
    if (st != LORAMAC_STATUS_OK) {
        ok = false;
#if DEBUG_SERIAL
        Serial.printf("[SESS] FALHA MIB_DEV_ADDR (%d)\n", st);
#endif
    }

    mibReq.Type = MIB_NWK_SKEY;
    mibReq.Param.NwkSKey = rtc_nwkSKey;
    st = LoRaMacMibSetRequestConfirm(&mibReq);
    if (st != LORAMAC_STATUS_OK) {
        ok = false;
#if DEBUG_SERIAL
        Serial.printf("[SESS] FALHA MIB_NWK_SKEY (%d)\n", st);
#endif
    }

    mibReq.Type = MIB_APP_SKEY;
    mibReq.Param.AppSKey = rtc_appSKey;
    st = LoRaMacMibSetRequestConfirm(&mibReq);
    if (st != LORAMAC_STATUS_OK) {
        ok = false;
#if DEBUG_SERIAL
        Serial.printf("[SESS] FALHA MIB_APP_SKEY (%d)\n", st);
#endif
    }

    mibReq.Type = MIB_UPLINK_COUNTER;
    mibReq.Param.UpLinkCounter = rtc_upCounter;
    LoRaMacMibSetRequestConfirm(&mibReq);

    mibReq.Type = MIB_DOWNLINK_COUNTER;
    mibReq.Param.DownLinkCounter = rtc_downCounter;
    LoRaMacMibSetRequestConfirm(&mibReq);

    mibReq.Type = MIB_NETWORK_JOINED;
    mibReq.Param.IsNetworkJoined = true;
    LoRaMacMibSetRequestConfirm(&mibReq);

    IsLoRaMacNetworkJoined = true;

#if DEBUG_SERIAL
    Serial.printf("[SESS] Restaurada: DevAddr=%08lX NetID=%06lX up=%lu down=%lu "
                  "nwkSKey=%02X%02X..%02X%02X appSKey=%02X%02X..%02X%02X (ok=%d)\n",
                  (unsigned long)rtc_devAddr,
                  (unsigned long)rtc_netId,
                  (unsigned long)rtc_upCounter,
                  (unsigned long)rtc_downCounter,
                  rtc_nwkSKey[0], rtc_nwkSKey[1], rtc_nwkSKey[14], rtc_nwkSKey[15],
                  rtc_appSKey[0], rtc_appSKey[1], rtc_appSKey[14], rtc_appSKey[15],
                  (int)ok);
#endif
    return ok;
}

/* Apos cada TX, guardar o contador atualizado em RTC para o proximo wake. */
static void updateCountersToRTC() {
    MibRequestConfirm_t mibReq;
    mibReq.Type = MIB_UPLINK_COUNTER;
    if (LoRaMacMibGetRequestConfirm(&mibReq) == LORAMAC_STATUS_OK)
        rtc_upCounter = mibReq.Param.UpLinkCounter;
    mibReq.Type = MIB_DOWNLINK_COUNTER;
    if (LoRaMacMibGetRequestConfirm(&mibReq) == LORAMAC_STATUS_OK)
        rtc_downCounter = mibReq.Param.DownLinkCounter;
}

static void invalidateSession() {
    rtc_sessionValid = false;
    rtc_devAddr = 0;
    rtc_netId = 0;
    memset(rtc_nwkSKey, 0, 16);
    memset(rtc_appSKey, 0, 16);
    rtc_upCounter = 0;
    rtc_downCounter = 0;
}

#else  // !SESSION_PERSISTENCE

static bool saveSessionToRTC() { return false; }
static bool restoreSessionFromRTC() { return false; }
static void updateCountersToRTC() {}
static void invalidateSession() {}

#endif


// ============================================================
//  GPS / GNSS UC6580
// ============================================================

// ------------------------------------------------------------
//  GSV (satelites em vista + SNR) via TinyGPSCustom
// ------------------------------------------------------------
// O TinyGPS++ nao parseia $GxGSV nativamente. Registamos campos custom
// para o SNR (C/N0) de cada slot de satelite (termos 7,11,15,19) e para o
// numero de satelites em vista (termo 3), nas constelacoes que o UC6580
// emite (GPS, GLONASS, Galileo, BeiDou). Permite decidir o early-abort com
// base em SINAL real em vez de so "o modulo comunica".
static const char* GSV_TALKERS[4]   = { "GPGSV", "GLGSV", "GAGSV", "GBGSV" };
static const int   GSV_SNR_TERMS[4] = { 7, 11, 15, 19 };
TinyGPSCustom gsvSnr[4][4];
TinyGPSCustom gsvInView[4];
static bool gsvCustomsInit = false;

static void gpsInitGsvCustoms() {
    if (gsvCustomsInit) return;
    for (int t = 0; t < 4; t++) {
        gsvInView[t].begin(gps, GSV_TALKERS[t], 3);
        for (int s = 0; s < 4; s++)
            gsvSnr[t][s].begin(gps, GSV_TALKERS[t], GSV_SNR_TERMS[s]);
    }
    gsvCustomsInit = true;
}

// Conta satelites com SNR >= GPS_SNR_MIN_DBHZ no estado GSV mais recente.
// Devolve a contagem; preenche maxSnr (maior SNR visto), inView (soma dos
// satelites em vista reportados) e gsvSeen (se houve sequer parsing de GSV,
// para fallback seguro caso a lib/recetor nao forneca GSV).
static uint8_t gpsCountSatsWithSignal(uint8_t* maxSnr, uint8_t* inView, bool* gsvSeen) {
    uint8_t count = 0, mx = 0, iv = 0;
    bool seen = false;
    for (int t = 0; t < 4; t++) {
        if (gsvInView[t].isValid()) {
            seen = true;
            const char* nv = gsvInView[t].value();
            if (nv && nv[0]) iv += (uint8_t)atoi(nv);
        }
        for (int s = 0; s < 4; s++) {
            if (gsvSnr[t][s].isValid()) {
                seen = true;
                const char* v = gsvSnr[t][s].value();
                if (v && v[0]) {
                    int snr = atoi(v);
                    if (snr > mx) mx = (uint8_t)snr;
                    if (snr >= GPS_SNR_MIN_DBHZ) count++;
                }
            }
        }
    }
    if (maxSnr)  *maxSnr  = mx;
    if (inView)  *inView  = iv;
    if (gsvSeen) *gsvSeen = seen;
    return count;
}

bool acquireGPS(uint32_t timeout_s) {
    pinMode(PIN_VEXT, OUTPUT);
    digitalWrite(PIN_VEXT, HIGH);
    delay(500);

    Serial1.begin(115200, SERIAL_8N1, PIN_GPS_RX, PIN_GPS_TX);

    // Flush reduzido: 500 ms em vez de 3 s. A validacao por GPS_MIN_SATS
    // ja filtra posicoes stale do flash interno do UC6580.
    uint32_t flushUntil = millis() + GPS_FLUSH_MS;
    while (millis() < flushUntil) {
        while (Serial1.available()) Serial1.read();
        delay(10);
    }

#if DEBUG_SERIAL
    Serial.printf("[GPS] A aguardar fix (timeout %lus, flush %dms)...\n",
                  (unsigned long)timeout_s, GPS_FLUSH_MS);
#endif

    gpsInitGsvCustoms();   // registar campos GSV (SNR + sats em vista)

    uint32_t t0         = millis();
    uint32_t timeout_ms = timeout_s * 1000UL;
    uint32_t early_check_ms = (uint32_t)GPS_TIMEOUT_EARLY_S * 1000UL;
    bool early_decision_made = false;

    while (millis() - t0 < timeout_ms) {
        wdtFeed();

        while (Serial1.available()) {
            gps.encode(Serial1.read());
        }

        // Decisao adaptativa ao checkpoint (GPS_TIMEOUT_EARLY_S):
        //   1. Modulo nem comunica (chars < MIN_CHARS_ALIVE): morto/sem
        //      antena, abortar SEMPRE (qualquer wake).
        //   2. Comunica MAS sem satelites com sinal (SNR): provavel indoor.
        //      Aborta para poupar bateria, EXCETO em wake por MOVIMENTO, onde a
        //      bicicleta esta em uso (provavelmente exterior) e queremos dar o
        //      tempo todo (GPS_TIMEOUT_S) para apanhar o fix do percurso. Ver
        //      GPS_EARLY_ABORT_ON_MOTION.
        //   3. Ha sinal (ou GSV indisponivel, fallback seguro): prolongar.
        // gps.satellites.value() (GGA) e satelites USADOS no fix, sempre 0 antes
        // do fix; por isso a decisao usa o SNR em vista das tramas GSV.
        if (!early_decision_made && (millis() - t0) >= early_check_ms) {
            early_decision_made = true;
            unsigned long chars = gps.charsProcessed();
            const unsigned long MIN_CHARS_ALIVE = 500;

            uint8_t maxSnr = 0, inView = 0;
            bool gsvSeen = false;
            uint8_t satsSignal = gpsCountSatsWithSignal(&maxSnr, &inView, &gsvSeen);

            bool isMotionWake = (g_wakeReason == 1);
            bool noSignal     = (gsvSeen && satsSignal < GPS_MIN_SATS_SIGNAL);
            bool abortNoSignal = noSignal && (GPS_EARLY_ABORT_ON_MOTION || !isMotionWake);

            if (chars < MIN_CHARS_ALIVE) {
#if DEBUG_SERIAL
                Serial.printf("[GPS] Decisao precoce aos %ds: so %lu chars NMEA "
                              "(<%lu), GPS sem comunicacao. Abortar.\n",
                              GPS_TIMEOUT_EARLY_S, chars, MIN_CHARS_ALIVE);
#endif
                break;
            } else if (abortNoSignal) {
#if DEBUG_SERIAL
                Serial.printf("[GPS] Decisao precoce aos %ds: %u sats com sinal "
                              "(SNR>=%ddBHz), maxSNR=%u, em vista=%u, wake=%s. Sem "
                              "sinal util (provavel parada/indoor), abortar para "
                              "poupar bateria.\n",
                              GPS_TIMEOUT_EARLY_S, satsSignal, GPS_SNR_MIN_DBHZ,
                              maxSnr, inView,
                              (g_wakeReason == 0) ? "timer" : "outro");
#endif
                break;
            } else {
#if DEBUG_SERIAL
                if (noSignal && isMotionWake) {
                    Serial.printf("[GPS] Decisao precoce aos %ds: %u sats com sinal, "
                                  "maxSNR=%u, em vista=%u, wake=MOVIMENTO. Sinal fraco "
                                  "mas bicicleta em uso: prolongar ate %lus para tentar "
                                  "apanhar o fix do percurso.\n",
                                  GPS_TIMEOUT_EARLY_S, satsSignal, maxSnr, inView,
                                  (unsigned long)timeout_s);
                } else {
                    Serial.printf("[GPS] Decisao precoce aos %ds: %u sats com sinal "
                                  "(SNR>=%ddBHz), maxSNR=%u, em vista=%u%s. "
                                  "Prolongar ate %lus.\n",
                                  GPS_TIMEOUT_EARLY_S, satsSignal, GPS_SNR_MIN_DBHZ,
                                  maxSnr, inView, gsvSeen ? "" : " [GSV indisponivel]",
                                  (unsigned long)timeout_s);
                }
#endif
            }
        }

        if (gps.location.isValid() && gps.location.age() < 2000UL) {
            uint8_t sats = gps.satellites.isValid()
                           ? (uint8_t)gps.satellites.value() : 0;

            if (sats < GPS_MIN_SATS) {
#if DEBUG_SERIAL
                static uint32_t lastSkipPrint = 0;
                uint32_t elapsed = (millis() - t0) / 1000UL;
                if (elapsed != lastSkipPrint && elapsed % 5 == 0) {
                    lastSkipPrint = elapsed;
                    Serial.printf("[GPS] Posicao ignorada, sats=%d (min=%d)\n",
                                  sats, GPS_MIN_SATS);
                }
#endif
                delay(5);
                continue;
            }

            g_lat     = (float)gps.location.lat();
            g_lon     = (float)gps.location.lng();
            g_alt     = gps.altitude.isValid()
                        ? (float)gps.altitude.meters() : 0.0f;
            g_gpsSats = sats;
            g_gpsFix  = true;

            rtc_lat     = g_lat;
            rtc_lon     = g_lon;
            rtc_alt     = g_alt;
            rtc_sats    = g_gpsSats;
            rtc_gpsAgeS = 0;
            rtc_gpsFix  = true;

            uint32_t ttff_ms = millis() - t0;
            uint32_t ttff_s  = (ttff_ms + 500) / 1000UL;
            g_ttffS = (ttff_s > 65535UL) ? 65535 : (uint16_t)ttff_s;

            Serial1.end();
#if DEBUG_SERIAL
            Serial.printf("[GPS] Fix OK: %.6f, %.6f alt=%.1fm sats=%d TTFF=%us\n",
                          g_lat, g_lon, g_alt, g_gpsSats, g_ttffS);
#endif
            return true;
        }

#if DEBUG_SERIAL
        {
            static uint32_t lastPrint = 0;
            uint32_t elapsed = (millis() - t0) / 1000UL;
            if (elapsed >= 5 && elapsed != lastPrint && elapsed % 5 == 0) {
                lastPrint = elapsed;
                Serial.printf("[GPS] %lus, chars=%lu\n",
                              elapsed, (unsigned long)gps.charsProcessed());
            }
        }
#endif
        delay(5);
    }

    Serial1.end();
#if DEBUG_SERIAL
    Serial.println("[GPS] Timeout, sem fix");
#endif
    return false;
}


// ============================================================
//  PAYLOAD
//
//  Com GPS (34 bytes, header 0xA1):
//    [0]    header = 0xA1
//    [1]    wakeReason
//    [2..3] battery_mV
//    [4..7] lat * 1e6
//    [8..11] lon * 1e6
//    [12..13] altitude
//    [14]   satellites
//    [15..16] TTFF (uint16, s)
//    [17..18] JOIN (uint16, s)
//    [19]   RSSI dnlk (int8)
//    [20]   SNR x4 (int8)
//    [21..22] TX count
//    [23..24] uptime TX (uint16, s)
//    [25]   crash_state (0xFE=sem crash)
//    [26]   crash_wake (wake reason do ciclo crashed)
//    [27]   crash_duration_s (ate 255)
//    [28]   reset_cnt brownout (clamp 255)
//    [29]   reset_cnt wdt (clamp 255)
//    [30]   reset_cnt poweron (clamp 255)
//    [31]   boot_cnt LSB (mod 256)
//    [32]   idle_heartbeats (heartbeats parados, clamp 255)
//    [33]   hb_interval (intervalo heartbeat em unidades de 10 min)
//
//  Alive (23 bytes, header 0xA0):
//    [0]    header = 0xA0
//    [1]    wakeReason
//    [2..3] battery_mV
//    [4..5] JOIN (uint16, s)
//    [6]    RSSI
//    [7]    SNR x4
//    [8..9] TX count
//    [10..11] uptime TX
//    [12]   satellites
//    [13]   TX fail count (lsb byte)
//    [14]   crash_state (0xFE=sem crash)
//    [15]   crash_wake (wake reason do ciclo crashed)
//    [16]   crash_duration_s (ate 255)
//    [17]   reset_cnt brownout (clamp 255)
//    [18]   reset_cnt wdt (clamp 255)
//    [19]   reset_cnt poweron (clamp 255)
//    [20]   boot_cnt LSB (mod 256)
//    [21]   idle_heartbeats (heartbeats parados, clamp 255)
//    [22]   hb_interval (intervalo heartbeat em unidades de 10 min)
// ============================================================
static inline uint8_t clamp255(uint16_t v) { return (v > 255) ? 255 : (uint8_t)v; }

static void prepareTxFrame(uint8_t port) {
    bool  hasFix = g_gpsFix || rtc_gpsFix;
    float lat    = g_gpsFix ? g_lat : rtc_lat;
    float lon    = g_gpsFix ? g_lon : rtc_lon;
    float alt    = g_gpsFix ? g_alt : rtc_alt;

    uint16_t bat_mv    = (uint16_t)(g_vbat * 1000.0f);
    uint16_t txCountTr = (rtc_txCount > 65535UL) ? 65535 : (uint16_t)rtc_txCount;
    uint32_t uptimeS   = (millis() - g_bootTime) / 1000UL;
    uint16_t uptimeTr  = (uptimeS > 65535UL) ? 65535 : (uint16_t)uptimeS;
    // Heartbeat adaptativo: contador de heartbeats parados e intervalo atual
    // (em unidades de 10 min, p.ex. 30=5h, 72=12h, 144=24h).
    uint8_t  idleHb    = clamp255(rtc_idleHeartbeats);
    uint8_t  hbInt10   = (uint8_t)(adaptiveHeartbeatS() / 600UL);

    if (hasFix) {
        int32_t ilat = (int32_t)(lat * 1000000.0f);
        int32_t ilon = (int32_t)(lon * 1000000.0f);
        int16_t ialt = (int16_t)alt;

        appDataSize = 34;
        appData[0]  = 0xA1;
        appData[1]  = g_wakeReason;
        appData[2]  = (uint8_t)(bat_mv >> 8);
        appData[3]  = (uint8_t)(bat_mv);
        appData[4]  = (uint8_t)(ilat >> 24);
        appData[5]  = (uint8_t)(ilat >> 16);
        appData[6]  = (uint8_t)(ilat >>  8);
        appData[7]  = (uint8_t)(ilat);
        appData[8]  = (uint8_t)(ilon >> 24);
        appData[9]  = (uint8_t)(ilon >> 16);
        appData[10] = (uint8_t)(ilon >>  8);
        appData[11] = (uint8_t)(ilon);
        appData[12] = (uint8_t)(ialt >> 8);
        appData[13] = (uint8_t)(ialt);
        appData[14] = g_gpsSats;
        appData[15] = (uint8_t)(g_ttffS >> 8);
        appData[16] = (uint8_t)(g_ttffS);
        appData[17] = (uint8_t)(g_joinS >> 8);
        appData[18] = (uint8_t)(g_joinS);
        appData[19] = (uint8_t)rtc_lastRssi;
        appData[20] = (uint8_t)rtc_lastSnrX4;
        appData[21] = (uint8_t)(txCountTr >> 8);
        appData[22] = (uint8_t)(txCountTr);
        appData[23] = (uint8_t)(uptimeTr >> 8);
        appData[24] = (uint8_t)(uptimeTr);
        // Diagnostico de crash do ciclo anterior (3 bytes)
        appData[25] = g_crashState;       // 0xFE = sem crash
        appData[26] = g_crashWake;        // wake reason do ciclo crashed
        appData[27] = g_crashDurationS;   // duracao ate crash, clamped a 255s
        // Contadores de reset persistentes (NVS, 4 bytes)
        appData[28] = clamp255(g_cntBrownout);
        appData[29] = clamp255(g_cntWdt);
        appData[30] = clamp255(g_cntPoweron);
        appData[31] = (uint8_t)(g_cntBoot & 0xFF);
        // Heartbeat adaptativo (2 bytes)
        appData[32] = idleHb;
        appData[33] = hbInt10;

#if DEBUG_SERIAL
        Serial.printf("[TX] GPS: %.6f,%.6f alt=%dm sats=%d ttff=%us join=%us "
                      "rssi=%d snr=%.2f tx=%u up=%us bat=%umV\n",
                      lat, lon, ialt, g_gpsSats, g_ttffS, g_joinS,
                      rtc_lastRssi, (float)rtc_lastSnrX4 / 4.0f,
                      txCountTr, uptimeTr, bat_mv);
#endif
    } else {
        uint8_t failLsb = (uint8_t)(rtc_txFailCount & 0xFF);

        appDataSize = 23;
        appData[0]  = 0xA0;
        appData[1]  = g_wakeReason;
        appData[2]  = (uint8_t)(bat_mv >> 8);
        appData[3]  = (uint8_t)(bat_mv);
        appData[4]  = (uint8_t)(g_joinS >> 8);
        appData[5]  = (uint8_t)(g_joinS);
        appData[6]  = (uint8_t)rtc_lastRssi;
        appData[7]  = (uint8_t)rtc_lastSnrX4;
        appData[8]  = (uint8_t)(txCountTr >> 8);
        appData[9]  = (uint8_t)(txCountTr);
        appData[10] = (uint8_t)(uptimeTr >> 8);
        appData[11] = (uint8_t)(uptimeTr);
        appData[12] = rtc_sats;
        appData[13] = failLsb;
        // Diagnostico de crash do ciclo anterior (3 bytes)
        appData[14] = g_crashState;       // 0xFE = sem crash
        appData[15] = g_crashWake;        // wake reason do ciclo crashed
        appData[16] = g_crashDurationS;   // duracao ate crash, clamped a 255s
        // Contadores de reset persistentes (NVS, 4 bytes)
        appData[17] = clamp255(g_cntBrownout);
        appData[18] = clamp255(g_cntWdt);
        appData[19] = clamp255(g_cntPoweron);
        appData[20] = (uint8_t)(g_cntBoot & 0xFF);
        // Heartbeat adaptativo (2 bytes)
        appData[21] = idleHb;
        appData[22] = hbInt10;

#if DEBUG_SERIAL
        Serial.printf("[TX] ALIVE: join=%us rssi=%d snr=%.2f tx=%u up=%us "
                      "fail=%u bat=%umV\n",
                      g_joinS, rtc_lastRssi, (float)rtc_lastSnrX4 / 4.0f,
                      txCountTr, uptimeTr, rtc_txFailCount, bat_mv);
#endif
    }
}


// ============================================================
//  DEEP SLEEP
// ============================================================

// Duracao atual do heartbeat, em funcao de quantos heartbeats consecutivos
// sem movimento ja houve (rtc_idleHeartbeats). Le sempre o contador atual,
// por isso e consistente entre o agendamento do sleep e as verificacoes no
// wake seguinte.
static uint32_t adaptiveHeartbeatS() {
    if (rtc_idleHeartbeats >= HEARTBEAT_IDLE_TIER2) return HEARTBEAT_TIER2_S;
    if (rtc_idleHeartbeats >= HEARTBEAT_IDLE_TIER1) return HEARTBEAT_TIER1_S;
    return SLEEP_DURATION_S;
}

static uint32_t adjustedSleepS() {
    uint32_t hb = adaptiveHeartbeatS();
    uint32_t activeS = (millis() - g_bootTime) / 1000UL;
    if (activeS >= hb) {
#if DEBUG_SERIAL
        Serial.printf("[PWR] AVISO: tempo ativo %lus excedeu heartbeat=%lus. "
                      "A dormir 60s.\n", (unsigned long)activeS, (unsigned long)hb);
#endif
        return 60;
    }
    return hb - activeS;
}

// armImu: se false, o IMU NAO e armado como wakeup source. So o timer
// e que vai acordar o device. Util durante motion debounce, quando o
// movimento e continuo: evitamos dezenas de wakes desnecessarios durante
// o window de 7 min. Em vez disso, dormimos 60s, acordamos por timer,
// verificamos se o debounce ja expirou, e ou fazemos TX ou voltamos a
// dormir mais 60s. Reduz ~80 wakes para ~7 numa janela tipica de 7 min.
void goDeepSleep(uint32_t seconds, bool armImu = true) {
    // Marca este sleep como "limpo": se o boot seguinte vir rtc_lastFsmState
    // = 0xFE, sabe que nao houve crash. Qualquer outro valor (0xFD = ficou
    // em setup, ou 0..N = ficou num estado da FSM) significa que crashou.
    rtc_lastFsmState = 0xFE;

    backlightOff();

    // NOTA: a decisao de cortar ou manter o Vext (GPS) e adiada para depois de
    // calcular actualSleepS e o estado de movimento (ver "GPS quente" abaixo).
    // Em sleeps curtos durante movimento mantemos o Vext ligado; caso contrario
    // cortamos. Nao mexer aqui no nivel evita um blip de energia no GPS.
    pinMode(PIN_VEXT, OUTPUT);

    Radio.Sleep();
    SPI.end();

    if (g_imuPresent) {
        pinMode(PIN_ACCEL_INT1, INPUT_PULLUP);

        Wire.begin(PIN_ACCEL_SDA, PIN_ACCEL_SCL);
        delay(10);
        accelConfigure();   // refactored: configuracao unica

        // Garantir que INT1 esta HIGH antes de adormecer
        for (int retry = 0; retry < 5; retry++) {
            if (digitalRead(PIN_ACCEL_INT1) != LOW) break;
            lis3dh_read(LIS3DH_REFERENCE);
            delay(ACCEL_HP_SETTLE_MS);
            lis3dh_read(LIS3DH_INT1_SRC);
#if DEBUG_SERIAL
            Serial.printf("[IMU] INT1 ainda LOW, retry %d\n", retry + 1);
#endif
        }
    }

    Wire.end();

    // Verifica se INT1 ficou stuck LOW. Em movimento continuo (ex: viagem
    // de bicicleta), o LIS3DH gera interrupcoes constantes e a linha INT1
    // nunca volta a HIGH. Se isso acontecer, desativamos o wakeup IMU para
    // este ciclo MAS forcamos um sleep curto (RECOVERY_SLEEP_S) para evitar
    // que o device fique 5h sem responder. A cada wake, voltamos a verificar
    // se o INT1 ja esta HIGH e retomamos o ciclo normal.
    bool int1_stuck = false;
    if (g_imuPresent) {
        pinMode(PIN_ACCEL_INT1, INPUT_PULLUP);
        delayMicroseconds(50);
        int1_stuck = (digitalRead(PIN_ACCEL_INT1) == LOW);
    }
    // Persistir o estado de stuck: INT1 preso em LOW = movimento em curso AGORA.
    // O wake seguinte usa isto como prova fiavel de movimento sustentado para
    // garantir o TX dos 7 min, sem depender de re-ler o pino (sujeito a timing).
    rtc_int1Stuck = int1_stuck;

    uint32_t actualSleepS = seconds;
    // Cap de recuperacao: SO quando queriamos o IMU armado (armImu=true) mas o
    // stuck o desligou. Nesse caso dormir o tempo todo deixaria o device cego
    // ao movimento durante horas, por isso acordamos a cada 60s para re-checar
    // se o INT1 desprendeu e re-armar. Nos naps de debounce (armImu=false) o
    // IMU ja esta desarmado de proposito e nao vamos TX ate aos 420s: aplicar o
    // cap so geraria ~6 wakes desperdicados, por isso deixamos dormir de uma vez.
    if (int1_stuck && armImu) {
        const uint32_t RECOVERY_SLEEP_S = 60;
        if (actualSleepS > RECOVERY_SLEEP_S) actualSleepS = RECOVERY_SLEEP_S;
    }

    // armImu == false: ignorar wakeup IMU (motion debounce nao quer ser
    // acordado por motion contínuo durante o window de 7 min).
    bool useImuWakeup = armImu && g_imuPresent && !int1_stuck;

    // ── GPS quente (hot start em movimento) ──────────────────────
    // Mantem o Vext/GPS ligado atraves do deep sleep SE: (a) estamos numa
    // viagem (este ciclo foi por movimento, ou o INT1 esta stuck = movimento em
    // curso), E (b) o sleep e curto (<= GPS_WARM_MAX_SLEEP_S, ou seja a janela
    // de debounce, nao o heartbeat de horas). Assim o UC6580 retem efemerides e
    // re-fixa em segundos no proximo ciclo, em vez do cold start que falha a
    // andar. Parado / heartbeat longo: corta o Vext como sempre (volta aos uA).
    bool inMotionSession = (g_wakeReason == 1) || rtc_int1Stuck;
    bool keepGpsWarm = GPS_KEEP_WARM_IN_MOTION && inMotionSession
                       && (actualSleepS <= GPS_WARM_MAX_SLEEP_S);
    rtc_gpsWarm = keepGpsWarm;
    digitalWrite(PIN_VEXT, keepGpsWarm ? HIGH : LOW);
#if DEBUG_SERIAL
    Serial.printf("[GPS] Vext no sleep: %s (motionSession=%d, sleep=%lus)\n",
                  keepGpsWarm ? "MANTIDO (hot start)" : "cortado",
                  (int)inMotionSession, (unsigned long)actualSleepS);
#endif

#if DEBUG_SERIAL
    if (int1_stuck) {
        Serial.printf("[PWR] A adormecer %lus (INT1 stuck) | proximo wake: timer\n",
                      (unsigned long)actualSleepS);
    } else if (!armImu) {
        Serial.printf("[PWR] A adormecer %lus (debounce window) | proximo wake: timer\n",
                      (unsigned long)actualSleepS);
    } else {
        Serial.printf("[PWR] A adormecer %lus | proximo wake: timer ou IMU\n",
                      (unsigned long)actualSleepS);
    }
    Serial.flush();
    delay(50);
#endif

    if (rtc_gpsFix)
        rtc_gpsAgeS += actualSleepS;

    rtc_sleepEntryUs = rtcTimeUs();

    esp_sleep_enable_timer_wakeup((uint64_t)actualSleepS * 1000000ULL);

    if (g_imuPresent) {
        uint64_t wakeup_mask = (1ULL << PIN_ACCEL_INT1);
        rtc_gpio_init(GPIO_NUM_6);
        rtc_gpio_set_direction(GPIO_NUM_6, RTC_GPIO_MODE_INPUT_ONLY);
        rtc_gpio_pullup_en(GPIO_NUM_6);
        rtc_gpio_pulldown_dis(GPIO_NUM_6);

        if (useImuWakeup) {
            esp_sleep_enable_ext1_wakeup(wakeup_mask, ESP_EXT1_WAKEUP_ANY_LOW);
        }
#if DEBUG_SERIAL
        else if (int1_stuck) {
            Serial.println("[IMU] INT1 stuck LOW, IMU wakeup desativado, sono curto para recuperacao");
            Serial.flush();
        }
#endif
    }

    // GPS quente: segurar o nivel do pino Vext atraves do deep sleep. Sem isto,
    // o GPIO perde o estado e o GPS desligava-se na mesma. Com o hold, o Vext
    // fica HIGH e o UC6580 mantem-se ligado a track-ar. Libertado no boot
    // seguinte (gpio_hold_dis no setup).
    if (keepGpsWarm) {
        // PIN_VEXT (GPIO3) e RTC-capable; usamos a API rtc_gpio para segurar o
        // pino HIGH atraves do deep sleep (gpio_hold_* nao esta exposto neste
        // core). rtc_gpio_hold_en mantem o nivel ate rtc_gpio_hold_dis no wake.
        rtc_gpio_init((gpio_num_t)PIN_VEXT);
        rtc_gpio_set_direction((gpio_num_t)PIN_VEXT, RTC_GPIO_MODE_OUTPUT_ONLY);
        rtc_gpio_set_level((gpio_num_t)PIN_VEXT, 1);
        rtc_gpio_hold_en((gpio_num_t)PIN_VEXT);
    }

    esp_deep_sleep_start();
}


// ============================================================
//  CALLBACK LoRaWAN, downlink recebido
// ============================================================

extern "C" void downLinkDataHandle(McpsIndication_t *mcpsIndication) {
    int16_t rssi = mcpsIndication->Rssi;
    int8_t  snrRaw = (int8_t)mcpsIndication->Snr;
    rtc_lastRssi  = (rssi < -128) ? -128 : (rssi > 0 ? 0 : (int8_t)rssi);
    rtc_lastSnrX4 = snrRaw;

#if DEBUG_SERIAL
    Serial.printf("[RX] Downlink: RSSI=%d dBm  SNR=%.2f dB  Port=%d  Bytes=%d\n",
                  mcpsIndication->Rssi,
                  (float)mcpsIndication->Snr / 4.0f,
                  mcpsIndication->Port,
                  mcpsIndication->BufferSize);
#endif
}


// ============================================================
//  SETUP
// ============================================================

void setup() {
    esp_reset_reason_t g_rrEarly = esp_reset_reason();
#if DEBUG_SERIAL
    Serial.begin(115200);
    // O ESP32-S3 usa USB CDC nativo, que demora a re-enumerar no PC apos
    // cada reset. Num cold boot (nao wake de deep sleep), esperamos ATIVAMENTE
    // que o Serial Monitor reconecte (operator bool de Serial fica true quando
    // o host abre a porta), com timeout de 4s caso nao haja Monitor aberto.
    // Assim as linhas de diagnostico [SYS]/[NVS] sao sempre capturadas quando
    // ha um Monitor ligado. Em wakes de deep sleep nao esperamos.
    if (g_rrEarly != ESP_RST_DEEPSLEEP) {
        uint32_t t0 = millis();
        while (!Serial && (millis() - t0) < 4000) delay(10);
        delay(300);   // margem apos reconexao para estabilizar o canal
    } else {
        delay(300);
    }
    Serial.printf("\n[SYS] Reset reason: %d (%s)\n", (int)g_rrEarly,
        g_rrEarly == ESP_RST_POWERON  ? "POWERON"  :
        g_rrEarly == ESP_RST_BROWNOUT ? "BROWNOUT" :
        g_rrEarly == ESP_RST_TASK_WDT ? "TASK_WDT" :
        g_rrEarly == ESP_RST_INT_WDT  ? "INT_WDT"  :
        g_rrEarly == ESP_RST_PANIC    ? "PANIC"    :
        g_rrEarly == ESP_RST_SW       ? "SW"       :
        g_rrEarly == ESP_RST_DEEPSLEEP? "DEEPSLEEP":
        (int)g_rrEarly == 11          ? "USB (cabo de debug)" : "OUTRO");
    Serial.flush();
#endif

    wdtBegin();
    wdtFeed();

    // ── Captura do estado do ciclo anterior ──────────────────────
    // CRITICO: tem de ser feito ANTES de qualquer codigo que possa
    // bloquear (Mcu.begin, leituras I2C, etc.). Se o WDT disparar
    // durante o setup actual, o boot seguinte vai precisar de saber
    // o que aconteceu neste ciclo. Marcamos rtc_lastFsmState = 0xFD
    // imediatamente para sinalizar "estamos em setup". Sem isto, um
    // WDT durante o setup ficaria invisivel ao diagnostico.
    uint8_t  prev_fsmState   = rtc_lastFsmState;
    uint8_t  prev_wakeCause  = rtc_lastWakeCause;
    uint64_t prev_cycleStart = rtc_cycleStartTicks;

    rtc_lastFsmState    = 0xFD;          // em setup, antes de Mcu.begin
    rtc_cycleStartTicks = rtc_time_get();

    // Contadores de reset persistentes (NVS). Incrementa se este boot foi
    // um reset real (brownout/WDT/power-on), nao wake de deep sleep.
    updateResetCounters();

    // Gesto de REBOOT LIMPO via cabo USB: se este reset foi causado pelo USB
    // (rr=11), contamos os eventos numa janela curta. Ao N-esimo, dispara
    // cleanReboot() que faz esp_restart() preservando sessao LoRaWAN e
    // contadores. Util quando o device parece preso num estado intermedio.
    if ((int)g_rrEarly == 11) {  // ESP_RST_USB
        handleUsbResetSequence();
    }

    // ── Persistencia OTAA pura via RTC RAM nativa ──
    // Nao tocamos em IsLoRaMacNetworkJoined nem nas chaves globais.
    // A biblioteca preserva automaticamente LoRaMacNwkSKey, LoRaMacAppSKey,
    // LoRaMacDevAddr, UpLinkCounter (RTC_DATA_ATTR) atraves de deep sleep,
    // e LoRaMacInitialization respeita IsLoRaMacNetworkJoined (so reseta
    // o estado se false). Continuamos em modo OTAA (overTheAirActivation
    // = true); apenas evitamos o LoRaWAN.join() quando ja estamos joined.
#if SESSION_PERSISTENCE
    g_usingPersistedSession = IsLoRaMacNetworkJoined;
#if DEBUG_SERIAL
    if (IsLoRaMacNetworkJoined) {
        Serial.printf("[SESS] Sessao OTAA preservada em RTC RAM, "
                      "UpLinkCounter=%lu\n", (unsigned long)UpLinkCounter);
    } else {
        Serial.println("[SESS] RTC RAM limpa ou JOIN nunca feito, OTAA necessario");
    }
#endif
#else
    // Modo legacy: forcar OTAA a cada boot
    IsLoRaMacNetworkJoined = false;
    g_usingPersistedSession = false;
#endif

    Mcu.begin(HELTEC_BOARD, SLOW_CLK_TPYE);
    g_bootTime        = millis();
    g_joinTimeoutBase = g_bootTime;

    backlightInit();

    // Se o ultimo sleep manteve o GPS quente, o pino Vext ficou "held" HIGH
    // atraves do deep sleep. Libertar o hold para voltar a controla-lo. O pino
    // mantem o nivel ate ser re-escrito, por isso nao ha corte de energia ao
    // GPS (sem blip). Inofensivo se nao estava held.
    if (rtc_gpsWarm) {
        rtc_gpio_hold_dis((gpio_num_t)PIN_VEXT);
        rtc_gpio_deinit((gpio_num_t)PIN_VEXT);   // voltar a GPIO digital normal
#if DEBUG_SERIAL
        Serial.println("[GPS] Acordou com GPS quente (Vext mantido), hot start esperado");
#endif
    }

    pinMode(PIN_VEXT, OUTPUT);
    digitalWrite(PIN_VEXT, HIGH);

    g_gpsFix  = rtc_gpsFix;
    g_lat     = rtc_lat;
    g_lon     = rtc_lon;
    g_alt     = rtc_alt;
    g_gpsSats = rtc_sats;

    g_vbat = readBatteryVoltage();

    esp_sleep_wakeup_cause_t cause = esp_sleep_get_wakeup_cause();
    uint64_t gpio_status = (cause == ESP_SLEEP_WAKEUP_EXT1)
                           ? esp_sleep_get_ext1_wakeup_status() : 0;
    bool motionWake = (gpio_status & (1ULL << PIN_ACCEL_INT1)) != 0;

    if (rtc_pendingWakeReason != 0xFF) {
        g_wakeReason = rtc_pendingWakeReason;
        rtc_pendingWakeReason = 0xFF;
    } else if (motionWake) {
        g_wakeReason = 1;
    } else if (cause == ESP_SLEEP_WAKEUP_TIMER) {
        g_wakeReason = 0;
    } else {
        // Nao foi wake de deep sleep. Houve algum tipo de reset.
        // Diferenciar a causa usando esp_reset_reason() para diagnostico:
        //   0=timer, 1=movimento, 2=botao(reservado), 3=power-on,
        //   4=brownout, 5=watchdog, 6=panic, 7=sw-reset, 8=usb-reset
        esp_reset_reason_t rr = esp_reset_reason();
        switch ((int)rr) {
            case ESP_RST_POWERON:  g_wakeReason = 3; break;
            case ESP_RST_BROWNOUT: g_wakeReason = 4; break;
            case ESP_RST_TASK_WDT:
            case ESP_RST_INT_WDT:
            case ESP_RST_WDT:      g_wakeReason = 5; break;
            case ESP_RST_PANIC:    g_wakeReason = 6; break;
            case ESP_RST_SW:       g_wakeReason = 7; break;
            case 11:               g_wakeReason = 8; break;  // ESP_RST_USB: reset pelo cabo de debug
            default:               g_wakeReason = 3; break;
        }
#if DEBUG_SERIAL
        Serial.printf("[PWR] Reset inesperado: esp_reset_reason=%d, wake_reason=%d\n",
                      (int)rr, (int)g_wakeReason);
#endif
    }

#if DEBUG_SERIAL
    // Log explicito do wake reason actual, ANTES de qualquer filtragem
    // (motion debounce, false positive verify). Sem isto, na frame de
    // sleeps curtos do debounce window perdiamos a info de "que tipo de
    // wake foi este".
    const char* wakeStrEarly = (g_wakeReason == 0) ? "TIMER"
                              : (g_wakeReason == 1) ? "MOTION (IMU)"
                              : (g_wakeReason == 3) ? "POWER-ON / SW-RESET"
                              : (g_wakeReason == 4) ? "BROWNOUT"
                              : (g_wakeReason == 5) ? "WATCHDOG"
                              : (g_wakeReason == 6) ? "PANIC"
                              : (g_wakeReason == 7) ? "SW-RESET"
                              : (g_wakeReason == 8) ? "USB-RESET (cabo de debug)"
                              : "DESCONHECIDO";
    Serial.printf("[PWR] Wake actual: %s (code=%d)\n", wakeStrEarly, g_wakeReason);
#endif

    // Persistir o wake reason do ciclo ACTUAL (a marca rtc_lastFsmState
    // ja foi feita no topo do setup, antes de Mcu.begin).
    rtc_lastWakeCause = g_wakeReason;

    // ── Diagnostico de crash ─────────────────────────────────────
    // Usamos prev_fsmState capturado no topo do setup, antes de qualquer
    // coisa que possa bloquear. Tres cenarios:
    //   prev_fsmState == 0xFE: ciclo anterior fez goDeepSleep limpo, sem
    //                          crash. Reporta 0xFE (clean_sleep).
    //   prev_fsmState == 0xFF: cold boot (RTC RAM limpa por flash ou
    //                          power-on). Reporta 0xFF (first_boot).
    //   outro valor (0xFD, 0..N): o ciclo anterior crashou nesse estado.
    //                             Reporta o valor para diagnostico.
    if (prev_fsmState == 0xFE || prev_fsmState == 0xFF) {
        // No crash
        g_crashState     = prev_fsmState;
        g_crashWake      = 0xFF;
        g_crashDurationS = 0;
    } else {
        // Crash no ciclo anterior
        g_crashState = prev_fsmState;
        g_crashWake  = prev_wakeCause;
        if (prev_cycleStart > 0) {
            uint64_t now_ticks = rtc_time_get();
            uint64_t delta = (now_ticks > prev_cycleStart)
                              ? (now_ticks - prev_cycleStart) : 0;
            uint32_t dur_s = rtcDeltaTicksToS(delta);
            g_crashDurationS = (dur_s > 255UL) ? 255 : (uint8_t)dur_s;
        } else {
            g_crashDurationS = 0;
        }
#if DEBUG_SERIAL
        Serial.printf("[CRASH] Detetado: prevState=0x%02X prevWake=%d duracao=%us\n",
                      g_crashState, g_crashWake, g_crashDurationS);
#endif
    }

    // ── Verificacao de movimento em software ─────────────────────
    // Se o wake foi por IMU, amostra o acelerometro durante 500 ms para
    // confirmar movimento real. Se for falso positivo, volta a dormir
    // sem fazer ciclo TX (poupa muita energia em ambientes ruidosos).
    if (motionWake) {
        Wire.begin(PIN_ACCEL_SDA, PIN_ACCEL_SCL);
        delay(5);
        // Confirma que o IMU esta presente
        uint8_t whoAmI = lis3dh_read(LIS3DH_WHO_AM_I);
        g_imuPresent = (whoAmI == 0x33);

        if (g_imuPresent && !verifyMotionInSoftware()) {
#if DEBUG_SERIAL
            Serial.println("[PWR] Wake espurio do IMU (sem movimento real), voltar a dormir");
            Serial.flush();
#endif
            // Limpa interrupt pendente e volta a dormir
            lis3dh_read(LIS3DH_INT1_SRC);
            // Sleep pela duracao normal (5h), com IMU re-armado para apanhar
            // movimento real subsequente. Nao incrementa rtc_txFailCount.
            uint32_t remainingS = adjustedSleepS();
            goDeepSleep(remainingS);
            // Nunca retorna
        }

        // Movimento REAL confirmado: a posicao em cache deixa de ser garantida
        // como a actual (o device pode ter-se deslocado), MESMO que este ciclo
        // acabe em debounce sem TX. So um fix novo a volta a marcar como actual.
        // Sem isto, um toque/movimento breve dentro da janela de debounce nao
        // limparia o flag e um heartbeat seguinte reutilizaria posicao velha.
        rtc_posIsCurrent = false;
    }

    // Motion debounce: se o ULTIMO TX foi ha menos de MIN_SLEEP_S, qualquer
    // wake (seja por motion ou por timer curto durante o debounce) e
    // ignorado e voltamos a dormir SEM armar o IMU. Sleep curto (60s ou
    // ate fim do debounce window, o que for menor) permite ao timer apanhar
    // o fim do window sem desperdicar wakes em motion contínuo.
    //
    // Sem este tratamento, em motion contínuo (ex: viagem de bicicleta) o
    // device acorda dezenas de vezes por minuto, consumindo bateria sem
    // necessidade. Com o IMU desarmado durante o debounce, o numero de
    // wakes cai de ~80 para ~7 por janela de 7 min.
    //
    // IMPLEMENTACAO: comparamos TICKS do slow clock, nao microsegundos.
    // Guardamos os ticks no momento do TX (rtc_lastTxTicks) e calculamos
    // o delta em ticks ao fazer a verificacao, convertendo apenas o delta
    // para segundos. Isto elimina o erro de calibracao do slow clock.
    if (rtc_lastTxTicks > 0) {
        uint64_t now_ticks = rtc_time_get();
        uint64_t delta_ticks = now_ticks - rtc_lastTxTicks;
        uint32_t elapsedS = rtcDeltaTicksToS(delta_ticks);

        // ── Heartbeat 5h PRIORITARIO ─────────────────────────────
        // Verifica se passaram >= SLEEP_DURATION_S - tolerancia desde o ultimo
        // TX POR TIMER. Se sim, forca um TX por timer (heartbeat) independente
        // do debounce e dos TXs por motion intermedios. Isto garante que o
        // tracker reporta pelo menos a cada 5h mesmo com vibracao ambiente a
        // disparar motion regularmente (caso tipico indoor).
        // Heartbeat 5h: se ja passaram >= SLEEP_DURATION_S - tolerancia
        // desde o ULTIMO TX (qualquer, motion ou timer), faz TX por timer.
        // Em uso com motion regular, motion mantem o contador actualizado
        // (atraves de rtc_lastTxTicks); o timer 5h so dispara em periodos
        // sem motion superiores a 5h.
        const uint32_t HEARTBEAT_TOLERANCE_S = 300;
        const uint32_t heartbeatTargetS = adaptiveHeartbeatS();
        bool heartbeatOverdue = (elapsedS + HEARTBEAT_TOLERANCE_S >= heartbeatTargetS);
#if DEBUG_SERIAL
        if (heartbeatOverdue) {
            Serial.printf("[PWR] Heartbeat overdue (elapsed=%lus desde ultimo TX, "
                          "target=%lus, idle=%u). TX por timer.\n",
                          (unsigned long)elapsedS, (unsigned long)heartbeatTargetS,
                          rtc_idleHeartbeats);
        }
#endif

        if (heartbeatOverdue) {
            // Saltar debounce e re-arm IMU, prosseguir para ciclo TX.
            // wake_reason fica = 0 (timer) ou 1 (motion) consoante o que
            // acordou o device; ambos resultam em TX, este apenas garante
            // que o TX nao e bloqueado pelo debounce/re-arm.
            if (!motionWake) g_wakeReason = 0;
        } else {

        // Threshold de debounce depende do resultado do ultimo ciclo:
        //   - sucesso (rtc_lastTxOk): MIN_SLEEP_S (7 min), evita reportar
        //     de mais em uso normal.
        //   - falha (JOIN falhado/sem sessao): MIN_SLEEP_RETRY_S (15s),
        //     recupera depressa, tentando nova ligacao ao proximo movimento.
        uint32_t debounceThreshold = rtc_lastTxOk ? MIN_SLEEP_S : MIN_SLEEP_RETRY_S;
        if (elapsedS < debounceThreshold) {
            uint32_t remainingDebounceS = debounceThreshold - elapsedS;
            // Dormir UMA VEZ pelo tempo restante do debounce, em vez de
            // loops curtos. IMU desarmado, so o timer acorda. Cap ao proprio
            // threshold como safety caso elapsedS tenha erro de calculo.
            uint32_t shortSleepS = remainingDebounceS;
            if (shortSleepS > debounceThreshold) shortSleepS = debounceThreshold;
            if (shortSleepS < 5)  shortSleepS = 5;
#if DEBUG_SERIAL
            Serial.printf("[PWR] Debounce active: %lus desde TX (< %lus, ultimo=%s), "
                          "wake=%s, dormir %lus SEM IMU\n",
                          (unsigned long)elapsedS, (unsigned long)debounceThreshold,
                          rtc_lastTxOk ? "OK" : "FALHA",
                          motionWake ? "motion" : "timer",
                          (unsigned long)shortSleepS);
            Serial.flush(); delay(50);
#endif
            // LED: 1 flash curto = debounce
            pinMode(LED, OUTPUT);
            digitalWrite(LED, HIGH); delay(30);
            digitalWrite(LED, LOW);

            // Limpa interrupt latched do LIS3DH antes de adormecer (assim
            // o INT1 volta a HIGH quando o motion ceder, mas como nao
            // armamos EXT1, nao acordamos por motion).
            if (motionWake) {
                Wire.begin(PIN_ACCEL_SDA, PIN_ACCEL_SCL);
                delay(5);
                lis3dh_read(LIS3DH_INT1_SRC);
            }

            // armImu=false: durante o debounce window so o timer acorda
            goDeepSleep(shortSleepS, false);
            // Nunca retorna
        }

        // Debounce expirou (elapsedS >= MIN_SLEEP_S). Se este wake foi
        // por TIMER e ainda nao chegamos aos 5h desde o ultimo TX, NAO
        // queremos fazer TX. O timer disparou apenas para sair do sleep
        // do debounce window. Em vez disso, re-armamos o IMU e dormimos
        // o tempo restante ate aos 5h (SLEEP_DURATION_S). O proximo TX
        // so acontece se houver MOTION real, ou se o timer 5h disparar.
        //
        // Em motion contínuo, este path nao e tomado porque o wake
        // imediatamente apos o debounce expirar costuma ser motion (o
        // INT1 volta a HIGH quando o motion ceder, mas em motion continuo
        // ele volta a LOW logo a seguir e dispara o EXT1 wakeup que
        // ainda esta armado da camada anterior). Quando o motion ja
        // cessou, o wake e por timer.
        // So aplicamos esta regra quando o ultimo ciclo foi BEM SUCEDIDO.
        // Se o ultimo falhou (rtc_lastTxOk==false), queremos prosseguir e
        // tentar nova ligacao mesmo num wake por timer, para recuperar a
        // sessao o mais depressa possivel.
        //
        // TOLERANCIA (300s): a calibracao do slow clock varia com temperatura,
        // pelo que elapsedS calculado por software pode dar valores
        // ligeiramente diferentes do timer hardware. Sem tolerancia, o
        // timer 5h podia acordar com elapsedS=17900 e entrar neste if, fazendo
        // loop de "sleep 100s + re-arm IMU" em vez de fazer TX. Margem de 5
        // min garante que o timer 5h sempre dispara o TX, mesmo com erro de
        // calibracao na ordem de 1-2%.
        const uint32_t TIMER_TOLERANCE_S = 300;
        bool near_timer_5h = (elapsedS + TIMER_TOLERANCE_S) >= heartbeatTargetS;
        if (rtc_lastTxOk && !motionWake && !near_timer_5h) {
            // Reporte periodico durante movimento CONTINUO. Se o debounce
            // expirou (>= MIN_SLEEP_S desde o ultimo TX) e o movimento AINDA
            // esta em curso (INT1 asserted/LOW), e movimento sustentado: fazer
            // um TX "ainda em movimento" em vez de re-armar e esperar. Como so
            // se chega aqui APOS o debounce, respeita o FUP por construcao (no
            // maximo 1 TX por MIN_SLEEP_S = 7 min durante movimento continuo).
            // O INT1 e LATCHED e foi limpo no goDeepSleep anterior (~60s atras),
            // por isso LOW = houve movimento desde entao; HIGH = repouso.
            //
            // Confirmacao ROBUSTA de movimento (3 fontes, OR):
            //   1. rtc_int1Stuck: o ultimo sleep detetou INT1 preso em LOW
            //      (movimento continuo). Prova capturada quando SABIAMOS que
            //      havia movimento. E a fonte decisiva em movimento sustentado:
            //      garante o TX dos 7 min sem depender do timing do pino.
            //   2. INT1_SRC (bit IA, 0x40) lido por I2C: estado da interrupcao
            //      no proprio chip, mais fiavel que o pino GPIO.
            //   3. Pino INT1 LOW: reforco.
            bool srcIA   = false;
            bool pinLow  = false;
            bool stuck   = rtc_int1Stuck;
            if (g_imuPresent) {
                Wire.begin(PIN_ACCEL_SDA, PIN_ACCEL_SCL);
                delay(5);
                uint8_t src = lis3dh_read(LIS3DH_INT1_SRC);   // le E limpa o latch
                srcIA = (src & 0x40) != 0;
                Wire.end();

                pinMode(PIN_ACCEL_INT1, INPUT_PULLUP);
                delayMicroseconds(50);
                for (int s = 0; s < 5 && !pinLow; s++) {
                    if (digitalRead(PIN_ACCEL_INT1) == LOW) pinLow = true;
                    delay(20);
                }
            }
            bool motionOngoing = stuck || srcIA || pinLow;
#if DEBUG_SERIAL
            Serial.printf("[PWR] Debounce expirou: elapsed=%lus stuck=%d IA=%d "
                          "pinLOW=%d -> motion=%d\n",
                          (unsigned long)elapsedS, (int)stuck, (int)srcIA,
                          (int)pinLow, (int)motionOngoing);
            Serial.flush();
#endif
            if (motionOngoing) {
                g_wakeReason = 1;  // tratar como movimento e prosseguir para TX
#if DEBUG_SERIAL
                Serial.printf("[PWR] Movimento sustentado apos debounce "
                              "(elapsed=%lus). TX 'ainda em movimento'.\n",
                              (unsigned long)elapsedS);
                Serial.flush();
#endif
                // nao re-arma; cai para o ciclo TX
            } else {
                uint32_t remainingS = heartbeatTargetS - elapsedS;
                if (remainingS < 60) remainingS = 60;  // floor minimo
#if DEBUG_SERIAL
                Serial.printf("[PWR] Debounce expirou (elapsed=%lus), wake=timer, "
                              "sem motion. NAO TX, sleep %lus com IMU armado.\n",
                              (unsigned long)elapsedS, (unsigned long)remainingS);
                Serial.flush(); delay(50);
#endif
                goDeepSleep(remainingS, true);  // armImu=true, espera motion ou heartbeat
                // Nunca retorna
            }
        }
        // Aqui prossegue o ciclo TX/JOIN: motion real apos debounce, OU
        // timer >= heartbeat (heartbeat overdue), OU ultimo ciclo falhou.
#if DEBUG_SERIAL
        if (near_timer_5h && !motionWake) {
            Serial.printf("[PWR] Timer heartbeat disparou (elapsed=%lus, target=%lus). Prosseguir TX.\n",
                          (unsigned long)elapsedS, (unsigned long)heartbeatTargetS);
        }
#endif
        }   // fim do else (heartbeatOverdue == false)
    }

#if DEBUG_SERIAL
    Serial.println("\n╔══════════════════════════════╗");
    Serial.println(  "║ ISEL Asset Tracker  v1.1-OPT ║");
    Serial.println(  "╚══════════════════════════════╝");
    const char* wakeStr = motionWake                         ? "MOVIMENTO (IMU)"
                        : (cause == ESP_SLEEP_WAKEUP_TIMER) ? "TIMER"
                        :                                     "POWER-ON";
    Serial.printf("Wakeup : %s\n", wakeStr);
    Serial.printf("Bateria: %.2fV\n", g_vbat);
    Serial.printf("LoRa   : %s\n", g_usingPersistedSession ? "ABP (sessao em cache)" : "OTAA (JOIN fresco)");
    if (rtc_gpsFix)
        Serial.printf("GPS    : Cache (%.6f, %.6f) idade=%lus max=%ds\n",
                      rtc_lat, rtc_lon, (unsigned long)rtc_gpsAgeS, GPS_CACHE_MAX_S);
    else
        Serial.printf("GPS    : Sem cache\n");
    Serial.printf("TX     : %lu (falhas: %u)  FCnt: %lu\n",
                  (unsigned long)rtc_txCount, rtc_txFailCount,
                  (unsigned long)rtc_fcnt);
    Serial.println();
#endif

    accelInit();

    if (motionWake) {
        accelClearAndCheck();
        pinMode(LED, OUTPUT);
        for (int i = 0; i < 2; i++) {
            digitalWrite(LED, HIGH); delay(200);
            digitalWrite(LED, LOW);  delay(200);
        }
#if DEBUG_SERIAL
        Serial.println("[IMU] Wakeup por movimento, iniciar ciclo TX");
#endif
    }

    wdtFeed();

#if DEBUG_SERIAL
    Serial.println("[LoRa] A iniciar loop LoRaWAN...");
#endif
}


// ============================================================
//  LOOP, maquina de estados
// ============================================================

void loop() {
    wdtFeed();

    static bool firstLoop = true;
    if (firstLoop) {
        firstLoop   = false;
        deviceState = DEVICE_STATE_INIT;
    }

    // Atualiza o ponteiro de FSM em RTC RAM. Se houver crash neste ciclo,
    // o boot seguinte le este valor para saber em que estado falhou.
    rtc_lastFsmState = (uint8_t)deviceState;

    switch (deviceState) {

        case DEVICE_STATE_INIT: {
#if DEBUG_SERIAL
            Serial.printf("[FSM] DEVICE_STATE_INIT (IsLoRaMacNetworkJoined=%d)\n",
                          (int)IsLoRaMacNetworkJoined);
#endif
#if (LORAWAN_DEVEUI_AUTO)
            LoRaWAN.generateDeveuiByChipID();
#endif
            LoRaWAN.init(loraWanClass, loraWanRegion);
            LoRaWAN.setDefaultDR(2);  // SF10 FIXO (ADR off, ver loraWanAdr)

            // Apos LoRaWAN.init(), deviceState = DEVICE_STATE_JOIN (lib).
            // Se a sessao foi preservada (IsLoRaMacNetworkJoined ainda true),
            // saltamos directamente para SEND. As chaves LoRaMacNwkSKey/
            // LoRaMacAppSKey/LoRaMacDevAddr/UpLinkCounter estao intactas
            // em RTC RAM, prontas para serem usadas pelo SendFrame.
            if (IsLoRaMacNetworkJoined) {
                g_loraJoined = true;
                g_joinS      = 0;
                deviceState  = DEVICE_STATE_SEND;
#if DEBUG_SERIAL
                Serial.println("[FSM] Sessao preservada em RTC, saltar JOIN -> SEND");
#endif
            } else {
#if DEBUG_SERIAL
                Serial.println("[FSM] Sem sessao, prosseguir OTAA JOIN");
#endif
            }
            break;
        }

        case DEVICE_STATE_JOIN: {
#if DEBUG_SERIAL
            // Imprime UMA vez por nova tentativa (g_joinAttempt muda)
            static uint8_t lastPrintedAttempt = 0xFF;
            if (lastPrintedAttempt != g_joinAttempt) {
                Serial.printf("[FSM] DEVICE_STATE_JOIN - tentativa %d/%d (timeout %lus)\n",
                              g_joinAttempt + 1, JOIN_MAX_RETRIES,
                              (unsigned long)(JOIN_TIMEOUT_MS / 1000UL));
                lastPrintedAttempt = g_joinAttempt;
            }
#endif
            if (g_joinStartMs == 0) g_joinStartMs = millis();
            LoRaWAN.join();
            break;
        }

        case DEVICE_STATE_CYCLE: {
#if DEBUG_SERIAL
            Serial.println("[FSM] DEVICE_STATE_CYCLE");
#endif
            g_sendDoneAt = millis();
            deviceState = DEVICE_STATE_SLEEP;
            break;
        }

        case DEVICE_STATE_SEND: {
#if DEBUG_SERIAL
            Serial.println("[FSM] DEVICE_STATE_SEND");
#endif
            if (!g_loraJoined && g_joinStartMs != 0) {
                uint32_t dur_s = (millis() - g_joinStartMs + 500) / 1000UL;
                g_joinS = (dur_s > 65535UL) ? 65535 : (uint16_t)dur_s;
#if DEBUG_SERIAL
                Serial.printf("[LoRa] JOIN concluido em %us, sessao agora em RTC RAM\n", g_joinS);
#endif
                // A sessao (LoRaMacNwkSKey, LoRaMacAppSKey, LoRaMacDevAddr,
                // IsLoRaMacNetworkJoined) ja esta automaticamente em RTC RAM
                // graca aos RTC_DATA_ATTR da biblioteca. Nada a fazer aqui.
            }
            g_loraJoined = true;

            // Decisao de ligar o GPS. Em heartbeat por TIMER so se salta o GPS se
            // a posicao em cache for comprovadamente a ACTUAL (rtc_posIsCurrent):
            // ter cache "recente" nao basta, porque pode ser um fix obtido em
            // andamento e nao o local onde o device esta parado agora.
            // Movimento => o device deslocou-se desde o ultimo fix: a posicao em
            // cache deixa de ser a actual ate haver um fix novo.
            if (g_wakeReason == 1) rtc_posIsCurrent = false;

            bool fix = false;
            // cacheIsCurrent: temos uma posicao em cache que E o local actual do
            // device (sem movimento desde o fix) e ainda dentro da validade.
            // NOTA: idade < GPS_CACHE_MAX_S sozinha NAO basta; exige-se tambem
            // rtc_posIsCurrent, senao um fix obtido em andamento (ate 7 min antes
            // de parar) seria reusado como se fosse o local onde o device parou.
            bool cacheIsCurrent = rtc_gpsFix && rtc_posIsCurrent
                                  && (rtc_gpsAgeS < GPS_CACHE_MAX_S);
            // SKIP do GPS no heartbeat por timer SO se a cache E a posicao actual
            // confirmada. Sem isso, liga o GPS mesmo num wake por timer: e o caso
            // mais importante de um asset tracker (parado, reportar onde esta), e
            // parado e o caso FACIL para o cold start (sem multipath de velocidade).
            bool skipGps = SKIP_GPS_ON_TIMER_HEARTBEAT && (g_wakeReason == 0)
                           && cacheIsCurrent;
            if (skipGps) {
#if DEBUG_SERIAL
                Serial.printf("[GPS] Heartbeat por timer, cache E a posicao actual "
                              "(idade=%lus): GPS saltado\n", (unsigned long)rtc_gpsAgeS);
#endif
            } else {
#if DEBUG_SERIAL
                if (g_wakeReason == 0)
                    Serial.println("[GPS] Heartbeat por timer sem posicao actual "
                                   "confirmada: ligar GPS para fixar posicao real");
#endif
                pinMode(PIN_VEXT, OUTPUT);
                digitalWrite(PIN_VEXT, HIGH);
                wdtFeed();
                fix = acquireGPS(GPS_TIMEOUT_S);
                wdtFeed();
            }

            if (fix) {
                // Fix fresco: a cache passa a ser a posicao actual do device.
                rtc_posIsCurrent = true;
            } else if (cacheIsCurrent) {
                // Sem fix novo, mas a cache E a posicao actual (parado, nao mexeu
                // desde o fix): reutiliza-a com seguranca.
                g_lat     = rtc_lat;
                g_lon     = rtc_lon;
                g_alt     = rtc_alt;
                g_gpsSats = rtc_sats;
                g_gpsFix  = false;
#if DEBUG_SERIAL
                Serial.printf("[GPS] Sem fix novo, cache ACTUAL (%.6f, %.6f) idade=%lus\n",
                              rtc_lat, rtc_lon, (unsigned long)rtc_gpsAgeS);
#endif
            } else {
                // Sem fix novo e a cache NAO e a posicao actual (mexeu-se e nao
                // re-fixou, ou expirou): nao reportar uma posicao errada. ALIVE.
                rtc_gpsFix = false;
                g_gpsFix   = false;
#if DEBUG_SERIAL
                Serial.println("[GPS] Sem fix e sem posicao actual fiavel, payload ALIVE");
#endif
            }

            g_vbat = readBatteryVoltage();

#if DEBUG_SERIAL
            if (g_vbat < VBAT_LOW)
                Serial.printf("[BAT] AVISO: bateria critica %.2fV\n", g_vbat);
#endif

            prepareTxFrame(appPort);

#if DEBUG_SERIAL
            Serial.printf("[TX] Payload %d bytes: ", appDataSize);
            for (int i = 0; i < appDataSize; i++) Serial.printf("%02X ", appData[i]);
            Serial.println();
#endif

            LoRaWAN.send();

            rtc_txCount++;
            rtc_fcnt++;
            // Ciclo TX concluido com sucesso: proximo movimento usa o
            // debounce normal de 7 min (nao precisa de recuperar nada).
            rtc_lastTxOk = true;
            // Guardar ticks puros do slow clock para o debounce. Conversao
            // para segundos so e feita no proximo wake, sobre o DELTA, o que
            // evita erros de calibracao acumulada.
            uint64_t now_tx_ticks = rtc_time_get();
            rtc_lastTxTicks = now_tx_ticks;
            // Semantica do timer 5h: o contador unico rtc_lastTxTicks
            // (atualizado em qualquer TX, motion ou timer) define o ponto-
            // zero do heartbeat. 5h apos o ultimo TX (qualquer), dispara
            // TX por timer. Em uso com motion regular, motion mantem o
            // contador atualizado e o timer raramente dispara.
            rtc_lastTimerTxTicks = now_tx_ticks;  // legado, mantido por compatibilidade RTC RAM
            // UpLinkCounter da biblioteca ja esta em RTC RAM (RTC_DATA_ATTR),
            // nao precisa save manual.

            // Heartbeat adaptativo: contar heartbeats por timer SEM movimento.
            // Qualquer movimento reinicia (bicicleta ativa -> volta ao base).
            if (g_wakeReason == 1) {
                rtc_idleHeartbeats = 0;                 // movimento: reset
            } else if (g_wakeReason == 0) {
                if (rtc_idleHeartbeats < 65535) rtc_idleHeartbeats++;  // heartbeat parado
            } else {
                rtc_idleHeartbeats = 0;                 // cold boot/outros: base
            }

            pinMode(LED, OUTPUT);
            digitalWrite(LED, HIGH); delay(500);
            digitalWrite(LED, LOW);

#if DEBUG_SERIAL
            Serial.printf("[TX] Enviado #%lu  FCnt %lu\n",
                          (unsigned long)rtc_txCount,
                          (unsigned long)rtc_fcnt);
#endif
            deviceState = DEVICE_STATE_CYCLE;
            break;
        }

        case DEVICE_STATE_SLEEP: {
            // Alimenta o WDT explicitamente antes de qualquer chamada a
            // LoRaWAN.sleep(), porque Mcu.sleep pode entrar em light sleep
            // por varios segundos sem refrescar o timer.
            wdtFeed();

            // JOIN em curso, com backoff exponencial
            if (!g_loraJoined) {
#if DEBUG_SERIAL
                // Heartbeat a cada 15 s para mostrar que JOIN esta a decorrer
                static uint32_t lastJoinHeartbeat = 0;
                uint32_t elapsed = millis() - g_joinTimeoutBase;
                if (elapsed > 0 && (elapsed / 15000UL) != lastJoinHeartbeat) {
                    lastJoinHeartbeat = elapsed / 15000UL;
                    Serial.printf("[LoRa] A aguardar JOIN... %lus / %lus (tentativa %d/%d)\n",
                                  elapsed / 1000UL,
                                  (unsigned long)(JOIN_TIMEOUT_MS / 1000UL),
                                  g_joinAttempt + 1, JOIN_MAX_RETRIES);
                }
#endif
                if ((millis() - g_joinTimeoutBase) >= JOIN_TIMEOUT_MS) {
                    g_joinAttempt++;
                    rtc_txFailCount++;

                    if (g_joinAttempt < JOIN_MAX_RETRIES) {
                        uint32_t backoff = JOIN_BACKOFFS_S[g_joinAttempt - 1];
#if DEBUG_SERIAL
                        Serial.printf("[LoRa] JOIN timeout, retry %d apos %lus\n",
                                      g_joinAttempt + 1, (unsigned long)backoff);
                        Serial.flush();
#endif
                        // Esperar backoff acordado (mas a alimentar o WDT)
                        uint32_t t_start = millis();
                        while ((millis() - t_start) < backoff * 1000UL) {
                            wdtFeed();
                            delay(500);
                        }

                        g_joinTimeoutBase = millis();
                        IsLoRaMacNetworkJoined = false;
                        g_joinStartMs = 0;  // reset timestamp para nova tentativa
                        deviceState = DEVICE_STATE_INIT;
                        break;
                    }

#if DEBUG_SERIAL
                    Serial.printf("[LoRa] JOIN falhou apos %d tentativa(s) "
                                  "(%lus cada). A dormir %lus ate proxima oportunidade.\n",
                                  JOIN_MAX_RETRIES,
                                  (unsigned long)(JOIN_TIMEOUT_MS / 1000UL),
                                  (unsigned long)adjustedSleepS());
                    Serial.flush();
#endif
                    // JOIN falhou: marcar o ciclo como FALHADO. Assim, o
                    // proximo movimento usa o debounce curto de recuperacao
                    // (MIN_SLEEP_RETRY_S) em vez dos 7 min, tentando o JOIN
                    // de novo quase de imediato. Marcamos tambem rtc_lastTxTicks
                    // para o calculo do debounce curto.
                    rtc_lastTxOk    = false;
                    rtc_lastTxTicks = rtc_time_get();
                    goDeepSleep(adjustedSleepS());
                }
                LoRaWAN.sleep(loraWanClass);
                break;
            }

            // Apos TX: aguardar que o ciclo TX/RX termine COMPLETAMENTE
            // (LoRaMacState volta a LORAMAC_IDLE = 0). So entao o
            // UpLinkCounter foi incrementado e podemos ir a deep sleep com
            // a sessao consistente para o proximo wake.
            // Limite maximo de espera: 10 s (caso algo bloqueie a FSM).
            bool macIdle = (LoRaMacState == 0);
            bool timeout = (millis() - g_sendDoneAt) >= 10000UL;

            if (!macIdle && !timeout) {
                LoRaWAN.sleep(loraWanClass);
            } else {
#if DEBUG_SERIAL
                Serial.printf("[FSM] TX completo (macIdle=%d, timeout=%d, "
                              "UpLinkCounter=%lu), deep sleep\n",
                              (int)macIdle, (int)timeout,
                              (unsigned long)UpLinkCounter);
                Serial.flush();
#endif
                goDeepSleep(adjustedSleepS());
            }
            break;
        }

        default:
            deviceState = DEVICE_STATE_INIT;
            break;
    }
}
