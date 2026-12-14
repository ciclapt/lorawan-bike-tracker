// Author: Eduardo S. Ferreira (ISEL), 2026
// =============================================================
//  Node-RED, funcao "Extrair Payload" v1.9
//  Firmware v1.1-TESTES OTIMIZADO + diagnostico de crash + reset counters
// =============================================================
//  Alteracoes face a v1.8:
//    - AUTONOMIA reescrita: deixa de usar o declive (ruidoso) da % de tensao e
//      passa a usar um MODELO DE ENERGIA -> bateria_util / consumo_diario. O
//      consumo diario vem das correntes medidas por fase (Medicoes_Consumo_
//      Tracker.xlsx) aplicadas ao tempo OBSERVADO em cada regime: standby (deep
//      sleep), viagem (GPS quente entre TX) e ciclos por timer (uptime do GPS).
//      Estavel e independente da % instantanea (que afunda sob carga do GPS).
//      Novos campos: autonomy_daily_mah, autonomy_ride_h_day. "Em carga"
//      mantem-se (deteta subida sustentada da tensao). Janela de 7 dias.
//      Como o consumo vem do TEMPO em cada regime (nao da % de bateria), a
//      estimativa NAO reinicia ao carregar a bateria.
//      Fallback TEORICO: enquanto nao ha dados observados suficientes
//      (< MIN_SPAN_H), mostra uma autonomia teorica do modelo para um perfil de
//      uso assumido (ASSUMED_RIDE_H_DAY), e troca para a observada quando houver
//      dados. Marcada como "(teorico)".
//      NOTA: o historico vive no context global do Node-RED; para nao se perder
//      em cada Deploy/restart, convem configurar contextStorage persistente.
//
//  Alteracoes face a v1.7:
//    - Heartbeat adaptativo: expoe idle_heartbeats (heartbeats parados) e
//      heartbeat_interval (intervalo atual entre reportes), vindos do decoder
//      TTN v1.5.
//
//  Alteracoes face a v1.6:
//    - Calibracao da bateria por 2 PONTOS (ganho+offset) em vez do offset
//      aditivo fixo de +0.14 V. O erro do divisor/ADC e multiplicativo, e o
//      offset aditivo sobre-estimava o meio da gama ate +8 pontos percentuais.
//    - Autonomia: deixa de misturar CARGAS (USB/reflash) com descarga. A
//      regressao corre apenas sobre o segmento desde a ULTIMA carga, e marca
//      "Em carga" quando deteta subida recente. Antes, um reflash dentro da
//      janela de 72h quase duplicava a autonomia estimada.
// =============================================================

const um  = msg.payload?.uplink_message;
const dp  = um?.decoded_payload;
const rx  = um?.rx_metadata?.[0] || {};
const set = um?.settings || {};

if (!dp || !dp.type) {
    node.warn("Sem decoded_payload, confirma que o formatter TTN esta activo");
    return [null, msg];
}

const GPS_TIMEOUT_S = 60;

// ── Calibracao da bateria (2 pontos) ─────────────────────────
// v_real = v_adc * VBAT_GAIN + VBAT_OFFSET, com ganho e offset derivados de
// duas medicoes reais. O erro do divisor resistivo/ADC e MULTIPLICATIVO, por
// isso um offset aditivo fixo (a abordagem antiga, +0.14 V) so acerta num
// ponto e desvia no resto da gama.
//
// COMO CALIBRAR (substituir os 4 valores abaixo):
//   1. Bateria razoavelmente cheia: le no Serial "[BAT] ... -> X.XXX V"
//      (= v_adc, o que o firmware reporta) e mede a tensao real nos terminais
//      da bateria com multimetro (= v_real). -> par ALTO.
//   2. Repete com a bateria mais vazia (ex.: ~3.5 V). -> par BAIXO.
//   3. Poe os 4 valores; o ganho e o offset sao calculados automaticamente.
//
// ESTADO ATUAL: calibracao INTERIM por ganho unico (reta pela origem pelo
// ponto ALTO medido). O ponto BAIXO ainda esta a (0,0), o que da offset=0 e
// ganho = REAL_HI/ADC_HI. Assim que tiveres o par BAIXO (bateria ~3.5 V),
// substitui VBAT_CAL_ADC_LO/REAL_LO pelos valores medidos para passar a
// calibracao de 2 pontos completa (ganho + offset).
const VBAT_CAL_ADC_HI  = 4.103;   // v_adc no ponto ALTO   (medido: firmware)
const VBAT_CAL_REAL_HI = 4.189;   // v_real no ponto ALTO  (medido: multimetro)
const VBAT_CAL_ADC_LO  = 0.000;   // v_adc no ponto BAIXO  (PENDENTE -> ganho unico)
const VBAT_CAL_REAL_LO = 0.000;   // v_real no ponto BAIXO (PENDENTE -> ganho unico)

const VBAT_GAIN   = (VBAT_CAL_REAL_HI - VBAT_CAL_REAL_LO) /
                    (VBAT_CAL_ADC_HI  - VBAT_CAL_ADC_LO);
const VBAT_OFFSET = VBAT_CAL_REAL_HI - VBAT_GAIN * VBAT_CAL_ADC_HI;

function vbatReal() {
    if (dp.battery == null) return null;
    return dp.battery * VBAT_GAIN + VBAT_OFFSET;
}

function liionSoc(v) {
    if (v == null) return null;
    const table = [
        [3.00,   0], [3.30,   3], [3.50,  10], [3.65,  20],
        [3.70,  30], [3.75,  40], [3.80,  50], [3.85,  60],
        [3.90,  70], [3.95,  80], [4.00,  88], [4.10,  95],
        [4.20, 100]
    ];
    if (v <= table[0][0]) return 0;
    if (v >= table[table.length - 1][0]) return 100;
    for (let i = 1; i < table.length; i++) {
        if (v < table[i][0]) {
            const [v0, s0] = table[i - 1];
            const [v1, s1] = table[i];
            return Math.round(s0 + (s1 - s0) * (v - v0) / (v1 - v0));
        }
    }
    return 100;
}

const v_real = vbatReal();
const battery_pct = liionSoc(v_real);

// ── Historico para SoC e modelo de energia ───────────────────
// Guarda por uplink: timestamp, % de bateria (para mostrar/detetar carga),
// motivo de wake e tempo acordado (uptime_s). Janela de 7 dias.
const now = Date.now();
let history = global.get("batteryHistory") || [];
history.push({
    t:    now,
    pct:  battery_pct,                                  // pode ser null sem tensao
    wake: dp.wake_reason || null,                       // "movimento" | "timer" | ...
    up:   (typeof dp.uptime_s === "number") ? dp.uptime_s : 0
});
const cutoff = now - 7 * 24 * 3600 * 1000;
history = history.filter(h => h.t >= cutoff);
global.set("batteryHistory", history);

// ── AUTONOMIA POR MODELO DE ENERGIA ──────────────────────────
// Em vez do declive (ruidoso) da tensao, estima-se a autonomia como
//     bateria_util / consumo_diario,
// onde o consumo diario vem das correntes MEDIDAS por fase (Medicoes_Consumo_
// Tracker.xlsx) aplicadas ao tempo OBSERVADO em cada regime:
//   - standby (deep sleep): I_SLEEP, domina quando parado;
//   - viagem (GPS mantido quente entre TX de 7 min): I_GPS_WARM;
//   - ciclos por timer que ligam o GPS: I_AWAKE durante o uptime_s.
// Isto e estavel e nao depende da % instantanea (que afunda sob carga do GPS).
// Constantes editaveis (valores medidos no Excel):
const BAT_USEFUL_MAH = 1700;   // 2000 mAh x 0.85 eficiencia (Parametros!C16)
const I_SLEEP_MA     = 0.15;   // deep sleep ~19.7uA + LED breakout ~0.13mA + IMU
const I_AWAKE_MA     = 30;     // MCU+GPS durante o tempo acordado de um ciclo
const I_GPS_WARM_MA  = 30;     // GPS quente durante a viagem (aquisicao/tracking)
const RIDE_GAP_S     = 600;    // gap <= 10 min apos motion = mesma viagem (GPS quente)
const MIN_SPAN_H     = 12;     // dados minimos para uma estimativa representativa

// Carga em curso? A % de SoC vem da tensao, que AFUNDA sob carga do GPS e
// RECUPERA em repouso. Entre uma amostra com o GPS ligado (tensao baixa) e a
// seguinte em deep sleep (tensao ja recuperada) ha um salto de varios % que
// NAO e carga: e so relaxamento da bateria. A regra antiga (subida >= 3% sobre
// as ultimas 6 amostras) tinha dois defeitos:
//   1) limiar de 3% (~15 mV) esta DENTRO do ruido de relaxamento/ADC, por isso
//      quase todas as transicoes viagem->repouso disparavam "Em carga";
//   2) a janela era por CONTAGEM (6 amostras), nao por tempo: com heartbeat de
//      5-24h, essas 6 amostras abrangiam mais de um dia e "Em carga" ficava
//      preso muito depois de a subida ter ocorrido.
// Nova regra: janela de TEMPO, limiar bem acima do relaxamento (a subida real
// numa carga USB e >>12%), e exige que a ULTIMA amostra ainda esteja a subir,
// por isso limpa "Em carga" no primeiro reporte que ja nao sobe (ao desligar da
// ficha, o reporte seguinte desce e limpa de imediato).
const RISE_WINDOW_MS = 13 * 3600 * 1000;   // apanha 2+ heartbeats recentes
const RISE_PCT       = 12;                 // subida acumulada minima p/ ser carga
let recentRise = false;
const pctRecent = history.filter(h => h.pct != null && h.t >= now - RISE_WINDOW_MS);
if (pctRecent.length >= 2) {
    const first    = pctRecent[0].pct;
    const last     = pctRecent[pctRecent.length - 1].pct;
    const prev     = pctRecent[pctRecent.length - 2].pct;
    const lastStep = last - prev;                          // ultimo degrau
    recentRise = (last - first) >= RISE_PCT && lastStep > 0;
}

// Decompor o tempo da janela observada nos regimes de consumo.
const spanH = history.length >= 2
    ? (history[history.length - 1].t - history[0].t) / 3600 / 1000
    : 0;
let warmS = 0;        // segundos com GPS quente (viagem)
let timerAwakeS = 0;  // segundos acordado em ciclos por timer
for (let i = 0; i < history.length; i++) {
    if (history[i].wake === "timer") timerAwakeS += history[i].up || 0;
    if (i > 0) {
        const gap = (history[i].t - history[i - 1].t) / 1000;
        // Apos um ciclo por movimento o GPS fica quente ate ao TX seguinte;
        // se o gap for curto (mesma viagem) conta como tempo de GPS quente.
        if (gap <= RIDE_GAP_S && history[i - 1].wake === "movimento") warmS += gap;
    }
}
const warmH       = warmS / 3600;
const timerAwakeH = timerAwakeS / 3600;
const standbyH    = Math.max(spanH - warmH, 0);

let autonomyH = null;       // horas de autonomia a bateria CHEIA
let dailyMAh  = null;       // consumo medio diario estimado (mAh/dia)
let autonomyPretty = "A recolher dados...";

function formatAutonomy(hours) {
    if (hours > 8760) return "> 1 ano";
    const days = Math.floor(hours / 24);
    const remHours = Math.round(hours % 24);
    if (days > 60) {
        return `~${Math.round(days/30)}m`;
    } else if (days > 30) {
        return `${Math.round(days/30)}m ${days % 30}d`;
    } else if (days > 0) {
        return `${days}d ${remHours}h`;
    } else {
        return `${remHours}h`;
    }
}

// Estimativa TEORICA do modelo de energia para um perfil de uso assumido.
// Serve de fallback enquanto nao ha dados observados suficientes (< MIN_SPAN_H).
// Quando houver dados, a estimativa passa a ser a OBSERVADA (real). Editar
// ASSUMED_RIDE_H_DAY para o uso esperado do velocipede.
const ASSUMED_RIDE_H_DAY = 1.0;   // horas de viagem/dia assumidas (perfil tipico)
const HEARTBEAT_H        = 5;     // intervalo do heartbeat parado (SLEEP_DURATION_S=5h)
const TIMER_FIX_S        = 35;    // tempo tipico de GPS num heartbeat parado (cold)
const standbyHt   = Math.max(24 - ASSUMED_RIDE_H_DAY, 0);
const timerWakesT = standbyHt / HEARTBEAT_H;
const dailyMAhT   = I_SLEEP_MA * standbyHt
                  + I_GPS_WARM_MA * ASSUMED_RIDE_H_DAY
                  + I_AWAKE_MA * (timerWakesT * TIMER_FIX_S / 3600);
const autonomyTheoH = dailyMAhT > 0 ? (BAT_USEFUL_MAH / dailyMAhT) * 24 : null;

if (recentRise) {
    autonomyPretty = "Em carga";
} else if (spanH >= MIN_SPAN_H) {
    // Estimativa OBSERVADA (ha dados reais suficientes).
    const windowMAh = I_SLEEP_MA * standbyH
                    + I_GPS_WARM_MA * warmH
                    + I_AWAKE_MA * timerAwakeH;
    dailyMAh = windowMAh > 0 ? windowMAh * 24 / spanH : 0;
    if (dailyMAh > 0) {
        autonomyH = (BAT_USEFUL_MAH / dailyMAh) * 24;   // a bateria cheia
        if (battery_pct != null) {
            const remH = autonomyH * (battery_pct / 100);
            autonomyPretty = `${formatAutonomy(autonomyH)} (resta ~${formatAutonomy(remH)})`;
        } else {
            autonomyPretty = formatAutonomy(autonomyH);
        }
    } else {
        autonomyPretty = "A calcular...";
    }
} else if (autonomyTheoH != null) {
    // Sem dados observados suficientes: estimativa TEORICA, refinada depois.
    autonomyH = autonomyTheoH;
    dailyMAh  = dailyMAhT;
    autonomyPretty = `~${formatAutonomy(autonomyTheoH)} (teorico, ${spanH.toFixed(1)}/${MIN_SPAN_H}h)`;
} else {
    autonomyPretty = "A recolher dados...";
}

// ── Status do TTFF GPS ──────────────────────────────────────
let ttffStatus = null;
if (dp.ttff_s != null) {
    if (dp.type !== "gps") {
        ttffStatus = "no_gps";
    } else if (dp.ttff_s >= GPS_TIMEOUT_S) {
        ttffStatus = "timeout";
    } else if (dp.ttff_s <= 5) {
        ttffStatus = "hot";
    } else {
        ttffStatus = "ok";
    }
}

// ── Frescura da posicao (v1.6) ───────────────────────────────
const fixFresh = (dp.type === "gps")
              && (dp.latitude != null)
              && ((dp.ttff_s ?? 0) > 0);

let latitude, longitude, altitude;
let position_fresh, position_age_s, position_status, gps_accuracy;

if (fixFresh) {
    latitude  = dp.latitude;
    longitude = dp.longitude;
    altitude  = dp.altitude ?? null;
    global.set("lastLat", latitude);
    global.set("lastLon", longitude);
    global.set("lastAlt", altitude);
    global.set("lastFixTime", now);

    position_fresh  = true;
    position_age_s  = 0;
    position_status = "Atual";
    gps_accuracy    = 10;
} else {
    latitude  = global.get("lastLat") ?? null;
    longitude = global.get("lastLon") ?? null;
    altitude  = global.get("lastAlt") ?? null;
    const lastFixTime = global.get("lastFixTime") ?? null;

    if (latitude != null && lastFixTime != null) {
        position_fresh = false;
        position_age_s = Math.round((now - lastFixTime) / 1000);
        gps_accuracy = Math.min(2000, 50 + Math.round(position_age_s / 60));

        const ageMin = Math.round(position_age_s / 60);
        if (ageMin < 60) {
            position_status = `Antiga (ha ${ageMin}m)`;
        } else {
            const ageH = Math.floor(ageMin / 60);
            const remM = ageMin % 60;
            position_status = `Antiga (ha ${ageH}h${remM > 0 ? remM + "m" : ""})`;
        }
    } else {
        position_fresh  = null;
        position_age_s  = null;
        gps_accuracy    = null;
        position_status = "Sem posicao";
    }
}

// ── Crash diagnostic ─────────────────────────────────────────
let crashSummary = "Sem crash";
if (dp.had_crash) {
    const dur = dp.crash_duration_s != null ? `${dp.crash_duration_s}s` : "?";
    const st  = dp.crash_state || "?";
    const wk  = dp.crash_wake || "?";
    crashSummary = `Crash em ${st} apos ${dur} (wake=${wk})`;
}

// ── Reset counters (NVS) ─────────────────────────────────────
const bo   = dp.reset_cnt_brownout ?? null;
const wdtc = dp.reset_cnt_wdt ?? null;
const po   = dp.reset_cnt_poweron ?? null;
const boot = dp.boot_cnt_lsb ?? null;
let resetSummary = "N/D";
if (bo != null) {
    resetSummary = `brownout=${bo} wdt=${wdtc} power-on=${po} boots=${boot}`;
}

// ── TX perdidos DERIVADOS do tx_count (RTC) ──────────────────
// O tx_count e um contador de tentativas de envio, persistido no RTC, e vem
// em TODAS as tramas (GPS 0xA1 e ALIVE 0xA0). Entre dois uplinks recebidos
// deve subir exatamente 1; se subir mais, o dispositivo transmitiu mas essas
// tramas nao chegaram a rede -> perdas no ar (fails silenciosos que o firmware
// nao consegue detetar). Complementa o tx_fail_count reportado no ALIVE.
let txMissedTotal = global.get("txMissedTotal") || 0;
let txRecvCount   = global.get("txRecvCount")   || 0;
let txGap = null;                                   // perdas NESTE uplink
const txcNow  = (typeof dp.tx_count === "number") ? dp.tx_count : null;
const txcPrev = global.get("lastTxCount");
if (txcNow != null) {
    if (typeof txcPrev === "number") {
        const delta = txcNow - txcPrev;
        if (delta > 1) {                            // 2+ tentativas, so 1 chegou
            txGap = delta - 1;                      // as restantes perderam-se
            txMissedTotal += txGap;
            global.set("txMissedTotal", txMissedTotal);
        }
        // delta <= 0 -> reset do RTC (reboot) ou uplink duplicado: ignora-se.
    }
    txRecvCount += 1;
    global.set("txRecvCount", txRecvCount);
    global.set("lastTxCount", txcNow);
}
// Taxa de perda observada = perdidos / (recebidos + perdidos). Robusta a
// reboots: conta eventos, nao diferencas de contador.
const txAttempts = txRecvCount + txMissedTotal;
const txLossPct  = txAttempts > 0
    ? Math.round(txMissedTotal * 1000 / txAttempts) / 10 : null;

// tx_fail_count do firmware: so vem no ALIVE; mantem-se o ultimo conhecido
// para nao cair para null (Unknown) nas tramas de GPS.
if (dp.tx_fail_count != null) global.set("lastTxFail", dp.tx_fail_count);
const txFailHeld = dp.tx_fail_count ?? (global.get("lastTxFail") ?? 0);

// ── Estado consolidado ───────────────────────────────────────
const state = {
    type:        dp.type,
    wake_reason: dp.wake_reason,
    wake_code:   dp.wake_code ?? null,

    battery:      dp.battery,
    battery_mv:   dp.battery_mv,
    battery_real: v_real != null ? Math.round(v_real * 1000) / 1000 : null,
    battery_pct:  battery_pct,

    latitude:        latitude,
    longitude:       longitude,
    altitude:        altitude,
    satellites:      fixFresh ? (dp.satellites ?? null) : null,
    ttff_s:          dp.ttff_s ?? null,
    ttff_status:     ttffStatus,
    gps_accuracy:    gps_accuracy,
    position_fresh:  position_fresh,
    position_age_s:  position_age_s,
    position_status: position_status,

    join_s:        dp.join_s,
    rssi_dl:       dp.rssi_dl,
    snr_dl:        dp.snr_dl,
    tx_count:      dp.tx_count,
    tx_fail_count: txFailHeld,      // firmware (ALIVE), ultimo conhecido
    tx_missed_air: txMissedTotal,   // derivado do tx_count: perdas no ar
    tx_gap_last:   txGap,           // perdas detetadas neste uplink (ou null)
    tx_loss_pct:   txLossPct,       // % de perda observada (perdidos/tentativas)
    uptime_s:      dp.uptime_s,

    rssi_ul:     rx.rssi,
    snr_ul:      rx.snr,
    sf:          set.data_rate?.lora?.spreading_factor,
    bw_khz:      set.data_rate?.lora?.bandwidth ? set.data_rate.lora.bandwidth / 1000 : null,
    cr:          set.data_rate?.lora?.coding_rate ?? null,
    gateway:     rx.gateway_ids?.gateway_id,
    fcnt:        um.f_cnt ?? 0,
    received_at: um.received_at,

    autonomy_h:      autonomyH != null ? Math.round(autonomyH * 10) / 10 : null,
    autonomy_pretty: autonomyPretty,

    // Diagnostico do modelo de energia (autonomia por consumo observado).
    autonomy_daily_mah:  dailyMAh != null ? Math.round(dailyMAh * 100) / 100 : null,
    autonomy_span_h:     Math.round(spanH * 10) / 10,
    autonomy_ride_h_day: spanH > 0 ? Math.round(warmH * 24 / spanH * 10) / 10 : 0,
    autonomy_samples:    history.length,

    // Diagnostico de crash
    had_crash:        dp.had_crash ?? false,
    crash_state:      dp.crash_state ?? null,
    crash_state_raw:  dp.crash_state_raw ?? null,
    crash_wake:       dp.crash_wake ?? null,
    crash_duration_s: dp.crash_duration_s ?? null,
    crash_summary:    crashSummary,

    // Contadores de reset persistentes (NVS)
    reset_cnt_brownout: bo,
    reset_cnt_wdt:      wdtc,
    reset_cnt_poweron:  po,
    boot_cnt_lsb:       boot,
    reset_summary:      resetSummary,

    // Heartbeat adaptativo (vindo do decoder v1.5)
    idle_heartbeats:        dp.idle_heartbeats ?? null,
    heartbeat_interval_min: dp.heartbeat_interval_min ?? null,
    heartbeat_interval:     dp.heartbeat_interval ?? null,
};

const haMsg = {
    topic:   "isel_tracker/state",
    payload: state,
    retain:  true
};

return [haMsg, msg];
