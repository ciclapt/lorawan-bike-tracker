// Author: Eduardo S. Ferreira (ISEL), 2026
// =============================================================
//  Node-RED, funcao "Logger JSONL" v1.1
//  Grava cada uplink do tracker numa linha JSON (JSONL) para
//  manteres historico permanente e analisares mais tarde.
//
//  Novidades v1.1 (face a v1.0):
//    - fix_source DERIVADO: "fresh" | "cache" | "none"
//        gps + ttff_s > 0  -> "fresh" (fix novo NESTE ciclo)
//        gps + ttff_s == 0 -> "cache" (posicao reutilizada, sem acquire)
//        alive             -> "none"  (sem posicao)
//      Permite, na analise, separar fixes reais de reutilizacao de cache SEM
//      mexer no firmware: o g_ttffS e reposto a 0 a cada boot e so e
//      preenchido quando ha um fix fresco, por isso ttff_s==0 num payload GPS
//      significa que a posicao veio da cache.
//    - gps_start DERIVADO (para fixes frescos): "hot" (TTFF<=10s, GPS quente)
//      ou "cold" (TTFF>10s). Valida diretamente a melhoria de "GPS quente em
//      movimento" (hot start da-se em segundos; cold start dezenas de s).
//    - RF mais completo: nº de gateways e melhor RSSI/SNR entre TODOS, alem do
//      gateway[0]; bandwidth e coding rate.
//    - Campos-chave promovidos ao topo (lat, lon, sats, ttff_s, battery_v,
//      wake_reason, idle_heartbeats) para analise direta em pandas.
//    - frm_payload cru (base64) para auditoria.
//
//  NOTA: posIsCurrent e gps_warm NAO vao no payload atual, por isso nao podem
//  ser logados diretamente. fix_source + gps_start cobrem a necessidade de
//  analise (fresco vs cache, hot vs cold start). Para registar aqueles flags
//  exatamente, e preciso acrescentar 1 byte de flags ao payload do firmware
//  e ao decoder (ver FIRMWARE_FINDINGS_E_IMPROVEMENTS.md, secao 10.10).
//
//  Ligacao no flow:
//    [TTN in] --> [Logger JSONL] --> [file out (append, sem newline extra)]
//    file out: Action = "append to file", "Add newline to each payload" = OFF.
//    Para ler: pd.read_json(path, lines=True)
// =============================================================

const um = msg.payload?.uplink_message;

// Sem uplink_message (join-accept, downlink ack, etc.): grava cru com marcador.
if (!um) {
    const rawLine = JSON.stringify({
        ts: new Date().toISOString(),
        kind: "non-uplink",
        raw: msg.payload
    }) + "\n";
    return { payload: rawLine };
}

const dp   = um.decoded_payload || null;
const set  = um.settings || {};
const lora = set.data_rate?.lora || {};
const rxs  = Array.isArray(um.rx_metadata) ? um.rx_metadata : [];
const rx0  = rxs[0] || {};

// Melhor RSSI/SNR entre todos os gateways que receberam este uplink.
let bestRssi = null, bestSnr = null, bestGw = null;
for (const r of rxs) {
    if (r.rssi != null && (bestRssi === null || r.rssi > bestRssi)) {
        bestRssi = r.rssi;
        bestGw   = r.gateway_ids?.gateway_id ?? bestGw;
    }
    if (r.snr != null && (bestSnr === null || r.snr > bestSnr)) {
        bestSnr = r.snr;
    }
}

// Origem da posicao (derivada do payload descodificado).
let fix_source = "none";
let gps_start  = null;
if (dp?.type === "gps") {
    const ttff = dp.ttff_s ?? 0;
    if (ttff > 0) {
        fix_source = "fresh";
        gps_start  = (ttff <= 10) ? "hot" : "cold";
    } else {
        fix_source = "cache";
    }
}

const record = {
    ts: um.received_at || new Date().toISOString(),
    f_cnt: um.f_cnt ?? null,
    f_port: um.f_port ?? null,
    confirmed: um.confirmed ?? false,

    // Tipo e origem da posicao (DERIVADO)
    type: dp?.type ?? null,
    fix_source,          // fresh | cache | none
    gps_start,           // hot | cold | null

    // Campos-chave promovidos para analise direta
    wake_reason: dp?.wake_reason ?? null,
    wake_code:   dp?.wake_code ?? null,
    lat:    dp?.latitude ?? null,
    lon:    dp?.longitude ?? null,
    sats:   dp?.satellites ?? null,
    ttff_s: dp?.ttff_s ?? null,
    join_s: dp?.join_s ?? null,
    battery_v: dp?.battery ?? null,
    idle_heartbeats:    dp?.idle_heartbeats ?? null,
    heartbeat_interval: dp?.heartbeat_interval ?? null,
    had_crash: dp?.had_crash ?? null,

    // RF / radio
    gateway: rx0.gateway_ids?.gateway_id ?? null,
    rssi_ul: rx0.rssi ?? null,
    snr_ul:  rx0.snr ?? null,
    n_gateways:   rxs.length,
    best_gateway: bestGw,
    best_rssi_ul: bestRssi,
    best_snr_ul:  bestSnr,
    sf:   lora.spreading_factor ?? null,
    bw:   lora.bandwidth ?? null,
    coding_rate: lora.coding_rate ?? set.coding_rate ?? null,
    freq: set.frequency ?? null,
    airtime: um.consumed_airtime ?? null,

    // Auditoria
    raw_b64:      um.frm_payload ?? null,
    ttn_location: um.locations?.["frm-payload"] ?? null,

    // Payload descodificado completo (lat/lon, bateria, crash, resets, etc.)
    decoded: dp ?? null
};

// Uma linha JSON por uplink (JSON Lines). A newline e adicionada aqui, por
// isso desliga "Add newline" no no file.
return { payload: JSON.stringify(record) + "\n" };
