// Author: Eduardo S. Ferreira (ISEL), 2026
// =============================================================
//  Node-RED, funcao "MQTT Discovery" (uma vez no arranque)
//  Firmware v1.1-TESTES OTIMIZADO + crash diag + reset counters
// =============================================================
//  Liga este no a um Inject "Once after startup" (1x) e a um
//  MQTT-out. Publica configs MQTT Discovery retidas; o HA cria
//  automaticamente todas as entidades, sem mexer em
//  configuration.yaml.
//
//  Novidades v1.5:
//    - Heartbeat adaptativo: sensores "Heartbeats Parados" (idle_heartbeats)
//      e "Intervalo Heartbeat" (heartbeat_interval). Acompanha o
//      node_red_extrair_payload_v1.8 e o decoder TTN v1.5.
//
//  Novidades v1.4:
//    - Frescura da posicao: position_status, position_age_s,
//      gps_accuracy e binary_sensor "Posicao Desatualizada".
//      Acompanha o node_red_extrair_payload_v1.6.
// =============================================================

const STATE_TOPIC = "isel_tracker/state";
const DEVICE_ID   = "isel_tracker_01";
const DEVICE_NAME = "ISEL Asset Tracker";

const device = {
    identifiers:  [DEVICE_ID],
    name:         DEVICE_NAME,
    manufacturer: "ISEL LEETC 2025/26",
    model:        "Heltec Wireless Tracker V1.1",
    sw_version:   "v1.1-OPT-crashdiag-nvs"
};

// Lista de sensores: [object_id, friendly_name, jsonpath, unit, device_class, icon]
const sensors = [
    ["battery",     "Bateria",            "battery",     "V",   "voltage",         null],
    ["battery_mv",  "Bateria (mV)",       "battery_mv",  "mV",  "voltage",         null],
    ["battery_pct", "Bateria Nivel",      "battery_pct", "%",   "battery",         null],
    ["wake_reason", "Wake Reason",        "wake_reason", null,  null,              "mdi:alarm"],
    ["type",        "Tipo Payload",       "type",        null,  null,              "mdi:package-variant"],
    ["satellites",  "Satelites",          "satellites",  null,  null,              "mdi:satellite-variant"],
    ["ttff_s",      "TTFF GPS",           "ttff_s",      "s",   "duration",        "mdi:satellite-uplink"],
    ["ttff_status", "TTFF Status",        "ttff_status", null,  null,              "mdi:crosshairs-gps"],
    ["join_s",      "Tempo JOIN",         "join_s",      "s",   "duration",        "mdi:lan-connect"],
    ["rssi_dl",     "RSSI Downlink",      "rssi_dl",     "dBm", "signal_strength", null],
    ["snr_dl",      "SNR Downlink",       "snr_dl",      "dB",  null,              "mdi:waveform"],
    ["rssi_ul",     "RSSI Uplink",        "rssi_ul",     "dBm", "signal_strength", null],
    ["snr_ul",      "SNR Uplink",         "snr_ul",      "dB",  null,              "mdi:waveform"],
    ["sf",          "Spreading Factor",   "sf",          null,  null,              "mdi:radio-tower"],
    ["bw_khz",      "Bandwidth",          "bw_khz",      "kHz", null,              "mdi:radio-tower"],
    ["cr",          "Coding Rate",        "cr",          null,  null,              "mdi:shield-key-outline"],
    ["gateway",     "Gateway",            "gateway",     null,  null,              "mdi:router-wireless"],
    ["fcnt",        "Frame Counter",      "fcnt",        null,  null,              "mdi:counter"],
    ["tx_count",    "TX Count (RTC)",     "tx_count",    null,  null,              "mdi:counter"],
    ["tx_fail_count","TX Fails (RTC)",    "tx_fail_count", null, null,             "mdi:alert-circle-outline"],
    // TX perdidos no ar, derivado das descontinuidades do tx_count (nao vem no
    // payload; e calculado no extrair_payload). tx_loss_pct = perda observada.
    ["tx_missed_air","TX Perdidos (ar)",  "tx_missed_air", "tx", null,            "mdi:transmission-tower-off"],
    ["tx_loss_pct", "TX Perda",           "tx_loss_pct", "%",   null,              "mdi:chart-line-variant"],
    ["uptime_s",    "Uptime TX",          "uptime_s",    "s",   "duration",        "mdi:timer-outline"],
    ["altitude",    "Altitude",           "altitude",    "m",   "distance",        "mdi:altimeter"],
    ["latitude",    "Latitude",           "latitude",    "deg", null,              "mdi:crosshairs-gps"],
    ["longitude",   "Longitude",          "longitude",   "deg", null,              "mdi:crosshairs-gps"],
    // Frescura da posicao (NOVO na v1.4). position_age_s SEM device_class
    // duration (rejeitado quando valor=0, tal como crash_duration_s).
    ["position_status", "Posicao Status",    "position_status", null, null,        "mdi:map-marker-question"],
    ["position_age_s",  "Posicao Idade",     "position_age_s",  "s",  null,        "mdi:map-marker-distance"],
    ["gps_accuracy",    "GPS Precisao",      "gps_accuracy",    "m",  "distance",  "mdi:map-marker-radius"],
    ["autonomy_h",      "Autonomia (h)",  "autonomy_h",      "h",  "duration",     "mdi:battery-clock"],
    ["autonomy_pretty", "Autonomia",      "autonomy_pretty", null, null,           "mdi:battery-clock"],
    // Heartbeat adaptativo (NOVO na v1.5)
    ["idle_heartbeats",    "Heartbeats Parados",  "idle_heartbeats",    null, null, "mdi:sleep"],
    ["heartbeat_interval", "Intervalo Heartbeat", "heartbeat_interval", null, null, "mdi:timer-sync-outline"],
    // Crash diagnostics
    ["crash_state",      "Crash State",       "crash_state",      null, null,      "mdi:bug-outline"],
    ["crash_wake",       "Crash Wake",        "crash_wake",       null, null,      "mdi:alarm-snooze"],
    // crash_duration_s: SEM device_class duration (causa rejeicao quando valor=0).
    // Mantemos a unit "s" simples; o HA mostra como sensor numerico normal.
    ["crash_duration_s", "Crash Duration",    "crash_duration_s", "s",  null,      "mdi:timer-alert-outline"],
    ["crash_summary",    "Crash Summary",     "crash_summary",    null, null,      "mdi:alert-octagon-outline"],
    // Reset counters (NVS): com unit explicita "resets"/"boots" para satisfazer
    // a regra do HA (state_class=measurement exige unit OU device_class).
    ["reset_cnt_brownout", "Resets Brownout", "reset_cnt_brownout", "resets", null, "mdi:flash-alert"],
    ["reset_cnt_wdt",      "Resets Watchdog", "reset_cnt_wdt",      "resets", null, "mdi:dog"],
    ["reset_cnt_poweron",  "Resets Power-on", "reset_cnt_poweron",  "resets", null, "mdi:power-plug"],
    ["boot_cnt_lsb",       "Boot Count (LSB)","boot_cnt_lsb",       "boots",  null, "mdi:counter"],
    ["reset_summary",      "Reset Summary",   "reset_summary",      null, null,    "mdi:information-outline"]
];

const out = [];

for (const [oid, name, path, unit, devClass, icon] of sensors) {
    const valueTpl = unit
        ? `{% if value_json.${path} is not none %}{{ value_json.${path} }}{% endif %}`
        : `{{ value_json.${path} | default('') }}`;

    const cfg = {
        name:                 name,
        unique_id:            `${DEVICE_ID}_${oid}`,
        object_id:            `${DEVICE_ID}_${oid}`,
        state_topic:          STATE_TOPIC,
        value_template:       valueTpl,
        availability_topic:   STATE_TOPIC,
        availability_template: "{{ 'online' if value_json.type is defined else 'offline' }}",
        device:               device
    };
    if (unit)     cfg.unit_of_measurement = unit;
    if (devClass) cfg.device_class        = devClass;
    if (icon)     cfg.icon                = icon;

    const numericSensors = new Set([
        "battery", "battery_mv", "battery_pct",
        "satellites", "ttff_s", "join_s",
        "rssi_dl", "snr_dl", "rssi_ul", "snr_ul",
        "sf", "bw_khz",
        "fcnt", "tx_count", "tx_fail_count", "tx_missed_air", "tx_loss_pct", "uptime_s",
        "altitude", "latitude", "longitude",
        "position_age_s", "gps_accuracy",
        "autonomy_h",
        "crash_duration_s",
        "reset_cnt_brownout", "reset_cnt_wdt", "reset_cnt_poweron", "boot_cnt_lsb",
        "idle_heartbeats"
    ]);
    if (numericSensors.has(oid)) cfg.state_class = "measurement";

    out.push({
        topic:   `homeassistant/sensor/${DEVICE_ID}/${oid}/config`,
        payload: cfg,
        retain:  true
    });
}

// Binary sensor para had_crash: True quando o ciclo anterior crashou.
// device_class "problem" -> on=problema, off=ok no HA.
out.push({
    topic:   `homeassistant/binary_sensor/${DEVICE_ID}/had_crash/config`,
    payload: {
        name:           "Crash Detetado",
        unique_id:      `${DEVICE_ID}_had_crash`,
        object_id:      `${DEVICE_ID}_had_crash`,
        state_topic:    STATE_TOPIC,
        value_template: "{{ 'ON' if value_json.had_crash else 'OFF' }}",
        device_class:   "problem",
        icon:           "mdi:alert-octagon",
        device:         device
    },
    retain: true
});

// Binary sensor para posicao desatualizada (NOVO na v1.4).
// ON quando a posicao mostrada NAO e de um fix fresco deste ciclo.
// device_class "problem": ON = posicao antiga (chama a atencao no HA).
out.push({
    topic:   `homeassistant/binary_sensor/${DEVICE_ID}/position_stale/config`,
    payload: {
        name:           "Posicao Desatualizada",
        unique_id:      `${DEVICE_ID}_position_stale`,
        object_id:      `${DEVICE_ID}_position_stale`,
        state_topic:    STATE_TOPIC,
        // ON quando position_fresh e explicitamente false. Se for none
        // (sem posicao de todo) tambem marca ON. So OFF quando ha fix fresco.
        value_template: "{{ 'OFF' if value_json.position_fresh else 'ON' }}",
        device_class:   "problem",
        icon:           "mdi:map-marker-alert",
        device:         device
    },
    retain: true
});

// Last seen, timestamp sensor
out.push({
    topic:   `homeassistant/sensor/${DEVICE_ID}/last_seen/config`,
    payload: {
        name:            "Ultimo contacto",
        unique_id:       `${DEVICE_ID}_last_seen`,
        object_id:       `${DEVICE_ID}_last_seen`,
        state_topic:     STATE_TOPIC,
        value_template:  "{{ value_json.received_at }}",
        device_class:    "timestamp",
        icon:            "mdi:clock-outline",
        device:          device
    },
    retain: true
});

// device_tracker (mapa). Le latitude/longitude/gps_accuracy dos atributos.
// Com a v1.6 do extrair_payload, gps_accuracy cresce quando a posicao e
// antiga, pelo que o circulo de incerteza no mapa aumenta em vez de
// fingir precisao de 10 m.
out.push({
    topic:   `homeassistant/device_tracker/${DEVICE_ID}/config`,
    payload: {
        unique_id:                `${DEVICE_ID}_tracker`,
        object_id:                DEVICE_ID,
        state_topic:              STATE_TOPIC,
        json_attributes_topic:    STATE_TOPIC,
        json_attributes_template: "{{ value_json | tojson }}",
        value_template:           "not_home",
        source_type:              "gps",
        payload_home:             "home",
        payload_not_home:         "not_home",
        device:                   device
    },
    retain: true
});

return [out];
