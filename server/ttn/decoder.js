// Author: Eduardo S. Ferreira (ISEL), 2026
/**
 * TTN Payload Decoder, ISEL Asset Tracker v1.5
 *
 * Novidades v1.5 (face a v1.4):
 *   - Heartbeat adaptativo: idle_heartbeats (heartbeats consecutivos parados)
 *     e heartbeat_interval (intervalo atual entre reportes). O payload GPS
 *     cresce para 34 bytes e o ALIVE para 23 bytes.
 *   - Mantem compatibilidade com payloads v1.4 (32/21) e anteriores.
 *
 * Wake reasons:
 *   0 timer, 1 movimento, 2 botao, 3 power-on, 4 brownout,
 *   5 watchdog, 6 panic, 7 sw-reset, 8 usb-reset
 *
 * Diagnostico de crash:
 *   crash_state: 0xFE clean_sleep, 0xFF first_boot, 0xFD setup,
 *                0..N estado da FSM (0 INIT, 1 JOIN, 3 SEND, 4 CYCLE, 5 SLEEP)
 *
 * Heartbeat adaptativo:
 *   idle_heartbeats:        nº de heartbeats por timer SEM movimento (clamp 255)
 *   heartbeat_interval_min: intervalo atual entre reportes, em minutos
 *   heartbeat_interval:     string amigavel ("5h" / "12h" / "24h" / "Nmin")
 *
 * Payload GPS (34 bytes, 0xA1):
 *   [0]header [1]wake [2..3]bat_mv [4..7]lat [8..11]lon [12..13]alt
 *   [14]sats [15..16]ttff [17..18]join [19]rssi [20]snr [21..22]tx
 *   [23..24]uptime [25]crash_state [26]crash_wake [27]crash_dur
 *   [28]bo_cnt [29]wdt_cnt [30]po_cnt [31]boot_lsb [32]idle_hb [33]hb_int10
 *
 * Payload ALIVE (23 bytes, 0xA0):
 *   [0]header [1]wake [2..3]bat_mv [4..5]join [6]rssi [7]snr [8..9]tx
 *   [10..11]uptime [12]sats [13]tx_fail [14]crash_state [15]crash_wake
 *   [16]crash_dur [17]bo_cnt [18]wdt_cnt [19]po_cnt [20]boot_lsb
 *   [21]idle_hb [22]hb_int10
 */
function decodeUplink(input) {
  var b = input.bytes;
  var errors = [];
  var data = {};

  function u16(o) { return (b[o] << 8) | b[o+1]; }
  function i16(o) { var v = u16(o); return (v & 0x8000) ? v - 0x10000 : v; }
  function i32(o) {
    var v = (b[o] << 24) | (b[o+1] << 16) | (b[o+2] << 8) | b[o+3];
    return v | 0;
  }
  function i8(o)  { var v = b[o]; return (v & 0x80) ? v - 0x100 : v; }

  var wakeReasons = [
    "timer", "movimento", "botao", "power-on",
    "brownout", "watchdog", "panic", "sw-reset", "usb-reset"
  ];
  function wakeStr(w) {
    return (w >= 0 && w < wakeReasons.length) ? wakeReasons[w] : "desconhecido(" + w + ")";
  }

  function fsmStateStr(s) {
    if (s === 0xFE) return "clean_sleep";
    if (s === 0xFD) return "setup";
    if (s === 0xFF) return "first_boot";
    var states = { 0:"INIT", 1:"JOIN", 2:"JOINED", 3:"SEND", 4:"CYCLE", 5:"SLEEP" };
    return states[s] || ("state_" + s);
  }

  function hbIntervalStr(min) {
    if (min <= 0) return null;
    if (min % 60 === 0) return (min / 60) + "h";
    return min + "min";
  }

  function attachCrashFields(o, csOff, cwOff, cdOff) {
    var cs = b[csOff], cw = b[cwOff], cd = b[cdOff];
    o.crash_state     = fsmStateStr(cs);
    o.crash_state_raw = cs;
    o.crash_wake      = (cw === 0xFF) ? null : wakeStr(cw);
    o.crash_wake_raw  = cw;
    o.crash_duration_s = cd;
    o.had_crash      = (cs !== 0xFE && cs !== 0xFF);
    o.is_first_boot  = (cs === 0xFF);
  }

  function attachResetCounters(o, boOff, wdtOff, poOff, bootOff) {
    o.reset_cnt_brownout = b[boOff];
    o.reset_cnt_wdt      = b[wdtOff];
    o.reset_cnt_poweron  = b[poOff];
    o.boot_cnt_lsb       = b[bootOff];
  }

  function attachHeartbeat(o, idleOff, hbOff) {
    o.idle_heartbeats        = b[idleOff];
    o.heartbeat_interval_min = b[hbOff] * 10;
    o.heartbeat_interval     = hbIntervalStr(b[hbOff] * 10);
  }

  if (b.length === 0) {
    return { data: {}, warnings: [], errors: ["payload vazio"] };
  }

  var header = b[0];

  if (header === 0xA1) {
    data.type        = "gps";
    data.wake_reason = wakeStr(b[1]);
    data.wake_code   = b[1];
    data.battery     = u16(2) / 1000.0;
    data.battery_mv  = u16(2);
    data.latitude    = i32(4) / 1000000.0;
    data.longitude   = i32(8) / 1000000.0;
    data.altitude    = i16(12);
    data.satellites  = b[14];
    data.ttff_s      = u16(15);
    data.join_s      = u16(17);
    data.rssi_dl     = i8(19);
    data.snr_dl      = i8(20) / 4.0;
    data.tx_count    = u16(21);
    data.uptime_s    = u16(23);

    if (b.length >= 28) attachCrashFields(data, 25, 26, 27);
    else data.had_crash = false;

    if (b.length >= 32) attachResetCounters(data, 28, 29, 30, 31);
    if (b.length >= 34) attachHeartbeat(data, 32, 33);

    data.location = {
      latitude:  data.latitude,
      longitude: data.longitude,
      altitude:  data.altitude,
      source:    "GPS"
    };

  } else if (header === 0xA0) {
    data.type           = "alive";
    data.wake_reason    = wakeStr(b[1]);
    data.wake_code      = b[1];
    data.battery        = u16(2) / 1000.0;
    data.battery_mv     = u16(2);
    data.join_s         = u16(4);
    data.rssi_dl        = i8(6);
    data.snr_dl         = i8(7) / 4.0;
    data.tx_count       = u16(8);
    data.uptime_s       = u16(10);
    data.satellites     = b[12];
    data.tx_fail_count  = b[13];

    if (b.length >= 17) attachCrashFields(data, 14, 15, 16);
    else data.had_crash = false;

    if (b.length >= 21) attachResetCounters(data, 17, 18, 19, 20);
    if (b.length >= 23) attachHeartbeat(data, 21, 22);

  } else {
    errors.push("header/tamanho invalido: 0x" + header.toString(16) + " len=" + b.length);
  }

  return { data: data, warnings: [], errors: errors };
}
