// Author: Eduardo S. Ferreira (ISEL), 2026
/**
 * TTN Payload Decoder, ISEL Asset Tracker v1.6 (firmware v1.2-TEST)
 *
 * Novidades v1.6: le os 8 bytes de diagnostico no fim das tramas 0xA0/0xA1
 * (wakes rejeitados/aceites, repeticoes MAC suprimidas, idade da posicao, flags) e
 * as tramas de ensaio 0xA2 (alerta E1), 0xA4 (resumo E4), 0xA6 (GNSS E2/E6)
 * e 0xA7 (SF E7). Compativel com v1.5 e anteriores.
 *
 * (base) v1.5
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


  function u32(o) { return ((b[o] << 24) >>> 0) + (b[o+1] << 16) + (b[o+2] << 8) + b[o+3]; }
  function attachDiag(o, off) {
    if (b.length >= off + 7) {
      o.wakes_rejected      = u16(off);
      o.wakes_accepted      = u16(off + 2);
      o.mac_repeat_suppressed = b[off + 4];
      var age = u16(off + 5);
      o.fix_age_s = (age === 0xFFFF) ? null : age;
      o.fw = "1.2-TEST";
    }
    if (b.length >= off + 8) {
      var f = b[off + 7];
      o.gnss_was_powered = (f & 0x01) !== 0;
      o.trip_start       = (f & 0x02) !== 0;
      o.alert_sent       = (f & 0x04) !== 0;
      o.airtime_budget_80 = (f & 0x08) !== 0;
    }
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
    attachDiag(data, 34);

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
    attachDiag(data, 23);

  } else if (header === 0xA2 && b.length >= 12) {
    data.type          = "alert";
    data.wake_reason   = wakeStr(b[1]);
    data.wake_code     = b[1];
    data.battery       = u16(2) / 1000.0;
    data.battery_mv    = u16(2);
    data.wake_to_tx_ms = u16(4);
    data.alert_seq     = u16(6);
    data.wakes_rejected = u16(8);
    data.wakes_accepted = u16(10);
  } else if (header === 0xA4 && b.length >= 9) {
    data.type           = "e4_summary";
    data.battery        = u16(1) / 1000.0;
    data.wakes_rejected = u16(3);
    data.wakes_accepted = u16(5);
    data.last_p2p       = (u16(7) === 0xFFFF) ? null : u16(7);
  } else if (header === 0xA6 && b.length >= 22) {
    data.type      = "e2_gnss";
    data.regime    = b[1];
    data.rep       = b[2];
    data.fix       = b[3] === 1;
    var tt = u32(4), vf = u32(8);
    data.ttff_ms   = (tt === 0xFFFFFFFF) ? null : tt;
    data.vext_to_fix_ms = (vf >= 0xFFFFFFFE) ? null : vf;
    data.satellites = b[12];
    data.hdop      = (b[13] === 0xFF) ? null : b[13] / 10.0;
    if (data.fix) {
      data.latitude  = i32(14) / 1000000.0;
      data.longitude = i32(18) / 1000000.0;
    }
    if (b.length >= 30) {
      data.gnss_powered_before = b[22] === 1;
      data.vext_to_nmea_ms  = (u16(23) === 0xFFFF) ? null : u16(23);
      data.vext_to_first_byte_ms = (u16(25) === 0xFFFF) ? null : u16(25);
      data.attempt_s        = u16(27) / 10.0;
      data.outcome          = ["fix", "timeout", "early_abort_no_signal", "no_nmea"][b[29]] || ("code_" + b[29]);
    }
  } else if (header === 0xA7 && b.length >= 8) {
    data.type    = "e7_sf";
    data.dr      = b[1];
    data.sf      = [12, 11, 10, 9, 8, 7][b[1]];
    data.seq     = u16(2);
    data.battery = u16(4) / 1000.0;
    data.cumulative_airtime_ms_before = u16(6);
  } else {
    errors.push("header/tamanho invalido: 0x" + header.toString(16) + " len=" + b.length);
  }

  return { data: data, warnings: [], errors: errors };
}
