# Resumo dos testes de campo

```
================================================================
ANALISE DE TESTES DE CAMPO   (152 uplinks)
================================================================
Periodo : 2026-06-14 17:09:31+00:00  ->  2026-06-26 17:15:15+00:00
Duracao : 288.1 h
Cadencia: 0.5 uplinks/h

-- Perda de uplinks (f_cnt) --
    recebidos: 152   transmitidos (est.): 193   perdidos: 41  (21.2%)
    f_cnt em falta: 5, 6, 8, 13, 15, 16, 18, 19, 30, 32, 33, 38, 48, 49, 63, 76, 90, 91, 92, 93 ...
    (perdidos = transmitidos mas nao recebidos = cobertura/RF fraca)

-- Tipo de payload --
    gps            103  (67.8%)
    alive           49  (32.2%)

-- Origem da posicao (fix_source) --
    fresh           82  (53.9%)
    none            49  (32.2%)
    cache           21  (13.8%)

-- Tipo de arranque GPS (fixes frescos) --
    cold            46  (56.1%)
    hot             36  (43.9%)

-- Motivo de wake --
    movimento      124  (81.6%)
    timer           28  (18.4%)

-- Fix em MOVIMENTO (wake=movimento) --
    ciclos por movimento : 124
    com fix fresco       : 57  (46.0%)
    sem posicao (alive)  : 46

-- Heartbeat PARADO (wake=timer) --
    fresh           25  (89.3%)
    none             3  (10.7%)

-- TTFF dos fixes frescos (s) --
    n=82  min=1  mediana=28  media=29.1  max=99
    hot start (<=10s): 36 (43.9%)  |  cold (>10s): 46

-- Radio (uplink, gateway de melhor sinal) --
    RSSI dBm : min=-128  mediana=-93  max=-30
    SNR  dB  : min=-16.5  mediana=9.2  max=14.8
    gateways/uplink (media): 1.4
    RSSI medio por gateway:
        local-gw         n=  87  RSSI medio=-56 dBm
        packetbroker     n=  65  RSSI medio=-106 dBm

-- Bateria (V) --
    primeira=4.114  ultima=3.753  min=3.281  max=4.144
```
