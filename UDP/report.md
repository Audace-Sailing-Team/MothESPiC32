
# Report dei test UDP (ESP32-S3 → Laptop)

Analisi dei due test effettuati con mittente ESP32-S3 ([main.c](main/main.c)) e ricevitore [router.py](router.py) sul laptop (porta UDP `65432`, pacchetti da `38 B`: 20 B header + 18 B payload):

1. **Test a 2 s:** [logs_2s.log](logs_2s.log) (`SEND_PERIOD_MS = 2000`)
2. **Test a 100 ms:** [log_100ms.log](log_100ms.log) (`SEND_PERIOD_MS = 100`)

---

## Confronto rapido

| Metrica | Test 2 s (`logs_2s.log`) | Test 100 ms (`log_100ms.log`) |
| --- | --- | --- |
| **Sessione** | `0x5fbc1bf1` | `0x4e2c78cc` |
| **Durata osservata** | `157.07 s` | `86.00 s` |
| **Pacchetti ricevuti / attesi** | `80 / 80` (`seq 0..79`) | `854 / 869` (`seq 1..868`) |
| **Pacchetti persi** | `0` (**0.00%**) | `15` (**1.73%**) |
| **Duplicati / Riordini** | `0 / 0` | `0 / 0` |
| **Intervallo medio / mediano** | `1988.23 ms` / `2000.00 ms` | `100.83 ms` / `100.00 ms` |
| **Deviazione standard** | `505.82 ms` | `56.30 ms` |
| **Min / Max intervallo** | `0 ms` / `4125 ms` | `0 ms` / `1329 ms` |

---

## Test 1 — Periodo 2 s (`logs_2s.log`)

### Perdita di pacchetti

- **Pacchetti persi:** `0 / 80` (**0.00%**), `0` duplicati, `0` fuori ordine, nessuno stallo.

### Tempi e regolarità (79 intervalli)

- **Media:** `1988.23 ms` | **Mediana:** `2000.00 ms` | **Deviazione standard:** `505.82 ms`
- **Stabilità:** il **60.8%** degli intervalli (48/79) è nella fascia `1900–2100 ms` (il **49.4%**, 39/79, tra `1950–2050 ms`).
- **Picchi di jitter:** alcuni pacchetti hanno subito ritardi isolati seguiti subito da un intervallo corto complementare (somma ~`4000 ms`), segno che l'ESP32-S3 trasmette regolarmente ma il canale Wi-Fi trattiene occasionalmente un pacchetto:
  - `seq=19` (`3442 ms`) + `seq=20` (`572 ms`) = `4014 ms`
  - `seq=23` (`2943 ms`) + `seq=24` (`1057 ms`) = `4000 ms`
  - `seq=54` (`4125 ms`) + `seq=55` (`0 ms`) = `4125 ms`
  - `seq=63` (`2816 ms`) + `seq=64` (`1264 ms`) = `4080 ms`

---

## Test 2 — Periodo 100 ms (`log_100ms.log`)

### Perdita di pacchetti

- **Pacchetti ricevuti:** `854 / 869`
- **Pacchetti persi:** `15` (**1.73%**) | **Duplicati:** `0` | **Fuori ordine:** `0`
- Le perdite non sono distribuite uniformemente, ma concentrate in **1 pacchetto iniziale** e **3 brevi raffiche (burst loss)**:
  1. `seq=0` (1 pacchetto perso all'avvio)
  2. `seq=3..7` (5 pacchetti persi subito dopo `seq=2`)
  3. `seq=474..478` (5 pacchetti persi durante una pausa di `1329 ms`)
  4. `seq=515..518` (4 pacchetti persi durante una pausa di `931 ms`)
- Per lunghi tratti continui non si è perso nulla (es. **466 pacchetti consecutivi** tra `seq=8` e `seq=473`, e **350 pacchetti consecutivi** tra `seq=519` e `seq=868`).

### Tempi e regolarità (853 intervalli)

- **Media:** `100.83 ms` | **Mediana:** `100.00 ms` | **Deviazione standard:** `56.30 ms`
- **Percentili:** `p90 = 101 ms`, `p95 = 102 ms`, `p99 = 232 ms`
- **Stabilità:** il **94.4%** degli intervalli (805/853) rientra tra `90` e `110 ms` (il **95.2%**, 812/853, tra `75` e `125 ms`). La cadenza è molto più regolare rispetto al test a `2 s`.
- **Effetto delle pause Wi-Fi:** in corrispondenza dei due picchi principali (`1329 ms` su `seq=479` e `931 ms` su `seq=519`), oltre alla perdita di 4–5 pacchetti, quelli immediatamente successivi vengono consegnati in raffica a `0–1 ms` di distanza (in totale `21` intervalli `< 5 ms` su tutto il log).

---

## Conclusioni

1. **Con traffico a 10 Hz (`100 ms`) emergono le perdite reali:** si passa da `0.00%` (a `2 s`) a **1.73%** (`15/869`), tutte dovute a brevi interruzioni momentanee del link Wi-Fi (raffiche di 4–5 pacchetti persi) e non a pacchetti sparsi o riordinati (`riordino = 0`).
2. **Timing molto più stabile a `100 ms`:** il **94.4%** dei pacchetti arriva entro `±10 ms` dal periodo atteso di `100 ms` (`mediana 100 ms`, `p95 102 ms`), probabilmente anche perché una trasmissione più frequente riduce l'impatto dei cicli di risparmio energetico Wi-Fi rispetto all'invio ogni `2 s`.
3. **Prossimo passo (opzionale):** se serve azzerare o ridurre ulteriormente i buchi da ~1 secondo e le relative burst loss, conviene verificare se sull'ESP32-S3 è attivo il Wi-Fi power save (`WIFI_PS_MIN_MODEM` di default in ESP-IDF, disattivabile con `esp_wifi_set_ps(WIFI_PS_NONE)`) e ripetere il test a `100 ms`.

---

## Payload grande — JSON ~891 B (prossimo test)

I due test sopra usano il corpo fisso `"Hello from ESP32!"` (**37–38 B** di datagramma).
Per verificare il flusso con pacchetti realistici, [main.c](main/main.c) ora invia il
JSON aggregato dei tre moduli remoti (identico all'esempio reale):

- **corpo:** `891 B` (JSON, terminator NUL escluso)
- **datagramma:** `20 B` header + `891 B` = **`911 B`**
- resta sotto il payload massimo di `1472 B` che evita la frammentazione IP su Wi-Fi;
  un `_Static_assert` in [main.c](main/main.c) blocca la compilazione se il corpo cresce troppo.

[router.py](router.py) aggiunge al riepilogo la dimensione media/min/max dei datagrammi e
il contatore `json err`: se il corpo inizia con `{`/`[` viene parsato, così un pacchetto
troncato o corrotto viene segnalato (`!! JSON non valido` sulla riga del pacchetto).

### Verifica in loopback (senza ESP32)

Invio simulato a `100 ms` per 15 pacchetti per ogni dimensione, ricevuto da [router.py](router.py):

| Datagramma | Corpo | Ricevuti | Persi | Dup/riordino | `json err` | Intervallo |
| --- | --- | --- | --- | --- | --- | --- |
| 37 B | 17 B | 15/15 | 0 | 0/0 | 0 | 103–105 ms |
| 597 B (JSON compatto) | 577 B | 15/15 | 0 | 0/0 | 0 | 101–105 ms |
| **911 B (JSON esatto)** | **891 B** | **15/15** | **0** | **0/0** | **0** | **101–105 ms** |
| 1472 B (max senza frammentazione) | 1452 B | 15/15 | 0 | 0/0 | 0 | 100–105 ms |
| 2000 B (frammentato a livello IP) | 1980 B | 15/15 | 0 | 0/0 | 0 | 101–105 ms |
| JSON troncato (300 B) | 300 B | 3/3 | 0 | 0/0 | **3** | 101–103 ms |

Il loopback **non ha perdita di pacchetti**: conferma solo che framing, ricezione e
validazione JSON reggono le nuove dimensioni. La perdita reale (e l'effetto della
frammentazione IP) va misurata sull'ESP32-S3 sul Wi-Fi, con la stessa procedura dei
test precedenti:

```bash
# sul laptop
python3 router.py --interval 0.1        # oppure 2, con SEND_PERIOD_MS = 2000

# sull'ESP32
pio run -t upload && pio device monitor
```

Poi confrontare i riepiloghi (`persi %`, `B/pkt`, `json err`, `intervallo`) con quelli
dei test da 38 B.
