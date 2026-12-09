# Mothics ESP32 core

Firmware integrato per ESP32 con acquisizione ultrasuoni, IMU BNO055 e GPS NEO-6M.

## Struttura

- `src/main.c`: inizializzazione, adattatore I2C BNO055, task sensori, task GPS e snapshot della telemetria.
- `src/us_acquisition.c/.h`: acquisizione ECHO tramite RMT e coda dei campioni.
- `src/bno055.c/.h`: driver Bosch BNO055 gia' presente nel progetto.
- `src/gps_nmea.c/.h`: parser NMEA condiviso con il progetto GPS autonomo.
- `tests/`: test host del parser GPS, riutilizzati dal progetto GPS autonomo.
- `samples/`: flusso NMEA dimostrativo.

## Pin utilizzati

| Funzione | ESP32 |
|---|---:|
| Ultrasuoni TRIG | GPIO 5 |
| Ultrasuoni ECHO | GPIO 18 |
| BNO055 SDA | GPIO 21 |
| BNO055 SCL | GPIO 22 |
| GPS UART2 RX (ESP32 riceve dal TX GPS) | GPIO 16 |
| GPS UART2 TX (ESP32 trasmette al RX GPS) | GPIO 17 |

GPS: UART2, 9600 baud, 8N1. BNO055: indirizzo rilevato tra 0x28 e 0x29.

## Test parser GPS su PC

Con GCC:

```sh
gcc -std=c11 -Wall -Wextra -Wpedantic -Werror -O2 \
  -Isrc src/gps_nmea.c tests/test_gps_nmea.c -lm -o tests/gps_nmea_tests
./tests/gps_nmea_tests
./tests/gps_nmea_tests --file samples/demo.nmea
```

Il parser supera i 59 casi di test inclusi. Questo non equivale a una compilazione del firmware ESP-IDF, né a una prova elettrica dei sensori.

## Note di validazione hardware

- I2C e' mantenuto a 400 kHz come nel firmware integrato originale. Se il bus e' instabile o i collegamenti sono lunghi, provare 100 kHz e verificare la presenza di pull-up esterni adeguati.
- La distanza ultrasonica usa 0,343 mm/us (velocita' del suono approssimata a circa 20 °C); non e' applicata compensazione termica.
- Gli angoli BNO055 sono riportati, ma non viene ancora verificato il livello di calibrazione del sensore.
- Le frasi RMC e GGA aggiornano campi diversi della telemetria GPS; la perdita della ricezione per 5 secondi invalida il fix mostrato.
