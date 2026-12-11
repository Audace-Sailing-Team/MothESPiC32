'''
Modulo di comunicazione con ESP32: ricevitore UDP con conteggio delle perdite.

Il firmware (main/main.c) invia datagrammi con un header binario little-endian

    magic:u32 | session:u32 | seq:u32 | tx_us:i64 | corpo

`seq` riparte da 0 ad ogni boot e `session` e' un identificativo casuale del
boot.  Confrontando il massimo `seq` ricevuto con quanti pacchetti sono
effettivamente arrivati si ricavano perdite, duplicati e riordini: e' l'unico
modo possibile, perche' UDP non ha numeri di sequenza ne' ACK come TCP (un
contatore nel solo ricevitore saprebbe dire quanti pacchetti arrivano, non
quanti mancano).

Uso:
    python3 router.py               # una riga per pacchetto + riepilogo ogni 5 s
    python3 router.py --summary 2   # riepilogo ogni 2 s
    python3 router.py --quiet       # solo riepiloghi e avvisi
    python3 router.py --no-echo     # non rimanda indietro il pacchetto

Nota: qui si contano anche i pacchetti scartati dal kernel quando il buffer
del socket e' pieno (recvfrom() troppo lento), non solo quelli persi in rete.
Per separare i due casi:
    Linux: nstat -az | grep -i udp     (UdpInErrors / RcvbufErrors)
    macOS: netstat -su                 ("dropped due to full socket buffers")

Il corpo puo' essere grande (il firmware invia un JSON di ~900 B invece dei
18 B del test "Hello"). Per questo il riepilogo riporta anche la dimensione
dei datagrammi e, se il corpo sembra JSON, ne verifica la validita': un
pacchetto troncato o corrotto non parsea e finisce nel contatore `json err`.
'''

import argparse
import json
import signal
import socket
import struct
import time
from dataclasses import dataclass, field

HOST = "0.0.0.0"  # Listen on all interfaces (use "127.0.0.1" for local-only testing)
PORT = 65432

FRAME_MAGIC = 0x414F4454  # "TDOA" in memoria little-endian
HEADER_FMT = "<IIIq"
HEADER_SIZE = struct.calcsize(HEADER_FMT)  # 20 byte

DEFAULT_INTERVAL = 2.0  # periodo di invio atteso (SEND_PERIOD_MS), in secondi
TICK = 0.5              # timeout del socket, per stampare i riepiloghi anche in silenzio
SEQ_HISTORY = 4096      # quanti seq recenti ricordare per duplicati e riordini
MAX_SESSIONS = 8        # sessioni tenute in memoria (ogni riavvio dell'ESP32 ne crea una)


@dataclass
class SessionStats:
    session: int
    started: float
    seen: set = field(default_factory=set)
    received: int = 0
    duplicates: int = 0
    reordered: int = 0
    bytes_received: int = 0
    payload_errors: int = 0
    min_size: int = None
    max_size: int = None
    highest_seq: int = -1
    last_arrival: float = 0.0
    last_unique: float = 0.0
    last_interval: float = None
    min_interval: float = None
    max_interval: float = None
    stalled: bool = False

    @property
    def expected(self) -> int:
        # il firmware parte da seq 0: il conto include anche i pacchetti
        # persi prima del primo ricevuto (router.py avviato in ritardo)
        return self.highest_seq + 1

    @property
    def lost(self) -> int:
        return max(self.expected - self.received, 0)

    @property
    def loss_pct(self) -> float:
        return 100.0 * self.lost / self.expected if self.expected else 0.0

    def observe(self, seq: int, nbytes: int, body: bytes, now: float) -> tuple[str, bool]:
        self.bytes_received += nbytes
        self.min_size = nbytes if self.min_size is None else min(self.min_size, nbytes)
        self.max_size = nbytes if self.max_size is None else max(self.max_size, nbytes)
        self.stalled = False
        duplicate = seq in self.seen
        if not duplicate and self.last_unique:
            interval = now - self.last_unique
            self.last_interval = interval
            self.min_interval = interval if self.min_interval is None else min(self.min_interval, interval)
            self.max_interval = interval if self.max_interval is None else max(self.max_interval, interval)
        self.last_arrival = now

        if duplicate:
            self.duplicates += 1
            return "duplicato", True

        json_ok = self._check_payload_json(body)
        if not json_ok:
            self.payload_errors += 1

        self.last_unique = now
        self.seen.add(seq)
        self.received += 1
        if seq < self.highest_seq:
            self.reordered += 1
            outcome = "riordino"
        else:
            self.highest_seq = seq
            outcome = "ok"

        if len(self.seen) > 4 * SEQ_HISTORY:
            # limita la memoria: i duplicati piu' vecchi della finestra non sono piu' rilevabili
            cutoff = self.highest_seq - SEQ_HISTORY
            self.seen = {s for s in self.seen if s > cutoff}
        return outcome, json_ok

    @staticmethod
    def _check_payload_json(body: bytes) -> bool:
        """Valida i corpi che sembrano JSON: un datagramma troncato non parsea."""
        if not body.lstrip().startswith((b"{", b"[")):
            return True  # corpo non JSON (es. "Hello from ESP32!"): niente da validare
        try:
            json.loads(body)
        except (ValueError, UnicodeDecodeError):
            return False
        return True

    def report(self) -> str:
        age = time.monotonic() - self.last_arrival
        interval = "-"
        if self.min_interval is not None:
            interval = f"{self.min_interval * 1000:.0f}-{self.max_interval * 1000:.0f} ms"
        size = "-"
        total = self.received + self.duplicates
        if total:
            size = (f"{self.bytes_received / total:.0f} B/pkt"
                    f" ({self.min_size}-{self.max_size} B)")
        return (f"session 0x{self.session:08x}: {self.received}/{self.expected} ricevuti"
                f" | persi {self.lost} ({self.loss_pct:.2f}%)"
                f" | dup {self.duplicates} | riordino {self.reordered}"
                f" | {size} | json err {self.payload_errors}"
                f" | intervallo {interval}"
                f" | ultimo seq {self.highest_seq} ({age:.1f}s fa)")


def parse_frame(data: bytes):
    """Ritorna (session, seq, tx_us, corpo) oppure None se non e' un frame del firmware."""
    if len(data) < HEADER_SIZE:
        return None
    magic, session, seq, tx_us = struct.unpack_from(HEADER_FMT, data)
    if magic != FRAME_MAGIC:
        return None
    return session, seq, tx_us, data[HEADER_SIZE:]


def log(message: str) -> None:
    # flush esplicito: senza, redirigendo l'output su file si vedrebbe tutto solo all'uscita
    print(message, flush=True)


def _on_sigterm(_signum, _frame):
    raise KeyboardInterrupt


def check_stall(stats: SessionStats, expected_interval: float) -> None:
    """Segnala una pausa molto piu' lunga del normale: link giu' o raffica di pacchetti persi."""
    if stats is None or not stats.last_arrival or stats.stalled:
        return
    limit = 3 * max(stats.last_interval or 0.0, expected_interval)
    gap = time.monotonic() - stats.last_arrival
    if gap > limit:
        stats.stalled = True
        log(f"!! nessun pacchetto da {gap:.1f}s (session 0x{stats.session:08x})")


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description="Ricevitore UDP con diagnostica di perdita pacchetti")
    p.add_argument("--host", default=HOST)
    p.add_argument("--port", type=int, default=PORT)
    p.add_argument("--summary", type=float, default=5.0, metavar="SEC",
                   help="intervallo del riepilogo in secondi (0 = mai)")
    p.add_argument("--interval", type=float, default=DEFAULT_INTERVAL, metavar="SEC",
                   help="periodo di invio atteso dell'ESP32")
    p.add_argument("--quiet", action="store_true", help="non stampare una riga per pacchetto")
    p.add_argument("--no-echo", action="store_true", help="non rimandare indietro i pacchetti")
    return p


def main(argv=None) -> None:
    args = build_parser().parse_args(argv)
    signal.signal(signal.SIGTERM, _on_sigterm)  # cosi' `kill` stampa il riepilogo finale
    sessions = {}
    active = None
    unknown = 0

    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            s.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1 << 20)
        except OSError as exc:
            log(f"SO_RCVBUF non impostato: {exc}")
        s.bind((args.host, args.port))
        s.settimeout(TICK)
        rcvbuf = s.getsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF)
        log(f"In ascolto su {args.host}:{args.port} (SO_RCVBUF {rcvbuf} B)")

        next_summary = time.monotonic() + args.summary
        try:
            while True:
                try:
                    data, addr = s.recvfrom(65535)
                except socket.timeout:
                    check_stall(active, args.interval)
                    now = time.monotonic()
                    if args.summary and now >= next_summary:
                        if active is not None:
                            log(active.report())
                        next_summary = now + args.summary
                    continue

                now = time.monotonic()
                frame = parse_frame(data)
                if frame is None:
                    unknown += 1
                    log(f"pacchetto non riconosciuto da {addr[0]} ({len(data)} B): "
                        f"{data[:32]!r} [totale {unknown}]")
                else:
                    session, seq, _tx_us, body = frame
                    stats = sessions.get(session)
                    if stats is None:
                        stats = SessionStats(session=session, started=now)
                        sessions[session] = stats
                        if len(sessions) > MAX_SESSIONS:
                            oldest = min(sessions.values(), key=lambda st: st.started)
                            del sessions[oldest.session]
                        log(f"nuova sessione 0x{session:08x} da {addr[0]}")
                    active = stats
                    outcome, json_ok = stats.observe(seq, len(data), body, now)
                    if not args.quiet:
                        interval = f"{stats.last_interval * 1000:.0f} ms" if stats.last_interval else "-"
                        flag = "" if json_ok else "  !! JSON non valido"
                        log(f"seq={seq:<7} {outcome:<9} {len(data):>4} B (body {len(body):>4})"
                            f" {interval:>9}  persi {stats.lost}/{stats.expected}"
                            f" ({stats.loss_pct:.2f}%){flag}")

                if not args.no_echo:
                    s.sendto(data, addr)

                if args.summary and now >= next_summary:
                    if active is not None:
                        log(active.report())
                    next_summary = now + args.summary
        except KeyboardInterrupt:
            log("")
            for stats in sessions.values():
                log(stats.report())


if __name__ == "__main__":
    main()