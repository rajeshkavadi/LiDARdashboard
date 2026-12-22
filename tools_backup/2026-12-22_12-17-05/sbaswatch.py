#!/usr/bin/env python3
"""Print which SBAS satellite the receiver is actually locked onto, via gpsd (no root).
One line every N seconds (argv[1], default 5). Ctrl+C to stop.
'locked' = SBAS satellite with signal > 0; 'applied' = GGA fix quality 2 (differential)."""
import json, socket, sys, time

NAMES = {127: 'GAGAN', 128: 'GAGAN', 132: 'GAGAN',
         129: 'MSAS', 137: 'MSAS',
         120: 'EGNOS', 123: 'EGNOS', 124: 'EGNOS', 126: 'EGNOS', 136: 'EGNOS',
         131: 'WAAS', 133: 'WAAS', 135: 'WAAS', 138: 'WAAS',
         125: 'SDCM', 140: 'SDCM', 141: 'SDCM'}
QUAL = {'0': 'no fix', '1': 'GPS only, no corrections', '2': 'SBAS/DGPS corrections APPLIED'}
period = float(sys.argv[1]) if len(sys.argv) > 1 else 5.0


def connect():
    s = socket.create_connection(('localhost', 2947), timeout=10)
    s.sendall(b'?WATCH={"enable":true,"json":true,"nmea":true};\n')
    return s


def emit(sky, qual):
    sb = [x for x in (sky or []) if x.get('PRN', 0) >= 120]
    locked = [x for x in sb if float(x.get('ss', 0) or 0) > 0]
    if locked:
        txt = ', '.join(
            'PRN %d %s (%d dB-Hz, el %s, used %s)' % (
                x['PRN'], NAMES.get(x['PRN'], 'other'),
                int(float(x.get('ss', 0) or 0)), x.get('el', '?'),
                'yes' if x.get('used') else 'no')
            for x in locked)
    else:
        txt = 'none'
    print('%s  locked: %s | GGA quality %s = %s' % (
        time.strftime('%H:%M:%S'), txt, qual, QUAL.get(qual, 'unknown')), flush=True)


def main():
    s = f = None
    sky, qual, nxt = None, None, time.time() + period
    while True:
        try:
            if s is None:
                s = connect()
                s.settimeout(1.0)
                f = s.makefile('r', errors='replace')
                reason = 'gpsd: waiting for data'
            line = f.readline()
            if line == '':
                raise OSError('gpsd closed the connection')
            line = line.strip()
            if line.startswith('{'):
                try:
                    d = json.loads(line)
                except ValueError:
                    d = {}
                if d.get('class') == 'SKY' and 'satellites' in d:
                    sky = d['satellites']
            elif line[3:6] == 'GGA':
                p = line.split(',')
                if len(p) > 6:
                    qual = p[6]
        except socket.timeout:
            reason = 'no gpsd data (receiver silent?)'
        except (OSError, ValueError) as e:
            reason = 'gpsd unavailable: %s' % e
            try:
                (f or s) and ((f or s).close())
            except Exception:
                pass
            s = f = None
            time.sleep(1.0)
        if time.time() >= nxt:
            nxt = time.time() + period
            emit(sky, qual)
            if s is None or line_no_sky(sky):
                print('    (%s)' % reason, flush=True)


def line_no_sky(sky):
    return sky is None


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        pass
