"""Measure the archived two-channel DL16 traces without the DUT or bench codecs."""
from argparse import ArgumentParser
from bisect import bisect_right
from pathlib import Path
from statistics import median
from zlib import crc32

ARCHIVE = Path(__file__).resolve().parents[1] / 'docs' / 'captures'
PS = 10**12


def read_vcd(path):
    """Read the DL16 exporter's scalar, picosecond VCD subset in channel order."""
    edges = {}
    lines = path.read_text().splitlines()
    if '$timescale 1ps $end' not in lines:
        raise ValueError(f'{path}: expected picoseconds')
    for line in lines:
        if line.startswith('$var wire 1 '):
            edges[line.split()[3]] = []
        elif line.startswith('#'):
            time = int(line[1:])
        elif line[:1] in ('0', '1'):
            edges[line[1:]].append((time, int(line[0])))
    if len(edges) != 2 or any(not e or e[0][0] != 0 for e in edges.values()):
        raise ValueError(f'{path}: expected two initialized channels')
    return tuple(edges.values())


def at(edges, t):
    return edges[bisect_right(edges, (t, 1)) - 1][1]


def octet(bits):
    return sum(b << i for i, b in enumerate(bits))


def uart(edges):
    bit = PS // 1_000_000
    ready = 0
    data = bytearray()
    for t, value in edges[1:]:
        if value or t < ready:
            continue
        ready = t + 9.5 * bit
        if at(edges, t + 0.5 * bit) or not at(edges, ready):
            raise ValueError(f'UART framing error at {t} ps')
        data.append(octet(at(edges, t + (1.5 + n) * bit) for n in range(8)))
    return bytes(data)


def i2c(scl, sda):
    """Sample writes between START and STOP, preserving the ninth (NACK) bit."""
    start = None
    for t, value in sda[1:]:
        if not at(scl, t):
            continue
        if not value:
            start = t
        elif start is not None:
            bits = [at(sda, edge) for edge, v in scl if v and start < edge < t]
            # The extra rising edge before STOP does not start another byte.
            if len(bits) % 9 != 1:
                raise ValueError('Incomplete I2C write')
            yield [(octet(reversed(bits[i:i + 8])), bits[i + 8]) for i in range(0, len(bits) - 1, 9)]
            start = None


def ps2(clock, data):
    bits = [at(data, t) for t, v in clock[1:] if not v]
    for n in range(0, len(bits), 11):
        frame = bits[n:n + 11]
        if len(frame) != 11 or frame[0] or not frame[-1]:
            raise ValueError('PS/2 framing error')
        yield octet(frame[1:9]), sum(frame[1:10]) % 2 == 0  # bad odd parity


def period(edges, min_gap=0):
    rises = [t for t, v in edges[1:] if v]
    return median(b - a for a, b in zip(rises, rises[1:]) if b - a >= min_gap)


def arp(edges):
    """Find a complete preamble and verify every Manchester pair and the frame checksum."""
    half = PS // 20_000_000
    for i, (t, value) in enumerate(edges[1:], 1):
        if t - edges[i - 1][0] < 3 * half:
            continue
        # A low idle hides the first low half of the preamble.
        start = t - value * half
        levels = [at(edges, start + (n + 0.5) * half) for n in range(72 * 16)]
        if any(a == b for a, b in zip(levels[::2], levels[1::2])):
            continue
        data = bytes(octet(levels[j + 1:j + 16:2]) for j in range(0, len(levels), 16))
        if data[:8] != b'\x55' * 7 + b'\xd5' or data[20:22] != b'\x08\x06':
            continue
        if crc32(data[8:-4]) == int.from_bytes(data[-4:], 'little'):
            return data[8:]
    raise ValueError('No complete ARP frame with a valid FCS')


def usb_packets(dp, dm):
    """Decode LS USB packets at nominal bit centers, starting at each idle J to K."""
    bit = PS / 1_500_000
    def symbol(t):
        return (at(dp, t) << 1) | at(dm, t)

    ready = 0
    for t, v in dp[1:]:
        if not v or t < ready or symbol(t - 0.5 * bit) != 1:
            continue
        bits = []
        ones, prev = 0, 1
        for n in range(128):
            center = t + (n + 0.5) * bit
            line = symbol(center)
            if line == 0:
                if symbol(center + bit) != 0 or symbol(center + 2 * bit) != 1:
                    raise ValueError(f'USB EOP at {center} ps')
                ready = center + 2 * bit
                break
            if line == 3:
                raise ValueError('USB SE1')
            b, prev = int(line == prev), line
            if ones == 6:
                if b:
                    raise ValueError('USB stuffing violation')
                ones = 0
                continue
            bits.append(b)
            ones = ones + 1 if b else 0
        else:
            raise ValueError('No USB EOP')
        if ones == 6 or len(bits) % 8 or len(bits) < 16 or octet(bits[:8]) != 0x80:
            raise ValueError('Incomplete USB packet or invalid SYNC')
        packet = bytes(octet(bits[i:i + 8]) for i in range(8, len(bits), 8))
        if (packet[0] >> 4) ^ (packet[0] & 15) != 15:
            raise ValueError('Invalid USB PID')
        yield packet


def measure(folder=ARCHIVE):
    def pair(name):
        return read_vcd(folder / f'{name}_250mhz.vcd')

    tx, rx = pair('stage2_uart')
    spi, _ = pair('stage2_spi')
    _, bridge = pair('stage2_bridge')
    rd, td = pair('stage4_eth_10baset_arp')
    _, nlp = pair('stage4_eth_nlp')
    return dict(uart_tx=uart(tx), uart_rx=uart(rx), spi_hz=round(PS / period(spi)),
                i2c=list(i2c(*pair('stage2_i2c'))), ps2=list(ps2(*pair('stage2_ps2'))),
                bridge_hz=round(PS / period(bridge)), nlp_ms=period(nlp, PS // 1000) / 1e9,
                arp_request=arp(rd), arp_reply=arp(td),
                usb=list(usb_packets(*pair('stage4_usb_ls'))))


if __name__ == '__main__':
    parser = ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path, nargs='?', default=ARCHIVE)
    for name, value in measure(parser.parse_args().folder).items():
        if name.startswith('arp_'):
            value = f'{len(value)} bytes, verified FCS {value[-4:].hex()}'
        if name == 'usb':
            value = ' '.join(packet.hex() for packet in value)
        print(name, value)
