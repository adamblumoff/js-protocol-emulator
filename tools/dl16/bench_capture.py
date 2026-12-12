#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""Arm the DL16, then run one Pico bench peer and save a two-channel VCD."""
import argparse
from pathlib import Path
import subprocess

if __package__:
    from .dl16_capture import DL16, save_vcd
else:
    from dl16_capture import DL16, save_vcd

# Peer, capture length in ms, trigger, channel names in probe order.
PROBES = {
    'uart': ('_s2_uart', 10, {1: 'F'}, ('UART_TX_uio1', 'UART_RX_uio0')),
    'spi': ('_s2_spi', 10, {0: 'R'}, ('SPI_SCK_uio1', 'SPI_MOSI_uio0')),
    'i2c': ('_s2_i2c', 20, {1: 'F'}, ('I2C_SCL_uio1', 'I2C_SDA_uio0')),
    'ps2': ('_s2_ps2', 20, {0: 'F'}, ('PS2_CLK_uio1', 'PS2_DATA_uio0')),
    'bridge': ('_s2_bridge', 20, {1: 'R'}, ('Bridge_MISO_uio3', 'Bridge_SCK_uio2')),
    'usb_ls': ('_s4_usb', 50, {0: 'R'}, ('USB_DP_uio1', 'USB_DM_uio0')),
    'eth_nlp': (None, 60, {1: 'R'}, ('ETH_RD_uio1', 'ETH_TD_uio0')),
    'eth_10baset_arp': ('_s4_eth', 20, {0: 'R'}, ('ETH_RD_uio1', 'ETH_TD_uio0')),
}


def pico_code(probe, alt_pins):
    peer = PROBES[probe][0]
    setup = f"""import bench_suite as b
{'b.use_alt_pins()' if alt_pins else ''}
bench = b.Bench(raise_errors=True)
"""
    if probe.startswith('eth_'):
        # A floating RD can trigger the DL16 during reset, well before ARP.
        # Discharge both lines before arming, then leave the Pico inputs idle.
        setup += """bench.reset()
Pin = b.machine.Pin
for pin in b.PEER_PINS[:2]:
    Pin(pin, Pin.OUT, value=0)
    Pin(pin, Pin.IN, Pin.PULL_DOWN)
"""
    if probe == 'eth_nlp':
        # Omit the active-fall diagnostic. Disable TD input on RP2350-E9
        # so the pull-down can discharge the line between real link pulses.
        return setup, """Pin(b.PEER_PINS[1], Pin.OUT, value=0)
pad = 0x40038004 + 4 * b.PEER_PINS[0]
programs = {k: b.fw.program('eth_10baset_trx', k) for k in ('tx', 'rx')}
trx = b.pcd.Eth10BaseTTrx(bench.drv, programs, b.ETH_DUT_MAC, b.ETH_DUT_IP)
try:
    b.machine.mem32[pad] &= ~(1 << 6)
    trx.start()
    bench.wait_us(100000)
finally:
    b.machine.mem32[pad] |= 1 << 6
    bench.drv.write_reg(b.G['CTRL'], 0)
    bench.release_peers()
"""
    return setup, f"""result = b.Results('{probe}', bench)
b.{peer}(result, bench)
result.summary()
if not result.passed:
    raise RuntimeError('Pico bench failed')
"""


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('probe', choices=PROBES)
    parser.add_argument('--port', required=True, help='Pico serial device')
    parser.add_argument('--alt-pins', action='store_true')
    parser.add_argument('--out', type=Path, default=Path('captures'))
    args = parser.parse_args()
    peer, ms, trigger, names = PROBES[args.probe]
    stage = 2 if peer and peer.startswith('_s2') else 4
    path = args.out / f'stage{stage}_{args.probe}_250mhz.vcd'
    if path.exists():
        parser.error(f'{path} exists, choose a new --out directory')
    args.out.mkdir(exist_ok=True, parents=True)
    setup, code = pico_code(args.probe, args.alt_pins)
    pico = ['mpremote', 'connect', args.port]
    process = None

    def start_peer():
        nonlocal process
        process = subprocess.Popen(pico + ['resume', 'exec', code])

    dl = DL16()
    try:
        print(dl.handshake(), flush=True)
        subprocess.run(pico + ['soft-reset', '+', 'exec', setup], check=True, timeout=30)
        cap = dl.capture_buffer(duration_ms=ms, channels=[0, 1], trigger=trigger,
                                trigger_pos_pct=5 if stage == 4 else 10,
                                on_armed=start_peer)
        save_vcd(path, cap['sample_rate_hz'], cap['channels'], dict(enumerate(names)))
        print(f'Saved {path}', flush=True)
        if process.wait(timeout=30):
            raise SystemExit('Pico test failed, trace retained for diagnosis')
    finally:
        dl.close()
        if process is not None and process.poll() is None:
            process.terminate()
            process.wait()


if __name__ == '__main__':
    main()
