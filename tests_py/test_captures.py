"""Compare independent DL16 measurements against the bench's intended transfers."""
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from examples.pulse import waveform
from tools import bench_suite as bench
from tools import check_captures as captures
from tools import rp2350_driver as driver


def test_pulse_example():
    assert [len(run) for run in waveform([0, 1, 0]).split(".") if run] == [2, 6, 2]


def test_archived_transfers():
    m = captures.measure()
    assert m['uart_rx'] == m['uart_tx'] == bench.UART_MESSAGE[:8]
    assert m['spi_hz'] == bench.spi_hz(bench.SPI_CLKDIV) == 625_000
    assert m['bridge_hz'] == bench.spi_hz(bench.BRIDGE_SPI_CLKDIV) == 2_500_000
    assert m['ps2'] == list(bench.PS2_FRAMES)
    address = bench.I2C_ADDR << 1
    assert m['i2c'] == [[(address, 1)], [(b, 0) for b in (address, *bench.I2C_PAYLOAD)]]
    assert m['nlp_ms'] == pytest.approx(16, abs=0.001)
    req = driver.arp_request(bench.ETH_HOST_MAC, bench.ETH_HOST_IP, bench.ETH_DUT_IP)
    assert m['arp_request'][:-4] == req
    assert m['arp_reply'][:-4] == driver.arp_reply(req, bench.ETH_DUT_MAC, bench.ETH_DUT_IP)
    setup = bench.usb_token('SETUP', 0)
    desc = bench.usb_data('DATA0', bench.USB_GET_DEVICE_DESCRIPTOR)
    ack = bench.usb_handshake('ACK')
    token = bench.usb_token('IN', 0)
    first = bench.usb_data('DATA1', bench.USB_DEVICE_DESCRIPTOR[:8])
    second = bench.usb_data('DATA0', bench.USB_DEVICE_DESCRIPTOR[8:16])
    assert m['usb'] == [setup, desc, ack, token, first, token, first, ack, token, second]


def test_dl16_export_and_transport(tmp_path):
    np = pytest.importorskip('numpy')
    pytest.importorskip('usb.core')
    from tools.dl16 import dl16_capture as dl
    data = bytes(range(256)) * 16
    assert dl.convert_to_pc(dl.convert_to_device(data)) == data
    packet = b'\x0a\x01\x02\x00\xaa\xbb\x00\x0b'
    frames, remainder = dl.parse_frames(packet + packet[:5])
    assert frames == [(1, b'\xaa\xbb')] and remainder == packet[:5]
    vcd = tmp_path / 'test.vcd'
    a = np.array([1, 0, 0, 1], dtype=np.uint8)
    for invalid in ({}, {0: a[:0]}, {0: a, 1: a[:2]}):
        with pytest.raises(ValueError):
            dl.save_vcd(vcd, 250_000_000, invalid)
    dl.save_vcd(vcd, 250_000_000, {0: a, 1: 1 - a})
    assert captures.read_vcd(vcd) == ([(0, 1), (4000, 0), (12000, 1)],
                                      [(0, 0), (4000, 1), (12000, 0)])


def test_arp_decoder_rejects_corruption():
    rd, _ = captures.read_vcd(captures.ARCHIVE / 'stage4_eth_10baset_arp_250mhz.vcd')
    del rd[200]  # lose a real mid-frame transition
    with pytest.raises(ValueError, match='ARP'):
        captures.arp(rd)


def test_capture_runner_selects_the_intended_peer():
    pytest.importorskip('numpy')
    pytest.importorskip('usb.core')
    from tools.dl16 import bench_capture as runner
    for probe, (peer, _, _, _) in runner.PROBES.items():
        setup, code = runner.pico_code(probe, True)
        compile(setup, probe, 'exec')
        compile(code, probe, 'exec')
        assert setup.index('b.use_alt_pins()') < setup.index('b.Bench(')
        assert 'b.use_alt_pins()' not in runner.pico_code(probe, False)[0]
        assert ('Pin.PULL_DOWN' in setup) == probe.startswith('eth_')
        if peer:
            assert callable(getattr(bench, peer))
            assert f'b.{peer}(result, bench)' in code and 'if not result.passed:' in code
        else:
            assert probe == 'eth_nlp' and 'trx.start()' in code
