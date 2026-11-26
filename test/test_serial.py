"""Exercise the C++ node with a Linux pseudoterminal and ROS subscribers."""

from collections import Counter
import math
import os
import pty
import select
import signal
import struct
import subprocess
import time
import uuid

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
import rclpy
from sensor_msgs.msg import NavSatFix, NavSatStatus


def ubx(group, message_id, data):
    body = struct.pack('<BBH', group, message_id, len(data)) + data
    a = b = 0
    for byte in body:
        a = (a + byte) & 0xff
        b = (b + a) & 0xff
    return b'\xb5\x62' + body + bytes([a, b])


def pvt(tow, carrier, valid=True):
    data = bytearray(92)
    struct.pack_into('<I', data, 0, tow)
    data[20] = 3 if valid else 0
    data[21] = 1 | (carrier << 6) if valid else 0
    struct.pack_into('<iii', data, 24, -1237600000, -349463333, 30000)
    return ubx(1, 0x07, data)


def nav_sig(tow, source, flags=0x90):
    data = bytearray(24)
    struct.pack_into('<I', data, 0, tow)
    data[5] = 1
    data[8] = 2  # Galileo
    data[16] = source
    data[18] = flags
    return ubx(1, 0x43, data)


def eoe(tow):
    return ubx(1, 0x61, struct.pack('<I', tow))


def gga(quality):
    if quality == 0:
        body = b'GNGGA,120000.00,,,,,0,00,99.99,,,,,,'
    else:
        body = (b'GPGGA,120000.00,3456.78,S,12345.60,W,%d,10,0.8,50.0,M,-20.0,M,,'
                % quality)
    checksum = 0
    for byte in body:
        checksum ^= byte
    return b'$' + body + b'*%02X\r\n' % checksum


def test_serial_routing_and_diagnostics(tmp_path, monkeypatch):
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    namespace = '/test_gnss_' + uuid.uuid4().hex
    port = tmp_path / 'receiver'
    master, slave = pty.openpty()
    port.symlink_to(os.ttyname(slave))

    fixes = []
    diagnostics = []
    rclpy.init()
    node = rclpy.create_node('subscriber', namespace=namespace)

    def record_fix(topic):
        def callback(message):
            fixes.append((topic, message))
        return callback

    def record_diagnostics(message):
        diagnostics.extend(status for status in message.status if status.hardware_id == str(port))

    for topic in ('gnss', 'gnss/fix', 'gnss/clas', 'gnss/best'):
        node.create_subscription(NavSatFix, topic, record_fix(topic), 10)
    node.create_subscription(DiagnosticArray, '/diagnostics', record_diagnostics, 10)

    process = None

    def wait_for(predicate, timeout):
        deadline = time.monotonic() + timeout
        while not predicate() and time.monotonic() < deadline:
            remaining = deadline - time.monotonic()
            rclpy.spin_once(node, timeout_sec=max(0.0, remaining))
        return predicate()

    def expect(data, topic, expected_status, service=None):
        fixes.clear()
        os.write(master, data[:7])
        time.sleep(0.01)
        os.write(master, data[7:])
        expected_topics = [topic]
        if expected_status != NavSatStatus.STATUS_NO_FIX:
            expected_topics.append('gnss/best')
        assert wait_for(lambda: len(fixes) >= len(expected_topics), 3.0), fixes
        wait_for(lambda: len(fixes) > len(expected_topics), 0.06)
        assert Counter(name for name, _ in fixes) == Counter(expected_topics)
        sample = dict(fixes)[topic]
        assert sample.header.frame_id == 'test_antenna'
        assert sample.status.status == expected_status
        if service is not None:
            assert sample.status.service == service
        if expected_status == NavSatStatus.STATUS_NO_FIX:
            assert all(math.isnan(v) for v in (sample.latitude, sample.longitude, sample.altitude))
        else:
            assert dict(fixes)['gnss/best'] == sample
            assert math.isclose(sample.longitude, -123.76)
            assert math.isclose(sample.altitude, 30.0)

    def diagnostic_matches(level, **values):
        if not diagnostics or diagnostics[-1].level != level:
            return False
        current = {pair.key: pair.value for pair in diagnostics[-1].values}
        return all(current.get(key, '').lower() == value for key, value in values.items())

    def expect_configuration():
        keys = {
            0x10780001: 1,
            0x20910009: 1,
            0x20910348: 1,
            0x20910162: 1,
            0x10740002: 0,
        }
        expected = ubx(6, 0x8a, bytes([0, 1, 0, 0]) +
                       b''.join(struct.pack('<IB', key, value) for key, value in keys.items()))
        received = b''
        deadline = time.monotonic() + 6.0
        while len(received) < len(expected) and time.monotonic() < deadline:
            if select.select([master], [], [], 0.2)[0]:
                received += os.read(master, len(expected) - len(received))
        assert received == expected

    try:
        process = subprocess.Popen([
            os.environ['GNSS_FIX_NODE'], '--ros-args', '-r', f'__ns:={namespace}',
            '-p', f'port:={port}', '-p', 'frame_id:=test_antenna',
            '-p', 'disable_uart1_nmea:=true', '-p', 'diagnostics_timeout:=1.0',
            '-p', 'diagnostic_updater.period:=0.2',
        ], start_new_session=True)
        expect_configuration()

        # The peer needs to discover the ROS subscribers before checking individual samples.
        for index in range(120):
            tow = 200 * index
            os.write(master, pvt(tow, 0) + eoe(tow))
            if wait_for(lambda: len({name for name, _ in fixes}) == 2, 0.15):
                break
        assert {name for name, _ in fixes} == {'gnss', 'gnss/best'}
        wait_for(lambda: False, 0.15)

        fixed = NavSatStatus.STATUS_GBAS_FIX
        single = NavSatStatus.STATUS_FIX
        no_fix = NavSatStatus.STATUS_NO_FIX
        expect(pvt(40000, 2) + gga(4) + nav_sig(40000, 8) + eoe(40000), 'gnss/clas', fixed)
        assert wait_for(lambda: diagnostic_matches(
            DiagnosticStatus.OK, fix_mode='clas_fixed', matching_nav_sig='true', clas_used='true'
        ), 0.7), diagnostics[-1:]

        expect(nav_sig(40200, 4) + pvt(40200, 2) + eoe(40200), 'gnss/fix', fixed)
        expect(pvt(40400, 1) + nav_sig(40400, 8) + eoe(40400), 'gnss', fixed)
        expect(pvt(40600, 0, False) + eoe(40600), 'gnss', no_fix)
        expect(nav_sig(40700, 8) + pvt(40800, 2) + eoe(40800), 'gnss/fix', fixed, 0)
        expect(pvt(41000, 2) + nav_sig(41000, 8, flags=0x80) + eoe(41000), 'gnss/fix', fixed)
        damaged = nav_sig(41200, 8)
        damaged = damaged[:-1] + bytes([damaged[-1] ^ 1])
        expect(pvt(41200, 2) + damaged + eoe(41200), 'gnss/fix', fixed, 0)

        expect(gga(1), 'gnss', single, NavSatStatus.SERVICE_GPS)
        expect(gga(5), 'gnss', fixed)
        expect(gga(4), 'gnss/fix', fixed)
        expect(gga(0), 'gnss', no_fix)
        assert wait_for(lambda: diagnostic_matches(DiagnosticStatus.STALE), 3.0)

        next_master, next_slave = pty.openpty()
        next_port = tmp_path / 'replacement'
        next_port.symlink_to(os.ttyname(next_slave))
        os.close(master)
        os.close(slave)
        master, slave = next_master, next_slave
        assert wait_for(lambda: diagnostic_matches(
            DiagnosticStatus.ERROR, connected='false'
        ), 4.0)
        next_port.replace(port)
        expect_configuration()
        expect(gga(1), 'gnss', single)
        assert wait_for(lambda: diagnostic_matches(
            DiagnosticStatus.WARN, connected='true', nav_sig_recent='false'
        ), 1.0)
    finally:
        if process is not None and process.poll() is None:
            os.killpg(process.pid, signal.SIGINT)
            try:
                process.wait(timeout=5.0)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait()
        os.close(master)
        os.close(slave)
        node.destroy_node()
        rclpy.shutdown()
