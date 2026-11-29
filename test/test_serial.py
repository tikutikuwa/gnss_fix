"""Exercise the C++ node with a Linux pseudoterminal and ROS subscribers."""

from collections import Counter
from datetime import datetime, timezone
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
from geometry_msgs.msg import Vector3Stamped
import pytest
import rclpy
from sensor_msgs.msg import NavSatFix, NavSatStatus, TimeReference


def ubx(group, message_id, data):
    body = struct.pack('<BBH', group, message_id, len(data)) + data
    a = b = 0
    for byte in body:
        a = (a + byte) & 0xff
        b = (b + a) & 0xff
    return b'\xb5\x62' + body + bytes([a, b])


def pvt(tow, carrier, valid=True, *, utc_flags=0, second=5, nano=-2500000, fix_type=3):
    data = bytearray(92)
    struct.pack_into('<I', data, 0, tow)
    struct.pack_into('<H6B', data, 4, 2025, 6, 7, 8, 9, second, utc_flags)
    struct.pack_into('<i', data, 16, nano)
    data[20] = fix_type if valid else 0
    data[21] = 1 | (carrier << 6) if valid else 0
    struct.pack_into('<4iII3i', data, 24, -1237600000, -349463333, 30000, 20000,
                     200, 400, -1200, 2100, 300)
    return ubx(1, 0x07, data)


def nav_sig(tow, source, flags=0x90):
    data = bytearray(24)
    struct.pack_into('<I', data, 0, tow)
    data[5] = 1
    data[8] = 2  # Galileo
    data[16] = source
    data[18] = flags
    return ubx(1, 0x43, data)


def nav_cov(tow, *, valid=True, east_variance=4.0):
    data = bytearray(64)
    struct.pack_into('<I', data, 0, tow)
    data[5] = int(valid)
    struct.pack_into('<6f', data, 16, 1.0, 0.25, 0.125, east_variance, -0.5, 9.0)
    return ubx(1, 0x36, data)


def correction_input(protocol, usage):
    data = bytearray(12)
    data[0] = 1
    struct.pack_into('<I', data, 4, protocol | (1 << 5) | (usage << 7))
    return ubx(2, 0x34, data)


def eoe(tow):
    return ubx(1, 0x61, struct.pack('<I', tow))


def gga(quality, hdop=b'0.8'):
    if quality == 0:
        body = b'GNGGA,120000.00,,,,,0,00,99.99,,,,,,'
    else:
        body = (b'GPGGA,120000.00,3456.78,S,12345.60,W,%d,10,%s,50.0,M,-20.0,M,,'
                % (quality, hdop))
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
    velocities = []
    references = []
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
    node.create_subscription(Vector3Stamped, 'gnss/velocity', velocities.append, 10)
    node.create_subscription(TimeReference, 'gnss/time_reference', references.append, 10)

    process = None

    def wait_for(predicate, timeout):
        deadline = time.monotonic() + timeout
        while not predicate() and time.monotonic() < deadline:
            remaining = deadline - time.monotonic()
            rclpy.spin_once(node, timeout_sec=max(0.0, remaining))
        return predicate()

    def expect(data, topic, expected_status, service=None):
        fixes.clear()
        velocities.clear()
        references.clear()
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
            best = dict(fixes)['gnss/best']
            assert best.header == sample.header
            assert best.status == sample.status
            assert best.latitude == sample.latitude and best.longitude == sample.longitude
            assert list(best.position_covariance) == list(sample.position_covariance)
            assert best.position_covariance_type == sample.position_covariance_type
            assert math.isclose(sample.longitude, -123.76)
            if math.isnan(sample.altitude):
                assert math.isnan(best.altitude)
            else:
                assert best.altitude == sample.altitude
                assert math.isclose(sample.altitude, 30.0)
        return sample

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
        # The optional requests use separate VALSET frames so older firmware can reject
        # them without dropping the base navigation configuration.
        for key in (0x20910086, 0x209106b9):
            expected += ubx(6, 0x8a, bytes([0, 1, 0, 0]) + struct.pack('<IB', key, 1))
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
            '-p', 'velocity_frame_id:=test_enu',
            '-p', 'disable_uart1_nmea:=true', '-p', 'diagnostics_timeout:=1.0',
            '-p', 'diagnostic_updater.period:=0.2',
        ], start_new_session=True)
        expect_configuration()

        # The peer needs to discover the ROS subscribers before checking individual samples.
        for index in range(120):
            tow = 200 * index
            os.write(master, pvt(tow, 0, utc_flags=7) + eoe(tow))
            if wait_for(lambda: len({name for name, _ in fixes}) == 2 and
                        velocities and references, 0.15):
                break
        assert {name for name, _ in fixes} == {'gnss', 'gnss/best'}
        assert velocities and references
        wait_for(lambda: False, 0.15)

        fixed = NavSatStatus.STATUS_GBAS_FIX
        single = NavSatStatus.STATUS_FIX
        no_fix = NavSatStatus.STATUS_NO_FIX
        sample = expect(
            correction_input(30, 2) + pvt(40000, 2, utc_flags=7) + gga(4) +
            nav_sig(40000, 8) + nav_cov(40000) + eoe(40000), 'gnss/clas', fixed
        )
        assert wait_for(lambda: diagnostic_matches(
            DiagnosticStatus.OK, fix_mode='clas_fixed', matching_nav_sig='true', clas_used='true',
            correction_input_protocol='qzss_l6', correction_input_usage='used',
            correction_input_recent='true'
        ), 0.7), diagnostics[-1:]
        assert sample.position_covariance_type == NavSatFix.COVARIANCE_TYPE_KNOWN
        assert list(sample.position_covariance) == pytest.approx([
            4.0, 0.25, 0.5, 0.25, 1.0, -0.125, 0.5, -0.125, 9.0
        ])
        assert len(velocities) == len(references) == 1
        velocity, reference = velocities[0], references[0]
        assert velocity.header.stamp == reference.header.stamp == sample.header.stamp
        assert velocity.header.frame_id == 'test_enu'
        assert (velocity.vector.x, velocity.vector.y, velocity.vector.z) == pytest.approx(
            (2.1, -1.2, -0.3)
        )
        expected_utc = datetime(2025, 6, 7, 8, 9, 4, tzinfo=timezone.utc)
        assert reference.time_ref.sec == int(expected_utc.timestamp())
        assert reference.time_ref.nanosec == 997500000
        assert reference.header.stamp != reference.time_ref

        approximate = expect(
            nav_sig(40200, 4) + pvt(40200, 2) + nav_cov(40000) + eoe(40200),
            'gnss/fix', fixed,
        )
        assert approximate.position_covariance_type == NavSatFix.COVARIANCE_TYPE_APPROXIMATED
        assert list(approximate.position_covariance) == pytest.approx([
            0.04, 0.0, 0.0, 0.0, 0.04, 0.0, 0.0, 0.0, 0.16
        ])
        invalid = expect(pvt(40400, 1, utc_flags=3) + nav_cov(40400, valid=False) +
                         nav_sig(40400, 8) + eoe(40400), 'gnss', fixed)
        assert invalid.position_covariance_type == NavSatFix.COVARIANCE_TYPE_APPROXIMATED
        assert not references
        expect(pvt(40600, 0, False, utc_flags=7) + nav_cov(40600) + eoe(40600), 'gnss', no_fix)
        assert not velocities and len(references) == 1
        expect(nav_sig(40700, 8) + pvt(40800, 2) + eoe(40800), 'gnss/fix', fixed, 0)
        expect(pvt(41000, 2) + nav_sig(41000, 8, flags=0x80) + eoe(41000), 'gnss/fix', fixed)
        damaged = nav_sig(41200, 8)
        damaged = damaged[:-1] + bytes([damaged[-1] ^ 1])
        expect(pvt(41200, 2) + damaged + eoe(41200), 'gnss/fix', fixed, 0)

        sample = expect(pvt(41400, 0, utc_flags=7, second=60, fix_type=2) +
                        nav_cov(41400, east_variance=float('nan')) + eoe(41400), 'gnss', single)
        assert math.isnan(sample.altitude)
        assert sample.position_covariance_type == NavSatFix.COVARIANCE_TYPE_UNKNOWN
        assert not references and not velocities

        sample = expect(gga(1), 'gnss', single, NavSatStatus.SERVICE_GPS)
        assert sample.position_covariance_type == NavSatFix.COVARIANCE_TYPE_APPROXIMATED
        assert list(sample.position_covariance) == pytest.approx([
            16.0, 0.0, 0.0, 0.0, 16.0, 0.0, 0.0, 0.0, 64.0
        ])
        assert not references and not velocities
        sample = expect(gga(5, b'1.6'), 'gnss', fixed)
        assert sample.position_covariance_type == NavSatFix.COVARIANCE_TYPE_APPROXIMATED
        assert list(sample.position_covariance)[::4] == pytest.approx([64.0, 64.0, 256.0])
        sample = expect(gga(4, b'0.1'), 'gnss/fix', fixed)
        assert sample.position_covariance_type == NavSatFix.COVARIANCE_TYPE_APPROXIMATED
        assert list(sample.position_covariance)[::4] == pytest.approx([1.0, 1.0, 4.0])
        for hdop in (b'', b'invalid', b'0', b'-1', b'nan', b'inf', b'1e200'):
            sample = expect(gga(1, hdop), 'gnss', single)
            assert sample.position_covariance_type == NavSatFix.COVARIANCE_TYPE_UNKNOWN
            assert list(sample.position_covariance) == [0.0] * 9
        sample = expect(gga(0), 'gnss', no_fix)
        assert sample.position_covariance_type == NavSatFix.COVARIANCE_TYPE_UNKNOWN
        assert list(sample.position_covariance) == [0.0] * 9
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
