import argparse
import asyncio
import binascii
import struct
from bleak import BleakClient, BleakScanner
from bleak.exc import BleakError


def uuid(short):
    return f"61d5e{short:03x}-75c9-4db5-9f18-6dddfc58098a"


async def item(queue):
    return bytes(await asyncio.wait_for(queue.get(), 25))


async def record(queue):
    start = await item(queue)
    assert len(start) == 11 and start[0] == 1, start.hex()
    tx, size = struct.unpack_from("<QH", start, 1)
    raw = bytearray()
    while True:
        packet = await item(queue)
        assert struct.unpack_from("<Q", packet, 1)[0] == tx
        if packet[0] == 2:
            assert struct.unpack_from("<H", packet, 9)[0] == len(raw)
            raw.extend(packet[11:])
        else:
            assert packet[0] == 3 and len(packet) == 17
            crc, status = struct.unpack_from("<Ii", packet, 9)
            assert status == 0 and len(raw) == size and binascii.crc32(raw) == crc
            return tx, crc, bytes(raw)


async def verify(args):
    device = await BleakScanner.find_device_by_filter(
        lambda d, a: uuid(0x801) in a.service_data and
        (args.address is None or d.address.upper() == args.address.upper()), timeout=15)
    assert device, "ProjectAox Service Data advertisement not found"
    print("Product discovery PASS", device.address, flush=True)
    async with BleakClient(device, pair=True, timeout=25, winrt={"use_cached_services": False}) as c:
        inventory = {s.uuid: sorted(x.uuid for x in s.characteristics)
                     for s in c.services if s.uuid.startswith("61d5e")}
        expected = {0x821: [0x822, 0x823, 0x826, 0x827], 0x831: [0x832, 0x833, 0x834, 0x835],
                    0x841: [0x842, 0x843, 0x847], 0x851: [0x852, 0x853]}
        assert inventory == {uuid(s): sorted(map(uuid, ids)) for s, ids in expected.items()}, inventory
        print("Four services and 13 characteristics PASS", flush=True)
        assert bytes(await c.read_gatt_char(uuid(0x827))) == bytes([1])
        t1 = struct.unpack("<QQ", await c.read_gatt_char(uuid(0x826)))
        t2 = struct.unpack("<QQ", await c.read_gatt_char(uuid(0x826)))
        assert t1[0] == t2[0] and t1[1] <= t2[1]
        print("Storage state and independent clock PASS", flush=True)
        setting = uuid(0x834)
        if args.indicator is not None:
            assert (await c.read_gatt_char(setting))[0] == args.indicator
            print("Persisted in-flight setting readback PASS", flush=True)
        if args.defaults:
            assert bytes(await c.read_gatt_char(setting)) == bytes([1])
            assert bytes(await c.read_gatt_char(uuid(0x832))) == bytes([0])
            print("Default indicators and automatic listening PASS", flush=True)
        # Zephyr restores CCC for bonded peers. Explicitly disarm it before the negative test.
        await c.start_notify(uuid(0x835), lambda *_: None)
        await c.stop_notify(uuid(0x835))
        original = (await c.read_gatt_char(setting))[0]
        value = struct.pack("<HB", 31, 1 - original)
        try:
            await c.write_gatt_char(setting, value, response=True)
        except BleakError:
            pass
        else:
            raise AssertionError("Write without Control Result subscription succeeded")
        results = asyncio.Queue()
        await c.start_notify(uuid(0x835), lambda _, b: results.put_nowait(b))
        try:
            await c.write_gatt_char(setting, value, response=True)
            assert await item(results) == struct.pack("<HBB", 31, 3, 0)
            assert (await c.read_gatt_char(setting))[0] == 1 - original
        finally:
            await c.write_gatt_char(setting, struct.pack("<HB", 32, original), response=True)
            assert await item(results) == struct.pack("<HBB", 32, 3, 0)
        print("Settings CCC admission and asynchronous result PASS", flush=True)
        if args.settings_pressure:
            async def write_indicator(request_id, level):
                await c.write_gatt_char(setting, struct.pack("<HB", request_id, level), response=True)

            await write_indicator(0x7101, 1 - original)
            assert await item(results) == struct.pack("<HBB", 0x7101, 3, 9)
            assert (await c.read_gatt_char(setting))[0] == original
            await write_indicator(0x7100, original)
            await asyncio.sleep(0.1)
            for req_id in range(0x7102, 0x7106):
                await write_indicator(req_id, original)
            try:
                await write_indicator(0x7106, 1 - original)
            except BleakError:
                assert c.is_connected
            else:
                raise AssertionError("Full settings queue accepted a sixth request")
            for req_id in (0x7100, 0x7102, 0x7103, 0x7104, 0x7105):
                assert await item(results) == struct.pack("<HBB", req_id, 3, 0)
            assert (await c.read_gatt_char(setting))[0] == original
            print("Write failure, queue full, ordered results and preserved setting PASS", flush=True)
        if args.name_limits:
            name_char = uuid(0x833)
            saved_name = bytes(await c.read_gatt_char(name_char))
            limit = min(26, c.mtu_size - 5)
            if args.mtu:
                assert c.mtu_size == args.mtu, c.mtu_size
            candidate = ("测" * (limit // 3) + "x" * (limit % 3)).encode()
            for invalid in (b"a" * 27, b"b" * 24 + "测".encode(), b"bad\x00", b"\xed\xa0\x80",
                            b"\xc0\x80", b"\xf4\x90\x80\x80", b"\xe4\xb8"):
                try:
                    await c.write_gatt_char(name_char, struct.pack("<H", 70) + invalid, response=True)
                except BleakError:
                    assert bytes(await c.read_gatt_char(name_char)) == saved_name
                else:
                    raise AssertionError(f"Invalid name accepted: {invalid.hex()}")
            try:
                await c.write_gatt_char(name_char, struct.pack("<H", 71) + candidate, response=True)
                assert await item(results) == struct.pack("<HBB", 71, 2, 0)
                assert bytes(await c.read_gatt_char(name_char)) == candidate
            finally:
                await c.write_gatt_char(name_char, struct.pack("<H", 72) + saved_name, response=True)
                assert await item(results) == struct.pack("<HBB", 72, 2, 0)
                assert bytes(await c.read_gatt_char(name_char)) == saved_name
            print(f"Name limit {limit} bytes at MTU {c.mtu_size}, invalid UTF-8 and restore PASS", flush=True)
        if args.expect_empty:
            stream = asyncio.Queue()
            await c.start_notify(uuid(0x852), lambda _, b: stream.put_nowait(b))
            try:
                packet = await asyncio.wait_for(stream.get(), 3)
            except asyncio.TimeoutError:
                print("No pending stream packet observed in 3 s PASS", flush=True)
            else:
                raise AssertionError(f"Unexpected pending packet after reboot: {packet.hex()}")
        if args.sync:
            stream = asyncio.Queue()
            await c.start_notify(uuid(0x852), lambda _, b: stream.put_nowait(b))
            tx, crc, raw = await record(stream)
            assert raw[1] == 4 and struct.unpack_from("<H", raw, 2)[0] == 32
            assert struct.unpack_from("<I", raw, 28)[0] == binascii.crc32(raw[:28] + raw[32:])
            await c.write_gatt_char(uuid(0x853), struct.pack("<BQI", 5, tx, 0), response=True)
            tx2, crc2, raw2 = await record(stream)
            assert tx != tx2 and crc2 == crc and raw2 == raw
            # A stale ACK and a matching transaction with an invalid CRC must
            # leave the current transaction eligible for the subsequent NACK.
            await c.write_gatt_char(uuid(0x853), struct.pack("<BQI", 4, tx, crc), response=True)
            await c.write_gatt_char(uuid(0x853), struct.pack("<BQI", 4, tx2, crc ^ 1), response=True)
            await c.write_gatt_char(uuid(0x853), struct.pack("<BQI", 5, tx2, 0), response=True)
            tx3, crc3, raw3 = await record(stream)
            assert tx3 not in (tx, tx2) and crc3 == crc and raw3 == raw
            await c.stop_notify(uuid(0x852))
            await c.write_gatt_char(uuid(0x853), struct.pack("<BQI", 4, tx3, crc), response=True)
            print("Stale ACK, bad CRC and subsequent valid NACK PASS", flush=True)
            print("Raw record, both CRCs, fresh-transaction retry and ACK write without CCC PASS", flush=True)

        if args.listen:
            listen = uuid(0x842)
            original = (await c.read_gatt_char(listen))[0]
            listen_results = asyncio.Queue()
            await c.start_notify(uuid(0x843), lambda _, b: listen_results.put_nowait(b))
            try:
                await c.write_gatt_char(listen, struct.pack("<HB", 41, 1 - original), response=True)
                assert await item(listen_results) == struct.pack("<HBB", 41, 1, 0)
                assert (await c.read_gatt_char(listen))[0] == 1 - original
            finally:
                await c.write_gatt_char(listen, struct.pack("<HB", 42, original), response=True)
                assert await item(listen_results) == struct.pack("<HBB", 42, 1, 0)
            print("Listening start/stop commands and observed state PASS", flush=True)
        if args.maintenance:
            # Dedicated simulated-battery image only. This erases the board.
            system = asyncio.Queue()
            await c.start_notify(uuid(0x823), lambda _, b: system.put_nowait(b))
            listen = uuid(0x842)
            controls = asyncio.Queue()
            await c.start_notify(uuid(0x843), lambda _, b: controls.put_nowait(b))
            await c.write_gatt_char(listen, struct.pack("<HB", 61, 1), response=True)
            assert await item(controls) == struct.pack("<HBB", 61, 1, 0)
            stream = asyncio.Queue()
            await c.start_notify(uuid(0x852), lambda _, b: stream.put_nowait(b))
            # Leave a transaction unconfirmed while capturing.
            tx, crc, raw = await record(stream)
            if raw[32:] != bytes([0x12, 0x34, 0x56]):
                raise RuntimeError("Missing bench fixture")
            await c.write_gatt_char(uuid(0x822), struct.pack("<HB", 62, 1), response=True)
            assert await item(system) == struct.pack("<HBB", 62, 1, 7)
            assert (await c.read_gatt_char(listen))[0] == 1
            tx2, _, replay = await record(stream)
            assert tx2 != tx and replay == raw
            print("Low battery rejection preserves listening and replays pending record PASS", flush=True)
            await c.write_gatt_char(setting, struct.pack("<HB", 63, 1 - original), response=True)
            await c.write_gatt_char(uuid(0x822), struct.pack("<HB", 64, 1), response=True)
            for target, payload in [(listen, struct.pack("<HB", 65, 1)),
                                    (setting, struct.pack("<HB", 66, original)),
                                    (uuid(0x822), struct.pack("<HB", 67, 3)),
                                    (uuid(0x853), struct.pack("<BQI", 4, tx2, crc))]:
                try:
                    await c.write_gatt_char(target, payload, response=True)
                except BleakError:
                    continue
                raise AssertionError(f"Conflicting operation admitted on {target}")
            assert await item(results) == struct.pack("<HBB", 63, 3, 0)
            assert await item(system) == struct.pack("<HBB", 64, 1, 0)
            assert (await c.read_gatt_char(listen))[0] == 0
            assert (await c.read_gatt_char(setting))[0] == 1 - original
            assert (await c.read_gatt_char(uuid(0x827)))[0] == 1
            # Inject a stale response after admission reopens.
            await c.write_gatt_char(uuid(0x853), struct.pack("<BQI", 4, tx2, crc), response=True)
            try:
                extra = await asyncio.wait_for(stream.get(), 1)
            except asyncio.TimeoutError:
                pass
            else:
                raise AssertionError(f"Old transaction continued after format: {extra.hex()}")
            print("Format with active capture, pending sync, settings and competing writes PASS", flush=True)
            await c.write_gatt_char(uuid(0x822), struct.pack("<HB", 68, 2), response=True)
            assert await item(system) == struct.pack("<HBB", 68, 2, 1)
            for _ in range(40):
                if not c.is_connected:
                    break
                await asyncio.sleep(0.2)
            assert not c.is_connected
            print("Factory reset prepared and disconnected PASS", flush=True)
        if args.disconnect_write or args.drain_shutdown:
            # Hold a real preference in the bench writer through disconnect or power-off.
            indicator = uuid(0x834)
            before = (await c.read_gatt_char(indicator))[0]
            if args.disconnect_write:
                await c.write_gatt_char(indicator, struct.pack("<HB", 0x7100, 1 - before), response=True)
                await c.disconnect()
                print(f"Disconnected after acceptance, verify indicator {1 - before} on reconnect", flush=True)
                return
        if args.shutdown or args.drain_shutdown:
            system = asyncio.Queue()
            await c.start_notify(uuid(0x823), lambda _, b: system.put_nowait(b))
            if args.drain_shutdown:
                await c.write_gatt_char(indicator, struct.pack("<HB", 0x7100, 1 - before), response=True)
            await c.write_gatt_char(uuid(0x822), struct.pack("<HB", 51, 3), response=True)
            if args.drain_shutdown:
                assert await item(results) == struct.pack("<HBB", 0x7100, 3, 0)
            assert await item(system) == struct.pack("<HBB", 51, 3, 1)
            for _ in range(40):
                if not c.is_connected:
                    break
                await asyncio.sleep(0.2)
            assert not c.is_connected, "No disconnect following shutdown"
            print("Shutdown preparation notification and disconnect PASS", flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="ProjectAox bench BLE smoke test. May pair the PC with the test board.")
    parser.add_argument("--address")
    parser.add_argument("--defaults", action="store_true")
    parser.add_argument("--indicator", type=int, choices=[0, 1])
    parser.add_argument("--disconnect-write", action="store_true", help="Disconnect after settings admission")
    parser.add_argument("--drain-shutdown", action="store_true", help="Shutdown while a setting is pending")
    parser.add_argument("--name-limits", action="store_true")
    parser.add_argument("--settings-pressure", action="store_true",
                        help="Requires the dedicated maintenance firmware with failure injection")
    parser.add_argument("--mtu", type=int, help="Assert negotiated MTU during name tests")
    parser.add_argument("--sync", action="store_true", help="Requires a pending bench record")
    parser.add_argument("--expect-empty", action="store_true")
    parser.add_argument("--listen", action="store_true")
    parser.add_argument("--shutdown", action="store_true")
    parser.add_argument("--maintenance", action="store_true",
                        help="Destructive. Dedicated bench image with simulated battery only")
    options = parser.parse_args()
    if sum([options.maintenance, options.shutdown, options.disconnect_write, options.drain_shutdown]) > 1:
        parser.error("Select at most one termination scenario")
    if options.maintenance and (options.sync or options.expect_empty):
        parser.error("Run the destructive maintenance scenario separately")
    if not __debug__:
        parser.error("Assertions must be enabled for BLE verification")
    asyncio.run(verify(options))

