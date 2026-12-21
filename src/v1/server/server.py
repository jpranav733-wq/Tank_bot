import argparse
import asyncio
import contextlib
import hmac
import json
import logging
import os
import time
from server.control import Control, config, decode
from server.esp32_plant import Esp32Plant
from server.serial_link import monitor


def token():
    value = os.environ.get('ROVER_TOKEN', '')
    if len(value) < 24 or not value.isascii():
        raise ValueError('set ROVER_TOKEN to a shared random ASCII secret (24+ characters)')
    return value


async def send(writer, obj):
    writer.write(json.dumps(obj, allow_nan=False).encode() + b'\n')
    await asyncio.wait_for(writer.drain(), 1)


class Service:
    def __init__(self, secret, plant=None, mode='simulation'):
        self.secret = secret
        self.control = Control(plant=plant, mode=mode)
        self.owner = None

    async def client(self, reader, writer):
        try:
            auth = decode(await asyncio.wait_for(reader.readline(), 3))
            candidate = auth.get('token')
            if (set(auth) != {'token'} or type(candidate) is not str or not candidate.isascii()
                    or not hmac.compare_digest(candidate, self.secret) or self.owner is not None):
                await send(writer, {'ok': False, 'error': 'unauthorized or occupied'})
                return
            self.owner = writer
            await send(writer, {'ok': True, **self.control.snapshot()})
            previous = 0
            while line := await asyncio.wait_for(reader.readline(), 3):
                ident = None
                try:
                    msg = decode(line)
                    ident = msg.get('id')
                    if type(ident) is not int or not previous < ident < 2**53:
                        ident = None
                        raise ValueError('expected increasing integer id')
                    previous = ident
                    self.control.apply(msg, time.monotonic())
                    result = {'ok': True}
                except (ValueError, RecursionError) as exc:
                    self.control.lost('invalid command')
                    logging.warning('Rejected command: %s', exc)
                    result = {'ok': False, 'error': str(exc)}
                await send(writer, dict(id=ident, **result, **self.control.snapshot()))
        except (ValueError, RecursionError, OSError, asyncio.TimeoutError):
            pass
        finally:
            if self.owner is writer:
                self.control.lost('operator link lost')
                self.owner = None
            writer.close()
            with contextlib.suppress(OSError):
                await writer.wait_closed()

    async def clock(self):
        last = time.monotonic()
        while True:
            await asyncio.sleep(.025)
            now = time.monotonic()
            self.control.tick(now, now - last)
            last = now


async def main(settings):
    plant = None
    if settings['mode'] == 'esp32':
        hw = settings['hardware']
        proto = hw.get('protocol', 'caterpillar')
        plant = Esp32Plant(
            max_track_rpm=hw['max_track_rpm'],
            max_mech_rpm=hw['max_mech_rpm'],
            wheel_separation_units=hw['wheel_separation_units'],
            protocol=proto,
            drive_test=hw.get('drive_test', False),
            has_encoders=hw.get('has_encoders', proto == 'tlm'),
            conveyor_speed_pct=hw.get('conveyor_speed_pct', 100),
            elevator_speed_pct=hw.get('elevator_speed_pct', 100),
            actuator_speed_pct=hw.get('actuator_speed_pct', 100),
        )
    service = Service(token(), plant=plant, mode=settings['mode'])
    server = await asyncio.start_server(service.client, '127.0.0.1', settings['port'], limit=2048)
    jobs = [service.clock(), server.serve_forever()]
    if settings['serial_device']:
        service.control.serial = 'offline'
        jobs.append(monitor(settings['serial_device'], service.control, plant))
    logging.info('%s mode listening on loopback port %s', settings['mode'].capitalize(), settings['port'])
    async with server:
        await asyncio.gather(*jobs)


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--config', default='server/configuration/simulation.json')
    args = parser.parse_args()
    logging.basicConfig(level=logging.INFO, format='%(asctime)s %(levelname)s %(message)s')
    try:
        asyncio.run(main(config(args.config)))
    except KeyboardInterrupt:
        pass
