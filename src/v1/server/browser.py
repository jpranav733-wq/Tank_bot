"""Loopback web interface. Run instead of the TCP server."""
import argparse
import secrets
from server.auth import verify_password
import asyncio
import hmac
import os
from pathlib import Path
import threading
import time

from aiohttp import web
from server.server import Service, token, Esp32Plant, monitor, config

ROOT = Path(__file__).resolve().parents[1] / 'web'
HOST = '127.0.0.1:8080'


def capture(source, frames, name):
    import cv2
    while True:
        camera = cv2.VideoCapture(int(source) if source.isdecimal() else source)
        try:
            while camera.isOpened():
                ok, image = camera.read()
                if not ok:
                    break
                if image.shape[1] > 800:
                    image = cv2.resize(image, (800, round(800*image.shape[0]/image.shape[1])))
                ok, jpg = cv2.imencode('.jpg', image, [cv2.IMWRITE_JPEG_QUALITY, 75])
                if ok:
                    frames[name] = time.monotonic(), jpg.tobytes()
                time.sleep(.06)
        finally:
            camera.release()
        time.sleep(2)


def make_service(settings):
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
    return Service(secrets.token_hex(32), plant=plant, mode=settings['mode'])


def create_app(settings):
    service = make_service(settings)
    control = service.control
    frames = {}

    async def background(app):
        jobs = [asyncio.create_task(service.clock())]
        if settings['serial_device']:
            control.serial = 'offline'
            plant = control.rover if settings['mode'] == 'esp32' else None
            jobs.append(asyncio.create_task(monitor(settings['serial_device'], control, plant)))
        for name in ('front', 'material'):
            source = os.getenv(name.upper()+'_CAMERA')
            if source:
                threading.Thread(target=capture, args=(source, frames, name), daemon=True).start()
        try:
            yield
        finally:
            control.lost('server shutdown')
            for job in jobs:
                job.cancel()
            await asyncio.gather(*jobs, return_exceptions=True)

    def valid(value):
        return isinstance(value, str) and hmac.compare_digest(value.encode(), service.secret.encode())

    async def socket(request):
        if request.headers.get('Origin') != 'http://'+HOST:
            raise web.HTTPForbidden()
        ws = web.WebSocketResponse(max_msg_size=1024, compress=False)
        await ws.prepare(request)
        try:
            auth = await ws.receive_json(timeout=5)
            if (not isinstance(auth, dict)
                    or service.owner
                    or not await asyncio.to_thread(verify_password, auth.get('token'))
                    or service.owner):
                await ws.send_json({'error':'Incorrect password or another operator connected'})
                return ws
            service.owner = ws
            service.secret = secrets.token_hex(32)
            await ws.send_json({'session': service.secret})
            seq = 0
            while True:
                start = time.monotonic()
                await asyncio.wait_for(ws.send_json(dict(seq=seq, **control.snapshot())), .2)
                msg = await ws.receive_json(timeout=.3)
                if not isinstance(msg, dict) or type(msg.get('id')) is not int or msg['id'] != seq:
                    break
                if time.monotonic()-start > .3:
                    break
                if msg.get('op') == 'drive':
                    keys = msg.pop('keys', None)
                    if not isinstance(keys, str) or set(keys)-set('wasdcrf') or len(msg)!=2:
                        break
                    a = int('w' in keys)-int('s' in keys)
                    b = int('d' in keys)-int('a' in keys)
                    scale = .10/max(1,abs(a)+abs(b))
                    msg.update(forward=a*scale, turn=b*scale, conveyor='c' in keys,
                               elevator='c' in keys, conveyor_speed=.10, elevator_speed=.10,
                               actuator=.10*(int('r' in keys)-int('f' in keys)))
                try:
                    control.apply(msg, time.monotonic())
                except ValueError as exc:
                    control.lost('command rejected')
                    await ws.send_json({'error':str(exc)})
                    break
                seq += 1
        except (ValueError, TypeError, TimeoutError, asyncio.TimeoutError, ConnectionError):
            pass
        finally:
            if service.owner is ws:
                control.lost('browser disconnected')
                service.owner = None
                service.secret = secrets.token_hex(32)
        return ws

    async def camera(request):
        if not valid(request.headers.get('X-Rover-Token')):
            raise web.HTTPForbidden()
        stamp, data = frames.get(request.match_info['name'], (0,None))
        if not data or time.monotonic()-stamp > .7:
            raise web.HTTPServiceUnavailable()
        return web.Response(body=data, content_type='image/jpeg')

    async def files(request):
        name = request.path[1:] or 'index.html'
        if name not in ('index.html','style.css','controls.js','digital_twin.js','model.json','mesh.bin'):
            raise web.HTTPNotFound()
        return web.FileResponse(ROOT/name)

    @web.middleware
    async def secure(request, handler):
        if request.host != HOST:
            raise web.HTTPForbidden()
        response = await handler(request)
        if not response.prepared:
            response.headers.update({'Cache-Control':'no-store','X-Frame-Options':'DENY',
                'Content-Security-Policy':"default-src 'self'; connect-src 'self' ws://127.0.0.1:8080; img-src 'self' blob:; frame-ancestors 'none'; base-uri 'none'"})
        return response

    app = web.Application(middlewares=[secure])
    app.cleanup_ctx.append(background)
    app.router.add_get('/ws',socket)
    app.router.add_get('/camera/{name}',camera)
    app.router.add_get('/{file:.*}',files)
    return app


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--config',default='server/configuration/simulation.json')
    args = parser.parse_args()
    web.run_app(create_app(config(args.config)),host='127.0.0.1',port=8080,access_log=None)
