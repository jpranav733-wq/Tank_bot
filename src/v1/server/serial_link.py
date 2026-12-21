"""USB serial liveness probe and ESP32 command/telemetry link (115200 8N1)."""
import asyncio
import math
import os
import secrets
import select
import termios
import time
import tty


def _readline(fd, deadline):
    buffer = bytearray()
    while len(buffer) < 256:
        left = deadline - time.monotonic()
        if left <= 0 or not select.select([fd], [], [], left)[0]:
            break
        data = os.read(fd, 256 - len(buffer))
        if not data:
            break
        buffer.extend(data)
        if b'\n' in buffer:
            idx = buffer.index(b'\n')
            return bytes(buffer[:idx + 1])
    return None


def _drain_lines(fd, buffer):
    """Keep a partial frame across polls and reject corrupt or unbounded streams."""
    for _ in range(4):
        if not select.select([fd], [], [], 0)[0]:
            break
        chunk = os.read(fd, 512)
        if not chunk:
            raise OSError("serial peer closed")
        buffer.extend(chunk)
        while b'\n' in buffer:
            end = buffer.index(b'\n')
            if end > 255:
                raise OSError("oversized controller status")
            try:
                line = buffer[:end].decode('ascii').strip()
            except UnicodeDecodeError as exc:
                raise OSError("invalid serial data") from exc
            del buffer[:end + 1]
            if line:
                yield line
        if len(buffer) > 255:
            raise OSError("unterminated controller status")


def probe(fd, nonce, timeout=.35):
    termios.tcflush(fd, termios.TCIFLUSH)
    packet = f'PING {nonce}\n'.encode('ascii')
    if os.write(fd, packet) != len(packet):
        raise OSError('short ping')
    line = _readline(fd, time.monotonic() + timeout)
    return line == f'ACK {nonce}\n'.encode('ascii')


def format_command(seq, left_cmd, right_cmd, conveyor, elevator, actuator_cmd=None):
    base = f'CMD {seq} {int(left_cmd)} {int(right_cmd)} {int(bool(conveyor))} {int(bool(elevator))}'
    if actuator_cmd is None:
        return (base + '\n').encode('ascii')
    act_i = max(-1000, min(1000, int(actuator_cmd)))
    return f'{base} {act_i}\n'.encode('ascii')


def format_stop(seq):
    return f'STOP {seq}\n'.encode('ascii')


def format_caterpillar_drive(seq, left_pct, right_pct):
    l_v = max(-100, min(100, int(left_pct)))
    r_v = max(-100, min(100, int(right_pct)))
    return f'M,{int(seq)},{l_v},{r_v},{l_v},{r_v}\n'.encode('ascii')


def format_caterpillar_aux(conv_pct, elev_pct, act_pct=None):
    c_v = max(-100, min(100, int(conv_pct)))
    e_v = max(-100, min(100, int(elev_pct)))
    if act_pct is None:
        return f'A,{c_v},{e_v}\n'.encode('ascii')
    a_v = max(-100, min(100, int(act_pct)))
    return f'A,{c_v},{e_v},{a_v}\n'.encode('ascii')


def parse_telemetry(raw_line, expected_seq):
    try:
        text = raw_line.decode('ascii').strip()
    except UnicodeDecodeError:
        return None
    parts = text.split(' ')
    if len(parts) not in (13, 15) or parts[0] != 'TLM':
        return None
    try:
        seq = int(parts[1])
        if seq != expected_seq:
            return None
        nums = [float(v) for v in parts[2:12]]
        if any(not math.isfinite(v) for v in nums):
            return None
        fault_mask = int(parts[12])
        if fault_mask < 0:
            return None
        extra = {}
        if len(parts) == 15:
            act_a = float(parts[13])
            act_pos = float(parts[14])
            if not math.isfinite(act_a) or not math.isfinite(act_pos) or not 0.0 <= act_pos <= 1.0:
                return None
            extra['actuator_a'] = act_a
            extra['actuator_pos'] = act_pos
    except ValueError:
        return None
    return dict(
        left_rpm=nums[0],
        right_rpm=nums[1],
        conveyor_rpm=nums[2],
        elevator_rpm=nums[3],
        battery_v=nums[4],
        left_a=nums[5],
        right_a=nums[6],
        conveyor_a=nums[7],
        elevator_a=nums[8],
        temp_c=nums[9],
        fault_mask=fault_mask,
        **extra,
    )


def exchange_telemetry(fd, seq, cmd_tuple, armed, timeout=.25):
    if len(cmd_tuple) == 6:
        left_cmd, right_cmd, conveyor, elevator, act_cmd, stop_req = cmd_tuple
    else:
        left_cmd, right_cmd, conveyor, elevator, stop_req = cmd_tuple
        act_cmd = None
    packet = format_stop(seq) if (stop_req or not armed) else format_command(
        seq, left_cmd, right_cmd, conveyor, elevator, act_cmd
    )
    termios.tcflush(fd, termios.TCIFLUSH)
    if os.write(fd, packet) != len(packet):
        raise OSError('short command write')
    line = _readline(fd, time.monotonic() + timeout)
    if line is None:
        return None
    return parse_telemetry(line, seq)


def _write_packet(fd, packet):
    if os.write(fd, packet) != len(packet):
        raise OSError('short caterpillar write')


async def _caterpillar_session(fd, control, plant):
    """Process full status before each write. All serial I/O here is nonblocking."""
    plant.invalidate_link()
    termios.tcflush(fd, termios.TCIFLUSH)
    buffer = bytearray()
    connected_at = time.monotonic()
    last_stop = 0.0
    sequence = 0
    previous_state = None
    while True:
        now = time.monotonic()
        for line in _drain_lines(fd, buffer):
            if not plant.apply_caterpillar_line(line):
                raise OSError('malformed controller response')
            if line == 'ESP32_READY' and control.serial == 'online':
                raise OSError('controller restarted')
            # Latch even transient faults in a batch of multiple USB frames.
            if control.serial == 'online':
                control.tick(now, 0)
        if not plant.status_fresh():
            if control.serial == 'online' or now - connected_at >= 1.5:
                raise OSError('controller status timeout')
            if now - last_stop >= 0.25:
                _write_packet(fd, b'S\nH\n')
                last_stop = now
            await asyncio.sleep(0.02)
            continue

        control.serial = 'online'
        control.tick(now, 0)
        state = control.state
        if plant.reset_pending:
            if not plant.reset_sent:
                _write_packet(fd, b'R\n')
                plant.reset_sent = True
        elif state == 'ESTOP':
            if previous_state != state or not plant.esp_estop_reported:
                _write_packet(fd, b'E\n')
                last_stop = now
        elif state == 'ARMED' and not plant.stop_pending:
            sequence = (sequence + 1) & 0x7FFFFFFF
            left, right, conveyor, elevator, _ = plant.caterpillar_percentages()
            if plant.drive_test:
                _write_packet(fd, f'M,{sequence},{left},{right},0,0\n'.encode('ascii'))
            else:
                _write_packet(fd, format_caterpillar_drive(sequence, left, right)
                              + format_caterpillar_aux(conveyor, elevator, plant.actuator_percentage()))
        elif previous_state != state or now - last_stop >= 0.25:
            _write_packet(fd, b'S\nH\n')
            last_stop = now
        previous_state = state
        await asyncio.sleep(0.04)


async def monitor(path, control, plant=None):
    seq = 0
    while True:
        fd = None
        try:
            fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
            tty.setraw(fd)
            attr = termios.tcgetattr(fd)
            attr[4] = attr[5] = termios.B115200
            termios.tcsetattr(fd, termios.TCSANOW, attr)
            await asyncio.sleep(2)  # Some boards reboot when USB serial opens.
            protocol = getattr(plant, 'protocol', 'tlm') if plant is not None else 'ping'
            if protocol == 'tlm':
                hello = asyncio.create_task(
                    asyncio.to_thread(probe, fd, secrets.token_hex(4))
                )
                try:
                    if not await asyncio.shield(hello):
                        continue
                except asyncio.CancelledError:
                    await asyncio.gather(hello, return_exceptions=True)
                    raise
            elif protocol == 'caterpillar':
                await _caterpillar_session(fd, control, plant)

            while True:
                if plant is None:
                    # Finish the bounded read before releasing its file descriptor.
                    heartbeat = asyncio.create_task(asyncio.to_thread(probe, fd, secrets.token_hex(4)))
                    try:
                        healthy = await asyncio.shield(heartbeat)
                    except asyncio.CancelledError:
                        await asyncio.gather(heartbeat, return_exceptions=True)
                        raise
                    if not healthy:
                        break
                    control.serial = 'online'
                    await asyncio.sleep(.3)
                else:
                    seq = (seq + 1) & 0x7FFFFFFF
                    control.tick(time.monotonic(), 0)
                    cmd_tuple = plant.command_tuple()
                    armed = control.state == 'ARMED'
                    step_io = asyncio.create_task(
                        asyncio.to_thread(exchange_telemetry, fd, seq, cmd_tuple, armed)
                    )
                    try:
                        tlm = await asyncio.shield(step_io)
                    except asyncio.CancelledError:
                        await asyncio.gather(step_io, return_exceptions=True)
                        raise
                    if tlm is None:
                        break
                    plant.apply_telemetry(tlm)
                    control.serial = 'online'
                    control.tick(time.monotonic(), 0)
                    await asyncio.sleep(.025)
        except (OSError, termios.error):
            pass
        finally:
            control.serial = 'offline'
            control.lost('ESP32 heartbeat lost')
            if plant is not None:
                plant.invalidate_link()
            if fd is not None:
                if getattr(plant, 'protocol', None) == 'caterpillar':
                    try:
                        _write_packet(fd, b'E\n' if control.state == 'ESTOP' else b'S\n')
                    except OSError:
                        pass  # The independent board watchdog must also stop a lost link.
                os.close(fd)
        await asyncio.sleep(1)
