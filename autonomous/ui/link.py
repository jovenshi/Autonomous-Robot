"""Main-process side of the operator process: start it, build packets, send,
read commands (taps, keys and PS5 buttons) and the PS5 triggers and stick.

Nothing here can block or crash the control loop because of the display:
send() drops the packet when the one-slot queue is full, read_commands()
never waits, and both keep working if the display process has died.
pygame is never imported in the main process.
"""
import multiprocessing
import queue

from robot_types import ManualInput, UiCommand, UiPacket
from ui.screen import run_ui

# Commands the control loop acts on; NEXT_VIEW stays in the UI.
_MAIN_COMMANDS = (UiCommand.START, UiCommand.STOP, UiCommand.MODE_DRIVE,
                  UiCommand.MODE_INTERSECTION, UiCommand.MODE_SIGNS, UiCommand.MODE_MANUAL,
                  UiCommand.MODE_LANE, UiCommand.MODE_DRIVE_PAUSED, UiCommand.RECORD,
                  UiCommand.OVERRIDE)


def start_ui(cfg):
    # Starts the display process (spawn) -> (process, packet_q, cmd_q).
    ctx = multiprocessing.get_context("spawn")
    packet_q = ctx.Queue(maxsize=1)
    cmd_q = ctx.Queue(maxsize=cfg.UI_CMD_QUEUE_SIZE)
    packet_q.cancel_join_thread()        # never wait on a dead display at exit
    # run_ui imports config itself: the module cannot be sent to another
    # process, and main.py never changes it at runtime.
    process = ctx.Process(target=run_ui, args=(packet_q, cmd_q), name="ui", daemon=True)
    process.start()
    return process, packet_q, cmd_q


def stop_ui(process, cfg):
    # Ends the display process; called by shutdown after the motors stop.
    # SIGTERM lets it close the window cleanly; kill only if it doesn't.
    process.terminate()
    process.join(cfg.UI_STOP_TIMEOUT_S)
    if process.is_alive():
        process.kill()
        process.join(cfg.UI_STOP_TIMEOUT_S)


def make_ui_packet(sys, now, drive, motor, lane, road_yaw, imu, sign_vote, fps, overruns,
                   warnings, front, side, include_views, location=None, recording=None,
                   manual=False):
    # Arguments in UiPacket field order (state, stop_reason, mode and what the
    # behaviour is doing come from sys.behaviour). Numbers every loop; camera results (with their
    # views) only when include_views, so images go every UI_IMAGE_EVERY
    # loops. location: the LocationObs (every mode with a location), else None.
    # recording: RecordStatus or None; manual: driven by hand this loop.
    beh = sys.behaviour
    return UiPacket(
        t=now, state=beh.state, stop_reason=beh.stop_reason,
        drive=drive, motor=motor, lane=lane, road_yaw=road_yaw, imu=imu, sign_vote=sign_vote,
        fps=dict(fps), overruns=overruns, warnings=tuple(warnings),
        front=front if include_views else None, side=side if include_views else None,
        mode=beh.mode, location=location, recording=recording, manual=manual,
        state_t=beh.state_t, turn_direction=beh.turn_direction, turn_phase=beh.turn_phase,
        recovering=beh.recovering, finish_phase=beh.finish_phase,
        search_phase=beh.search_phase, override=beh.override,
    )


def send(packet_q, packet):
    # put_nowait; a full queue (display busy or dead) drops the packet.
    try:
        packet_q.put_nowait(packet)
    except (queue.Full, ValueError, OSError):    # ValueError/OSError: queue closed
        pass


def read_commands(cmd_q):
    # Every UI command waiting, without blocking: START, STOP, RECORD and the
    # modes (stick readings are dropped; read_ui keeps them).
    return read_ui(cmd_q)[0]


def read_ui(cmd_q):
    # Everything waiting, without blocking -> (commands, newest ManualInput or None).
    out, manual = [], None
    while True:
        try:
            item = cmd_q.get_nowait()
        except (queue.Empty, EOFError, OSError, ValueError):
            return out, manual
        if isinstance(item, ManualInput):
            manual = item
        elif item in _MAIN_COMMANDS:
            out.append(item)
