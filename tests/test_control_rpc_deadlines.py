"""Real queued SDK worker entry points with in-memory transports."""
import importlib.util
from pathlib import Path
from queue import Queue
import sys
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

ROOT = Path(__file__).resolve().parents[1]


@pytest.mark.parametrize("model", ["r1", "as2w"])
def test_expired_velocity_cannot_reach_sdk_after_worker_queue_wait(model, monkeypatch):
    path = ROOT / "unitree" / model / "rpc_proxy.py"
    spec = importlib.util.spec_from_file_location("worker_under_test", path)
    worker = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(worker)
    client = Mock()
    client.SetVelocity.return_value = client.Move.return_value = 0
    for module, attrs in {
        "common.logsafe": {"install": lambda **kwargs: None},
        "unitree_sdk2py.core.channel": {"ChannelFactoryInitialize": lambda *args: None},
        "unitree_sdk2py.h2.loco.h2_loco_client": {"LocoClient": lambda: client},
        "unitree_sdk2py.r1.arm.r1_arm_client": {"ArmClient": Mock},
        "unitree_sdk2py.g1.audio.g1_audio_client": {"AudioClient": Mock},
        "unitree_sdk2py.as2.sport.sport_client": {"SportClient": lambda: client},
    }.items():
        monkeypatch.setitem(sys.modules, module, SimpleNamespace(**attrs))
    from common import logsafe
    monkeypatch.setattr(logsafe, "install", lambda **kwargs: None)
    monkeypatch.setattr(worker, "time", SimpleNamespace(monotonic=lambda: 1., sleep=lambda _: None))
    commands, results = Queue(), Queue()
    if model == "r1":
        for i, deadline in enumerate((999, 1025)):
            commands.put(dict(client="loco", method="SetVelocity", args=[.2, 0., 0., 1.],
                              seq=i, expires_at_ms=deadline))
        commands.put(None)
        worker._rpc_worker(commands, results, "")
        args = client.SetVelocity.call_args.args
        assert client.SetVelocity.call_count == 1
        assert args[:3] == (.2, 0., 0.)
        assert args[3] == pytest.approx(.025)
    else:
        commands.put((1, "Move", (.4, 0., 0.), 999))
        commands.put((2, "Move", (.2, 0., 0.), 1025))
        commands.put(None)
        worker._serve(commands, results, "", "sport")
        client.Move.assert_called_once_with(.2, 0., 0.)
