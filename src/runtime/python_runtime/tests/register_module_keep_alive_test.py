# Copyright (c) 2023, AgiBot Inc.
# All rights reserved.

import gc
from pathlib import Path
import sys
import tempfile
import threading
import weakref

if len(sys.argv) > 1:
    sys.path.insert(0, sys.argv[1])

import aimrt_python_runtime as rt


class TrackingModule(rt.ModuleBase):
    def __init__(self, name: str, events: list):
        super().__init__()
        self._name = name
        self._events = events

    def Info(self) -> rt.ModuleInfo:
        info = rt.ModuleInfo()
        info.name = self._name
        self._events.append((self._name, "Info"))
        return info

    def Initialize(self, core: rt.CoreRef) -> bool:
        self._events.append((self._name, "Initialize"))
        return True

    def Start(self) -> bool:
        self._events.append((self._name, "Start"))
        return True

    def Shutdown(self) -> None:
        self._events.append((self._name, "Shutdown"))


def _write_cfg(td: str) -> str:
    cfg_path = Path(td) / "cfg.yaml"
    cfg_path.write_text("aimrt:\n  log:\n    core_lvl: Warn\n", encoding="utf-8")
    return str(cfg_path)


def _register_and_get_weakref(core: rt.Core, name: str, events: list) -> weakref.ref:
    mod = TrackingModule(name, events)
    core.RegisterModule(mod)
    return weakref.ref(mod)


def test_temporary_modules_full_lifecycle_and_release() -> None:
    events = []
    with tempfile.TemporaryDirectory() as td:
        opts = rt.CoreOptions()
        opts.cfg_file_path = _write_cfg(td)

        core = rt.Core()
        ref_a = _register_and_get_weakref(core, "mod_a", events)
        ref_b = _register_and_get_weakref(core, "mod_b", events)
        gc.collect()

        assert ref_a() is not None, "registered module mod_a was collected prematurely"
        assert ref_b() is not None, "registered module mod_b was collected prematurely"

        core.Initialize(opts)
        start_thread = threading.Thread(target=core.Start)
        start_thread.start()
        core.Shutdown()
        start_thread.join(timeout=5.0)
        assert not start_thread.is_alive(), "Core.Start() did not exit after Shutdown()"

        del core
        gc.collect()
        assert ref_a() is None, "registered module mod_a leaked after Core destruction"
        assert ref_b() is None, "registered module mod_b leaked after Core destruction"

    for name in ("mod_a", "mod_b"):
        for phase in ("Info", "Initialize", "Start", "Shutdown"):
            assert (name, phase) in events, f"missing {(name, phase)} in {events}"


def test_core_destructor_without_explicit_shutdown() -> None:
    events = []
    with tempfile.TemporaryDirectory() as td:
        opts = rt.CoreOptions()
        opts.cfg_file_path = _write_cfg(td)

        core = rt.Core()
        ref = _register_and_get_weakref(core, "auto_shutdown", events)
        gc.collect()
        assert ref() is not None

        core.Initialize(opts)
        del core
        gc.collect()
        assert ref() is None, "registered module leaked after implicit Core destructor"

    assert ("auto_shutdown", "Initialize") in events
    assert ("auto_shutdown", "Shutdown") in events


def test_register_none_raises() -> None:
    core = rt.Core()
    try:
        core.RegisterModule(None)
    except Exception:
        return
    raise AssertionError("RegisterModule(None) should raise an exception")


def main() -> None:
    test_temporary_modules_full_lifecycle_and_release()
    test_core_destructor_without_explicit_shutdown()
    test_register_none_raises()
    print("ALL register_module_keep_alive_test CHECKS PASSED")


if __name__ == "__main__":
    main()
