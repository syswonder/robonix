# SPDX-License-Identifier: Apache-2.0
# -*- coding: utf-8 -*-
"""JAKA SDK (jkrc) loader: selects the binary directory by platform, injects
sys.path, and preloads dependency libraries.

Directory layout:
  arm/jaka_sdk/windows/            jkrc.pyd + jakaAPI.dll
  arm/jaka_sdk/aarch64-linux-gnu/  jkrc.so + libjakaAPI.so
  arm/jaka_sdk/x86_64-linux-gnu/   jkrc.so + libjakaAPI.so

Usage: `import arm.jaka_sdk` before `import jkrc`; importing this module
performs the injection, so there is no need to manipulate sys.path /
LD_LIBRARY_PATH manually.
"""
import ctypes
import os
import platform
import sys

if sys.platform == "win32":
    _SUBDIR = "windows"
elif sys.platform.startswith("linux"):
    _SUBDIR = {"aarch64": "aarch64-linux-gnu", "x86_64": "x86_64-linux-gnu"}.get(
        platform.machine()
    )
else:
    _SUBDIR = None

if _SUBDIR is None:
    raise ImportError(
        f"JAKA SDK does not support the current platform: "
        f"{sys.platform}/{platform.machine()}"
    )

_SDK_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), _SUBDIR)
if not os.path.isdir(_SDK_DIR):
    raise ImportError(
        f"JAKA SDK directory is missing: {_SDK_DIR} "
        "(download the matching platform SDK from the JAKA website and place it here)"
    )

sys.path.insert(0, _SDK_DIR)

if sys.platform == "win32":
    os.add_dll_directory(_SDK_DIR)
else:
    # jkrc.so depends on libjakaAPI.so (no RPATH); preload it by absolute path
    # to avoid relying on LD_LIBRARY_PATH, and also set the environment
    # variable so child processes spawned by this process can find it.
    ctypes.CDLL(os.path.join(_SDK_DIR, "libjakaAPI.so"))
    os.environ["LD_LIBRARY_PATH"] = os.pathsep.join(
        p for p in (_SDK_DIR, os.environ.get("LD_LIBRARY_PATH", "")) if p
    )
