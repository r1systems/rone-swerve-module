import sys
from setuptools import Extension, setup

setup(ext_modules=[Extension(
    "rone_swerve._native",
    sources=["core/src/rone.c", "core/python/module.c"],
    include_dirs=["core/include"],
    libraries=[] if sys.platform == "win32" else ["m"],
    extra_compile_args=[] if sys.platform == "win32" else ["-std=c99", "-Wall", "-Wextra"],
)])

