# -*- coding: utf-8 -*-

name = "yaps"

version = "0.3.0"

description = "YAPS - Yet Another Particle Solver (Houdini HDK SOPs)."

authors = []  # TODO: your studio username(s)

# An HDK plug-in only loads in the Houdini build it was compiled against,
# so build one variant per Houdini version in use (same as houdini_plugins).
variants = [
    ["houdini-21.0.792"],
    ["houdini-22.0.466"],
]


def commands():
    # Houdini picks up {root}/houdini/dso (and otls/, config/ later)
    env.HOUDINI_PATH.append("{root}/houdini")
