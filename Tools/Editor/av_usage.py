# Copyright AetherVoxel. All rights reserved.
"""
av_usage.py - material usage flags, and whether a material compiled. Imported by the setup scripts.

Without the flag for what draws it (Nanite, instances, voxels) a material shows as the grey default one.
"""

import unreal

_MEL = unreal.MaterialEditingLibrary


def set_usage(material, usage):
    """Unreal 5.8 renamed the call; the old name still works there but warns, and older engines have only that one."""
    new = getattr(_MEL, "set_base_material_usage", None)
    if new:
        try:
            new(material, usage)
            return
        except TypeError:  # other arguments than expected
            pass
    _MEL.set_material_usage(material, usage)


def describe(material):
    """"ok", "failed: why", or "unknown" when this kind of run compiles no shaders (a script without a renderer)."""
    checker = getattr(unreal, "AVMaterialCheckLibrary", None)
    if checker:
        return str(checker.describe_material(material))
    return "ok" if _MEL.get_statistics(material).num_pixel_shader_instructions > 0 else "unknown"


_failed = []


def check(material):
    """Call after recompiling: remembers a material that does not compile, for require_all()."""
    state = describe(material)
    if state.startswith("failed"):
        _failed.append("%s %s" % (material.get_name(), state))
        unreal.log_error("AetherVoxel: %s does not compile (%s)" % (material.get_path_name(), state))
    return state


def require_all():
    """Last line of a setup script: ends it with an error if any of its materials does not compile."""
    broken = list(_failed)
    del _failed[:]
    if broken:
        raise RuntimeError("%d material(s) do not compile and will draw grey or not at all: %s" % (len(broken), "; ".join(broken)))
