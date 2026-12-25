"""Write a SOFA scene that was built in Python as an XML .scn the web page can load.

Only what was explicitly set is written: each object's class, template, and the data fields
that are set (linked fields as "@path.field"). Values computed by the Python scene code
(per-element stiffness, index lists, ...) are therefore written as plain numbers.

Left out, and returned in a list so the caller can report them:
  - Python controllers (the page has no Python),
  - RequiredPlugin and OpenGL-only objects.
"""
from xml.sax.saxutils import quoteattr

import numpy as np

SKIP_CLASSES = {"RequiredPlugin", "BackgroundSetting", "LightManager", "PositionalLight",
                "DirectionalLight", "SpotLight", "InteractiveCamera", "Camera"}
# data never worth writing: state computed by SOFA, not chosen by the scene
SKIP_DATA = {"bbox", "componentState", "velocity", "force", "rest_position", "free_position",
             "free_velocity", "externalForce", "derivX", "constraint", "mappingJacobian",
             "normal", "reset_position", "reset_velocity", "size", "reserve"}
ROI_KEEP = {"name", "box", "orientedBox", "strict", "drawBoxes", "drawSize"}
LOADER_KEEP = {"name", "filename", "transformation", "translation", "rotation", "scale3d", "flipNormals"}


def _is_python_controller(obj):
    return type(obj).__module__ not in ("Sofa.Core", "Sofa.Simulation") or obj.getClassName() == "Controller"


def _text(d):
    """The field as SOFA text; floating-point numbers at full precision (getValueString keeps 6 digits)."""
    text = d.getValueString()
    if "[" in text:                      # matrices and other bracketed types: keep SOFA's own format
        return text
    try:
        value = d.value
    except Exception:                    # types the bindings cannot convert
        return text
    if isinstance(value, float):
        return repr(value)
    if isinstance(value, np.ndarray) and value.dtype.kind == "f" and value.size == len(text.split()):
        return " ".join(repr(float(v)) for v in value.ravel())
    return text


def _attrs(obj, node, files):
    out = []
    cls = obj.getClassName()
    has_topology = any(o.getClassName().endswith("Topology") or o.getClassName().endswith("TopologyContainer")
                       for o in node.objects)
    for d in obj.getDataFields():
        name = d.getName()
        if name in SKIP_DATA or not d.isSet():
            continue
        if d.hasParent():
            out.append((name, d.getParent().getLinkPath()))
            continue
        if d.isReadOnly() and name != "name":
            continue
        if cls.endswith("ROI") and name not in ROI_KEEP:     # the rest are the engine's outputs
            continue
        if cls.endswith("Loader") and name not in LOADER_KEEP:
            continue
        if cls == "MechanicalObject" and name == "position" and has_topology:
            continue
        value = _text(d)
        if name in ("filename", "sparFile") and value:
            value = files(value)
        if cls.endswith("Loader") and name == "transformation" and \
                value.replace("[", " ").replace("]", " ").replace(",", " ").split() == "1 0 0 0 0 1 0 0 0 0 1 0 0 0 0 1".split():
            continue
        out.append((name, value))
    return out


def dump(root, files, skip_nodes=()):
    """Return (xml_text, skipped) for the scene under root.
    files: function mapping an absolute mesh path to the file name the .scn should use."""
    lines, skipped = ['<?xml version="1.0"?>'], []

    def write_node(node, depth):
        pad = "  " * depth
        attrs = [("name", node.name.value)]
        if depth == 0:
            attrs += [("dt", node.dt.getValueString()), ("gravity", node.gravity.getValueString())]
        lines.append(f"{pad}<Node " + " ".join(f"{k}={quoteattr(v)}" for k, v in attrs) + ">")
        for obj in node.objects:
            cls = obj.getClassName()
            if _is_python_controller(obj):
                skipped.append(f"{node.getPathName()}/{obj.name.value} (Python controller {type(obj).__name__})")
                continue
            if cls in SKIP_CLASSES:
                skipped.append(f"{node.getPathName()}/{obj.name.value} ({cls})")
                continue
            a = _attrs(obj, node, files)
            template = obj.getTemplateName()
            if template and not any(k == "template" for k, _ in a):
                a.insert(0, ("template", template))
            lines.append(f"{pad}  <{cls} " + " ".join(f"{k}={quoteattr(v)}" for k, v in a) + "/>")
        for child in node.children:
            if child.name.value in skip_nodes:
                skipped.append(f"{child.getPathName()} (node left out)")
                continue
            write_node(child, depth + 1)
        lines.append(f"{pad}</Node>")

    write_node(root, 0)
    return "\n".join(lines) + "\n", skipped
