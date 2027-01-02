"""Check the SPIR-V block layouts shared with render/pipeline/packing.hpp."""
from pathlib import Path
import struct
import sys


def instructions(path):
    data = path.read_bytes()
    words = struct.unpack(f"<{len(data) // 4}I", data)
    if words[0] != 0x07230203:
        raise ValueError(f"{path}: invalid SPIR-V")
    cursor = 5
    while cursor < len(words):
        length, opcode = divmod(words[cursor], 65536)
        if length == 0 or cursor + length > len(words):
            raise ValueError(f"{path}: truncated instruction")
        args = words[cursor + 1:cursor + length]
        cursor += length
        yield opcode, args


def verify_prism(path):
    # The colour and depth pipelines share this shader. Check the actual
    # box triangles, including the reversed bottom and each outward side.
    expected = (0, 1, 2, 0, 2, 3, 7, 6, 5, 7, 5, 4,
                0, 4, 5, 0, 5, 1, 1, 5, 6, 1, 6, 2,
                2, 6, 7, 2, 7, 3, 3, 7, 4, 3, 4, 0)
    constants = {}
    for opcode, args in instructions(path):
        if opcode == 43:  # OpConstant
            constants[args[1]] = args[2]
        if opcode == 44 and len(args) == 38:  # OpConstantComposite
            if tuple(constants.get(i) for i in args[2:]) == expected:
                return
    raise ValueError(f"{path}: unexpected sleeper triangle order")


def verify(path, fragment):
    types, variables, bindings, offsets, strides = {}, {}, {}, {}, {}
    for opcode, args in instructions(path):
        # OpTypeArray, RuntimeArray, Struct, Pointer
        if opcode in (28, 29, 30, 32):
            types[args[0]] = args[1:]
        elif opcode == 59:  # OpVariable
            variables[args[1]] = args[0]
        elif opcode == 71:  # OpDecorate
            if args[1] == 33:
                bindings[args[2]] = args[0]
            elif args[1] == 6:
                strides[args[0]] = args[2]
        elif opcode == 72 and args[2] == 35:  # OpMemberDecorate Offset
            offsets[args[0], args[1]] = args[3]

    def block(binding):
        return types[variables[bindings[binding]]][1]

    def check(label, actual, expected):
        if actual != expected:
            raise ValueError(f"{path}: {label} expected {expected}, found {actual}")

    def layout(label, record, expected):
        check(label, [offsets[record, i] for i in range(len(expected))], expected)

    layout("View", block(0), [0, 16, 32, 48, 64, 80, 88, 92, 96, 160, 176, 192])
    for binding, stride in [(9, 16), (10, 4)]:
        layout(f"binding {binding}", block(binding), [0])
        check(f"binding {binding} stride", strides[types[block(binding)][0]], stride)
    if fragment:
        rigs = types[block(7)][0]
        check("vehicle stride", strides[rigs], 912)
        rig = types[rigs][0]
        layout("VehicleUniform", rig, [0, 4, 8, 16])
        faces = types[rig][3]
        check("beam stride", strides[faces], 112)
        layout("BeamUniform", types[faces][0], [0, 64, 80, 96])


if __name__ == "__main__":
    directory = Path(sys.argv[1])
    verify(directory / "forward_plus.comp.spv", False)
    verify(directory / "scene.frag.spv", True)
    verify_prism(directory / "route_prism.vert.spv")
