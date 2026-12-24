"""Rewrite the exported tutr.onnx graph for any number of people, optionally in FP16.

The export fixed the batch to one. The weights do not depend on it, so no checkpoint is needed: only shape
constants change. The caller has checked the file's SHA-256, so node names are exact. ONNX files are protobuf
messages. The few fields used here are edited directly, because the robot has no onnx package.
"""

import numpy as np

FLOAT, INT64, FLOAT16 = 1, 7, 10
# Field numbers in onnx.proto.
MODEL_GRAPH = 7
GRAPH_NODE, GRAPH_INITIALIZER, GRAPH_INPUT, GRAPH_OUTPUT = 1, 5, 11, 12
NODE_INPUT, NODE_OUTPUT, NODE_NAME, NODE_OP, NODE_ATTRIBUTE = 1, 2, 3, 4, 5
TENSOR_DIMS, TENSOR_TYPE, TENSOR_FLOATS, TENSOR_INT64S, TENSOR_NAME, TENSOR_RAW = 1, 2, 4, 7, 8, 9
# Softmax weight exp(-1e4) is exactly zero, like exp(-1e9), and -1e4 fits in FP16 (limit 65504).
MASKED = -1e4


def _varint(value):
    out = bytearray()
    while value > 127:
        out.append(value & 127 | 128)
        value >>= 7
    return bytes(out + bytes([value]))


def _read_varint(data, i):
    value = shift = 0
    while True:
        byte = data[i]
        value |= (byte & 127) << shift
        i, shift = i + 1, shift + 7
        if byte < 128:
            return value, i


def parse(data):
    """One message as [field, wire type, value]. Integers are int, everything else bytes."""
    i, fields = 0, []
    while i < len(data):
        key, i = _read_varint(data, i)
        wire = key & 7
        if wire == 0:
            value, i = _read_varint(data, i)
        else:
            if wire == 2:
                size, i = _read_varint(data, i)
            else:
                size = {1: 8, 5: 4}[wire]
            value, i = data[i:i + size], i + size
        fields.append([key >> 3, wire, value])
    return fields


def serialize(fields):
    out = []
    for field, wire, value in fields:
        out.append(_varint(field << 3 | wire))
        if wire == 0:
            out.append(_varint(value))
        else:
            out += [_varint(len(value)), value] if wire == 2 else [value]
    return b"".join(out)


def _all(fields, number):
    return [value for field, _, value in fields if field == number]


def _attribute(name, kind, number, value):
    return serialize([[1, 2, name.encode()], [number, 0 if isinstance(value, int) else 2, value], [20, 0, kind]])


def _tensor(values, name=None):
    types = {"float32": FLOAT, "float16": FLOAT16, "int64": INT64}
    fields = [[TENSOR_DIMS, 0, n] for n in values.shape] + [[TENSOR_TYPE, 0, types[values.dtype.name]]]
    if name is not None:
        fields.append([TENSOR_NAME, 2, name])
    return serialize(fields + [[TENSOR_RAW, 2, values.tobytes()]])


def _values(tensor):
    fields = parse(tensor)
    dtype = {FLOAT: np.float32, INT64: np.int64}[_all(fields, TENSOR_TYPE)[0]]
    if _all(fields, TENSOR_FLOATS) or _all(fields, TENSOR_INT64S):
        raise ValueError("Expected raw tensor data")
    return np.frombuffer(_all(fields, TENSOR_RAW)[0], dtype).reshape(_all(fields, TENSOR_DIMS))


class Node:
    def __init__(self, op, inputs, output, attributes=()):
        self.op, self.inputs, self.output, self.attributes = op, list(inputs), output, list(attributes)

    @classmethod
    def read(cls, data):
        fields = parse(data)
        output, = _all(fields, NODE_OUTPUT)
        return cls(_all(fields, NODE_OP)[0].decode(), [s.decode() for s in _all(fields, NODE_INPUT)],
                   output.decode(), _all(fields, NODE_ATTRIBUTE))

    @classmethod
    def constant(cls, output, values):
        return cls("Constant", [], output, [_attribute("value", 4, 5, _tensor(values))])

    @classmethod
    def cast(cls, source, output, to):
        return cls("Cast", [source], output, [_attribute("to", 2, 3, to)])

    @property
    def value(self):
        """Tensor of a Constant."""
        return _values(_all(parse(self.attributes[0]), 5)[0])

    def write(self):
        return serialize([[NODE_INPUT, 2, s.encode()] for s in self.inputs]
                         + [[NODE_OUTPUT, 2, self.output.encode()], [NODE_NAME, 2, self.output.encode()],
                            [NODE_OP, 2, self.op.encode()]]
                         + [[NODE_ATTRIBUTE, 2, a] for a in self.attributes])


def _batch_dimension(info):
    """ValueInfoProto with its first dimension renamed from 1 to batch."""
    value = parse(info)
    kind = next(f for f in value if f[0] == 2)
    tensor_type = parse(kind[2])
    tensor = parse(tensor_type[0][2])
    shape = next(f for f in tensor if f[0] == 2)
    dims = parse(shape[2])
    dims[0][2] = serialize([[2, 2, b"batch"]])
    shape[2] = serialize(dims)
    tensor_type[0][2] = serialize(tensor)
    kind[2] = serialize(tensor_type)
    return serialize(value)


def _make_batched(nodes):
    by_output = {n.output: n for n in nodes}
    result = []
    for node in nodes:
        source = by_output.get(node.inputs[-1]) if node.inputs else None
        if node.op == "Reshape" and source.op == "Constant" and source.value[0] == 1:
            # In an ONNX Reshape, 0 copies the input's own dimension.
            shape = source.value.copy()
            shape[0] = 0
            result.append(Node.constant(f"{node.output}/shape", shape))
            node.inputs[1] = result[-1].output
        elif node.op == "Expand" and node.inputs[0].startswith("onnx::Expand"):
            # The 50 learned motions, joined with each person's history: repeat them for every person.
            for name, values in (("zero", [0]), ("one", [1]), ("rest", [1, 1, 1])):
                result.append(Node.constant(f"batch/{name}", np.array(values, np.int64)))
            result += [Node("Shape", ["ped"], "batch/ped"),
                       Node("Slice", ["batch/ped", "batch/zero", "batch/one", "batch/zero"], "batch/people"),
                       Node("Concat", ["batch/people", "batch/rest"], "batch/motions", [_attribute("axis", 2, 3, 0)])]
            node.inputs[1] = "batch/motions"
        elif node.op == "Cast" and source.op == "ReduceProd":
            # LayerNorm reads its own width, always 128, from the shape on every run.
            node = Node.constant(node.output, np.array(128, np.float32))
        elif node.op == "Constant" and node.value.dtype == np.float32 and (node.value == -1e9).all():
            node = Node.constant(node.output, np.full(node.value.shape, MASKED, np.float32))
        result.append(node)
    return result


def _make_half(nodes):
    """FP16 inside. TensorRT 11 takes precision from these types only, TensorRT 10 when asked for strong typing."""
    inputs, outputs = ("ped", "neighbours", "mask"), ("paths", "logits")
    result = [Node.cast(name, f"{name}/half", FLOAT16) for name in inputs]
    for node in nodes:
        if node.op == "Constant" and node.value.dtype == np.float32:
            node = Node.constant(node.output, node.value.astype(np.float16))
        elif node.op != "Shape":
            node.inputs = [f"{name}/half" if name in (*inputs, *outputs) else name for name in node.inputs]
        if node.output in outputs:
            node.output += "/half"
        result.append(node)
    return result + [Node.cast(f"{name}/half", name, FLOAT) for name in outputs]


def batched(data, *, half=False):
    """tutr.onnx bytes to a graph for N x 8 x 2, N x 8 x 8 x 2 and N x 8 x 8. Inputs and outputs stay FP32."""
    model = parse(data)
    graph_field = next(f for f in model if f[0] == MODEL_GRAPH)
    graph = parse(graph_field[2])
    nodes = _make_batched([Node.read(v) for v in _all(graph, GRAPH_NODE)])
    if half:
        nodes = _make_half(nodes)
    # Drop what the replaced constants no longer need.
    needed, kept = {"paths", "logits"}, []
    for node in reversed(nodes):
        if node.output in needed:
            needed.update(node.inputs)
            kept.append(node)
    result = [[GRAPH_NODE, 2, n.write()] for n in reversed(kept)]
    for field, wire, value in graph:
        if field in (GRAPH_INPUT, GRAPH_OUTPUT):
            value = _batch_dimension(value)
        elif field == GRAPH_INITIALIZER and half:
            values = _values(value)
            if values.dtype == np.float32:
                value = _tensor(values.astype(np.float16), _all(parse(value), TENSOR_NAME)[0])
        if field != GRAPH_NODE:
            result.append([field, wire, value])
    graph_field[2] = serialize(result)
    return serialize(model)
