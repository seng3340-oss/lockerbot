"""Rebuild the openWakeWord 'hello_rokey' tflite classifier as ONNX and verify it numerically.

Usage (any venv with: numpy<2 onnx onnxruntime ai-edge-litert):
  python tools/convert_wakeword_tflite_to_onnx.py models/voice/wakeword/hello_rokey_8332_32.tflite \
      models/voice/wakeword/hello_rokey_8332_32.onnx

tflite2onnx fails on this graph, so the 3 dense layers + 2 LayerNorms are rebuilt from the tflite
weights. Both variants (with / without ReLU) are compared against the tflite output and the matching
one is saved; it refuses to save if neither matches within 1e-4."""
import sys
import numpy as np
import onnx
from onnx import TensorProto, helper, numpy_helper
import onnxruntime as ort
from ai_edge_litert.interpreter import Interpreter, OpResolverType

src, dst = sys.argv[1], sys.argv[2]
it = Interpreter(model_path=src,
                 experimental_op_resolver_type=OpResolverType.BUILTIN_WITHOUT_DEFAULT_DELEGATES)
it.allocate_tensors()
t = lambda i: it.get_tensor(i).astype(np.float32)
W1, b1, W2, b2, W3, b3 = t(3), t(4), t(2), t(5), t(1), t(6)
eps = float(t(7))
g1, be1, g2, be2 = t(10), t(8), t(11), t(9)
print("eps", eps)


def build(relu):
    inits = [numpy_helper.from_array(a, n) for a, n in [
        (W1.T.copy(), "W1"), (b1, "b1"), (W2.T.copy(), "W2"), (b2, "b2"), (W3.T.copy(), "W3"), (b3, "b3"),
        (g1.reshape(-1), "g1"), (be1.reshape(-1), "be1"), (g2.reshape(-1), "g2"), (be2.reshape(-1), "be2"),
        (np.array([-1, 1536], np.int64), "shape")]]
    nodes = [helper.make_node("Reshape", ["x", "shape"], ["f"])]
    prev = "f"
    for k, (W, b, g, be) in enumerate([("W1", "b1", "g1", "be1"), ("W2", "b2", "g2", "be2")], 1):
        nodes += [helper.make_node("Gemm", [prev, W, b], [f"h{k}"]),
                  helper.make_node("LayerNormalization", [f"h{k}", g, be], [f"n{k}"], axis=-1, epsilon=eps)]
        prev = f"n{k}"
        if relu:
            nodes.append(helper.make_node("Relu", [prev], [f"r{k}"]))
            prev = f"r{k}"
    nodes += [helper.make_node("Gemm", [prev, "W3", "b3"], ["logit"]),
              helper.make_node("Sigmoid", ["logit"], ["y"])]
    graph = helper.make_graph(nodes, "hello_rokey_8332_32",
                              [helper.make_tensor_value_info("x", TensorProto.FLOAT, ["batch", 16, 96])],
                              [helper.make_tensor_value_info("y", TensorProto.FLOAT, ["batch", 1])], inits)
    model = helper.make_model(graph, opset_imports=[helper.make_opsetid("", 17)])
    model.ir_version = 8
    onnx.checker.check_model(model)
    return model


rng = np.random.default_rng(0)
# Real openWakeWord embeddings are roughly in [-5, 5]; test both scales.
xs = [rng.normal(0, s, (1, 16, 96)).astype(np.float32) for s in (0.5, 1, 2, 4) for _ in range(50)]
ref = []
inp, out = it.get_input_details()[0]["index"], it.get_output_details()[0]["index"]
for x in xs:
    it.set_tensor(inp, x); it.invoke(); ref.append(float(it.get_tensor(out)[0, 0]))
ref = np.array(ref)
best = None
for relu in (False, True):
    m = build(relu)
    sess = ort.InferenceSession(m.SerializeToString(), providers=["CPUExecutionProvider"])
    got = np.array([float(sess.run(None, {"x": x})[0][0, 0]) for x in xs])
    err = float(np.abs(got - ref).max())
    print(f"relu={relu}: max |onnx - tflite| = {err:.2e}  (ref range {ref.min():.3f}..{ref.max():.3f})")
    if best is None or err < best[0]:
        best = (err, relu, m)
err, relu, m = best
assert err < 1e-4, f"no variant matches (best {err})"
onnx.save(m, dst)
print(f"saved {dst} (relu={relu}, max err {err:.2e})")
