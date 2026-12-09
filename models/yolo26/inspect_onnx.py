import os, cv2, numpy as np, onnx, onnxruntime as ort, ultralytics

m = onnx.load("yolo26s.onnx")                              # read the model file
for t in list(m.graph.input) + list(m.graph.output):       # print every input/output tensor
    print(t.name, [d.dim_value for d in t.type.tensor_type.shape.dim])

img = cv2.imread(os.path.join(os.path.dirname(ultralytics.__file__), "assets", "bus.jpg"))
h, w = img.shape[:2]
s = 640 / max(h, w)                                        # same letterbox as your C++ preprocessing
nw, nh = round(w * s), round(h * s)
px, py = (640 - nw) // 2, (640 - nh) // 2
boxed = cv2.copyMakeBorder(cv2.resize(img, (nw, nh)), py, 640 - nh - py, px, 640 - nw - px,
                           cv2.BORDER_CONSTANT, value=(114, 114, 114))
blob = cv2.dnn.blobFromImage(boxed, 1 / 255.0, (640, 640), swapRB=True)

sess = ort.InferenceSession("yolo26s.onnx", providers=["CPUExecutionProvider"])
out = sess.run(None, {sess.get_inputs()[0].name: blob})[0]
print("output", out.shape, " pad", px, py, " scale", round(s, 4))
np.set_printoptions(suppress=True, precision=1, linewidth=150)
print(out[0, :6])                                          # first 6 rows of the first output
