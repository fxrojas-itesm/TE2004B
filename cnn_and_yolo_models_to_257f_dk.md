# CNN and YOLO26 Models to STM32MP257F-DK

This guide covers the complete theory and end-to-end engineering workflow to build, train, test, quantize, compile, and deploy both a **Custom Convolutional Neural Network (CNN)** and **YOLO26 (`YOLO26n-cls`)** using **Keras 3 (PyTorch backend)** onto the **1.35 TOPS Neural Processing Unit (NPU)** of the **STM32MP257F-DK Discovery Kit**—culminating in live **Logitech StreamCam** digit detection and classification displayed on **LVDS** and **HDMI** screens.

---

## 1. How the CNN and YOLO26 Architectures Are Built & How They Work

Although both models solve the same 10-class MNIST handwritten digit classification problem ($0\text{–}9$), they represent two distinct generations of convolutional vision design. Understanding how each layer transforms data explains both their accuracy and why they map cleanly to fixed-function NPU hardware.

### A. The Custom CNN Architecture (Sequential Feature Hierarchy)

A classic CNN processes an image through a linear sequence of spatial filtering, downsampling, and dense classification stages. Our MNIST CNN accepts a grayscale tensor of shape $(28, 28, 1)$:

```mermaid
flowchart LR
    A["Input Image (28x28x1)"] --> B["Conv2D 16x3x3 + ReLU (28x28x16)"]
    B --> C["MaxPool 2x2 (14x14x16)"]
    C --> D["Conv2D 32x3x3 + ReLU (14x14x32)"]
    D --> E["MaxPool 2x2 (7x7x32)"]
    E --> F["Flatten (1568)"]
    F --> G["Dense 64 + ReLU (64)"]
    G --> H["Dense 10 + Softmax (10)"]
```

#### Layer-by-Layer Breakdown
1. **Stage 1 — Low-Level Edge Extraction (`Conv2D(16, 3x3)` + `ReLU` + `MaxPooling2D(2x2)`):**
   * Sixteen learnable $3 \times 3$ filters slide across the $28 \times 28$ input image, detecting local stroke primitives (horizontal, vertical, and diagonal ink edges).
   * The **`ReLU`** activation ($\max(0, x)$) zeroes out negative responses to introduce non-linearity, which is virtually lossless under 8-bit integer quantization.
   * **`MaxPooling2D(2x2)`** takes the maximum activation in every $2 \times 2$ window, halving spatial dimensions to $(14, 14, 16)$ while providing local translation invariance (small shifts of the digit do not change the pooled features).
2. **Stage 2 — Mid-Level Motif Composition (`Conv2D(32, 3x3)` + `ReLU` + `MaxPooling2D(2x2)`):**
   * Thirty-two $3 \times 3$ filters combine Stage 1 edges across all 16 channels into higher-level digit parts (loops in `0`, `6`, `8`, `9`; corners in `4`, `7`; curves in `2`, `3`, `5`).
   * A second $2 \times 2$ max-pooling step reduces the feature map to $(7, 7, 32)$.
3. **Classification Head (`Flatten` $\rightarrow$ `Dense(64, ReLU)` $\rightarrow$ `Dense(10, Softmax)`):**
   * **`Flatten`** unrolls the $(7, 7, 32)$ spatial grid into a 1D vector of $1,568$ features.
   * **`Dense(64)`** weighs global combinations of spatial features (e.g., *"loop at top + vertical stem on right = 9"*).
   * **`Dense(10, Softmax)`** converts the 10 class logits $z_i$ into normalized probabilities summing to $1$:
     $$P(\text{class } i) = \frac{e^{z_i}}{\sum_{j=0}^{9} e^{z_j}}$$

---

### B. The YOLO26 (`YOLO26n-cls`) Architecture (CSP Multi-Scale Backbone)

**YOLO26** is designed specifically for high-throughput edge NPUs and CPUs. Instead of stacking plain convolutions (which suffer from redundant gradient paths and limited receptive fields as networks grow deeper), YOLO26 builds a **Cross-Stage Partial (CSP)** hierarchy using **`Conv-BN-SiLU`**, **`C3k2`**, and **`SPPF`** blocks. Because YOLO backbones downsample by powers of two up to stride $32$, the $28 \times 28$ MNIST image is zero-padded by 2 pixels per side to $(32, 32, 3)$:

```mermaid
flowchart LR
    A["Input (32x32x3)"] --> B["Stem Conv-BN-SiLU s=2 (16x16x16)"]
    B --> C["Down Conv-BN-SiLU s=2 (8x8x32)"]
    C --> D["C3k2 CSP Block (8x8x32)"]
    D --> E["Down Conv-BN-SiLU s=2 (4x4x64)"]
    E --> F["C3k2 CSP Block (4x4x64)"]
    F --> G["SPPF Pyramid Pool (4x4x64)"]
    G --> H["1x1 Conv + GlobalAvgPool (128)"]
    H --> I["Dense 10 + Softmax (10)"]
```

#### Core Building Blocks & Why YOLO26 Excels on Edge NPUs
1. **`Conv-BN-SiLU` Stem & Strided Downsampling:**
   * Instead of using `MaxPooling2D` to shrink spatial dimensions, YOLO26 uses **strided $3 \times 3$ convolutions (`strides=2`)** so the network *learns* how to downsample without discarding spatial detail.
   * **`BatchNormalization` (BN)** normalizes channel distributions during training. During ONNX export and `stedgeai` compilation, BN parameters are algebraically **folded directly into the preceding `Conv2D` weights and biases**, costing **zero extra runtime cycles** on the NPU.
   * **`SiLU` (`swish`) Activation** ($x \cdot \sigma(x)$) provides smooth, non-monotonic gradients that consistently outperform `ReLU` on deeper feature extractors.
2. **`C3k2` Block (Cross-Stage Partial Dual-$3\times3$ Bottleneck):**
   * Splits incoming feature channels into two parallel $1 \times 1$ projection paths:
     * A **bypass ("highway") branch** that flows directly to the block's end untouched.
     * A **processing branch** that passes through cascaded residual bottlenecks (two $3 \times 3$ `Conv-BN-SiLU` layers with an `Add` skip connection).
   * All intermediate outputs are concatenated (`Concatenate`) along the channel axis and fused with a final $1 \times 1$ `Conv-BN-SiLU`.
   * *NPU Advantage:* Splitting channels in half cuts MAC operations inside the $3 \times 3$ bottlenecks by ~50% while preserving rich multi-depth features. Furthermore, implementing the split via two parallel $1 \times 1$ convolutions avoids ONNX `Slice`/`Split` indexing nodes so 100% of the block runs on the NPU Tensor Engine.
3. **`SPPF` (Spatial Pyramid Pooling - Fast):**
   * Projects channels via a $1 \times 1$ convolution, then passes features sequentially through **three cascaded $5 \times 5$ `MaxPooling2D(strides=1)` layers**.
   * Two cascaded $5 \times 5$ pools equal a $9 \times 9$ receptive field; three cascaded $5 \times 5$ pools equal a $13 \times 13$ receptive field—capturing multi-scale context at a fraction of the compute cost of parallel large-kernel pools.
4. **Resolution-Agnostic Classification Head & No Attention/DFL Overhead:**
   * Unlike `Flatten()`, **`GlobalAveragePooling2D()`** averages each of the 128 final feature maps into a single scalar regardless of spatial resolution, dramatically reducing parameter count and preventing overfitting.
   * Unlike transformer-hybrid models (such as YOLO12, whose self-attention blocks force slow GPU/CPU fallbacks on fixed-function NPUs), YOLO26 uses purely convolutional/pooling operators and removes Distribution Focal Loss (DFL), making every layer natively hardware-accelerated on the STM32MP257F-DK.

---

## 2. Hardware Architecture & Crucial Quantization Rules

### The STM32MP25 Hardware Unit: NPU vs. GPU
The STM32MP25x series integrates a VeriSilicon/Vivante compute block (`GCNanoUltra31-VIP`) containing two distinct hardware execution engines managed by OpenVX and the `galcore` Linux kernel driver:
1. **NPU Tensor Engine:** A dedicated fixed-function array of Multiply-Accumulate (MAC) units capable of **1.35 TOPS** at 8-bit integer precision. It is ultra-fast and power-efficient, but its hardware rescaling datapath expects **a single scale and zero-point per tensor**.
2. **GPU Shader Engine:** A programmable 3D/compute shader core. It is flexible enough to run arbitrary per-channel math, but incurs **3x to 6x higher inference latency** than the NPU Tensor Engine.

### Why Per-Tensor vs. Per-Channel Quantization Matters
Quantizing floating-point tensors to 8-bit integers maps real values $x_{\text{float}}$ using a Scale ($S$) and Zero-Point ($Z$):
$$x_{\text{float}} \approx S \cdot (x_{\text{uint8}} - Z)$$

* **Per-Tensor (`per_channel=False`) [Required for NPU]:** All filters in a convolution layer share **one** scale $S$ and **one** zero-point $Z$. The NPU Tensor Engine executes these convolutions natively at full 1.35 TOPS speed.
* **Per-Channel (`per_channel=True`) [Falls Back to GPU]:** Every output filter has its own scale $S_c$. Because the STM32MP25 NPU MAC pipeline lacks per-channel rescaling registers, the OpenVX compiler automatically offloads per-channel layers to the slower **GPU Shader Engine**.

> [!IMPORTANT]
> Always enforce `per_channel=False` and `QuantType.QUInt8` (8-bit asymmetric QDQ) during ONNX static quantization so 100% of your CNN and YOLO26 layers execute on the NPU Tensor Engine.

---

## 3. High-Level End-to-End Pipeline

```mermaid
flowchart TD
    A["1. PC Training in Keras 3 (PyTorch Backend) -> .keras"] --> B["2. PC Inference Verification in Keras 3 (PyTorch Backend)"]
    B --> C["3A. Keras 3 Export to Static FP32 ONNX (batch=1)"]
    C --> D["3B. ONNX Runtime 8-bit Per-Tensor QDQ Static Quantization"]
    D --> E["3C. STEdgeAI Compilation (stedgeai generate --target stm32mp25) -> .nb"]
    E --> F["4. STM32MP257F-DK NPU Dataset Inference (stai_mpu_network)"]
    F --> G["5. Live Logitech StreamCam 320x320 Digit Detection + NPU Classification on LVDS & HDMI"]
```

---

## Part 1: Train Both Models on PC in Keras (PyTorch Backend)

### How `1_train_pc_keras.py` Works
1. **Backend Binding:** Setting `os.environ["KERAS_BACKEND"] = "torch"` *before* importing `keras` instructs Keras 3 to allocate all weights as `torch.nn.Parameter` tensors and execute forward/backward training passes using PyTorch's autograd engine (on CPU or NVIDIA CUDA GPU).
2. **Dataset Formatting & Artifact Saving:**
   * Loads the 60,000 training and 10,000 test images from `keras.datasets.mnist`.
   * Formats a 1-channel $(28, 28, 1)$ normalized `[0.0, 1.0]` array for the CNN and a zero-padded 3-channel $(32, 32, 3)$ array for YOLO26.
   * Saves 200 training images (`*_calib.npy`) for Step 3's Post-Training Quantization calibration, plus 1 test image (`*_test_sample.npy`) and its label (`mnist_test_label.npy`) so Steps 2 and 4 evaluate the exact same digit on PC and on the board.
3. **Training & Serialization:** Compiles both models with the `Adam` optimizer and `sparse_categorical_crossentropy` loss, trains for 3 epochs, evaluates test accuracy, and saves full architectures + weights into `.keras` v3 archives (`mnist_cnn.keras` and `mnist_yolo26.keras`).

### PC Training Program (`1_train_pc_keras.py`)
Activate your WSL environment (`keras-cpu-env`, `keras-cuda-env`, or `keras-rocm-env`) and run:

```python
import os
# Must be set BEFORE importing keras so Keras 3 binds to the PyTorch backend
os.environ["KERAS_BACKEND"] = "torch"

import numpy as np
import keras
from keras import layers

print(f"Running Keras {keras.__version__} | Active Backend: {keras.backend.backend()}")

# =====================================================================
# 1. Load & Preprocess MNIST Dataset for Both Architectures
# =====================================================================
# Raw shapes: x_train_raw=(60000, 28, 28), x_test_raw=(10000, 28, 28), uint8 [0..255]
(x_train_raw, y_train), (x_test_raw, y_test) = keras.datasets.mnist.load_data()

# CNN Format: Normalize pixels to float32 [0.0, 1.0] and add channel axis -> (N, 28, 28, 1)
x_train_cnn = (x_train_raw.astype(np.float32) / 255.0)[..., np.newaxis]
x_test_cnn  = (x_test_raw.astype(np.float32) / 255.0)[..., np.newaxis]

# YOLO26 Format: Pad 2px on top/bottom/left/right (28x28 -> 32x32) to align with stride-32
# downsampling, normalize to [0.0, 1.0], and replicate across 3 RGB channels -> (N, 32, 32, 3)
x_train_pad  = np.pad(x_train_raw, ((0, 0), (2, 2), (2, 2)), mode="constant").astype(np.float32) / 255.0
x_test_pad   = np.pad(x_test_raw,  ((0, 0), (2, 2), (2, 2)), mode="constant").astype(np.float32) / 255.0
x_train_yolo = np.repeat(x_train_pad[..., np.newaxis], 3, axis=-1)
x_test_yolo  = np.repeat(x_test_pad[..., np.newaxis],  3, axis=-1)

# Persist 200 calibration samples (for ONNX INT8 PTQ) and 1 test sample (for PC vs NPU comparison)
np.save("mnist_cnn_calib.npy",          x_train_cnn[:200])
np.save("mnist_yolo26_calib.npy",       x_train_yolo[:200])
np.save("mnist_cnn_test_sample.npy",    x_test_cnn[0:1])
np.save("mnist_yolo26_test_sample.npy", x_test_yolo[0:1])
np.save("mnist_test_label.npy",         y_test[0:1])

# =====================================================================
# 2. Build & Train Model A: Custom Sequential CNN
# =====================================================================
cnn_model = keras.Sequential([
    # Static spatial input of 28x28 grayscale
    layers.Input(shape=(28, 28, 1), name="cnn_input"),

    # Feature Stage 1: 28x28x1 -> 28x28x16 -> 14x14x16
    layers.Conv2D(16, kernel_size=3, padding="same", activation="relu"),
    layers.MaxPooling2D(pool_size=2),

    # Feature Stage 2: 14x14x16 -> 14x14x32 -> 7x7x32
    layers.Conv2D(32, kernel_size=3, padding="same", activation="relu"),
    layers.MaxPooling2D(pool_size=2),

    # Dense Classifier Head: 7*7*32 (1568) -> 64 -> 10 class probabilities
    layers.Flatten(),
    layers.Dense(64, activation="relu"),
    layers.Dense(10, activation="softmax", name="cnn_probs")
], name="MNIST_CNN")

cnn_model.compile(
    optimizer="adam",
    loss="sparse_categorical_crossentropy",
    metrics=["accuracy"]
)

print("\n--- Training Custom CNN on PyTorch Backend ---")
cnn_model.fit(x_train_cnn, y_train, epochs=3, batch_size=64, validation_split=0.1)
_, cnn_acc = cnn_model.evaluate(x_test_cnn, y_test, verbose=0)
print(f"Custom CNN Test Accuracy: {cnn_acc * 100:.2f}%")

# Save full architecture + trained weights
cnn_model.save("mnist_cnn.keras")

# =====================================================================
# 3. Build & Train Model B: Native YOLO26n-cls Architecture in Keras 3
# =====================================================================
def conv_bn_silu(x, filters, kernel_size=3, strides=1):
    """Standard YOLO26 Conv2D + BatchNorm + SiLU block (bias disabled because BN provides shift)."""
    x = layers.Conv2D(filters, kernel_size, strides=strides, padding="same", use_bias=False)(x)
    x = layers.BatchNormalization()(x)
    return layers.Activation("silu")(x)

def bottleneck_k3(x, filters, shortcut=True):
    """Residual dual 3x3 bottleneck used inside YOLO26 C3k2 stages."""
    y = conv_bn_silu(x, filters, kernel_size=3, strides=1)
    y = conv_bn_silu(y, filters, kernel_size=3, strides=1)
    return layers.Add()([x, y]) if shortcut else y

def c3k2_block(x, out_filters, num_repeats=1, shortcut=True):
    """
    YOLO26 Cross-Stage Partial (C3k2) block.
    Uses two parallel 1x1 convolutions instead of tensor slicing so ONNX export
    produces pure Conv/Concat nodes with 100% STM32MP25 NPU hardware compatibility.
    """
    hidden = out_filters // 2
    branch_skip = conv_bn_silu(x, hidden, kernel_size=1, strides=1)
    branch_main = conv_bn_silu(x, hidden, kernel_size=1, strides=1)

    # Collect partial feature streams from skip branch + each bottleneck step
    feature_streams = [branch_skip, branch_main]
    curr = branch_main
    for _ in range(num_repeats):
        curr = bottleneck_k3(curr, hidden, shortcut=shortcut)
        feature_streams.append(curr)

    # Concatenate all partial streams and fuse with 1x1 projection
    merged = layers.Concatenate(axis=-1)(feature_streams)
    return conv_bn_silu(merged, out_filters, kernel_size=1, strides=1)

def sppf_block(x, out_filters):
    """Spatial Pyramid Pooling - Fast (SPPF): 3 cascaded 5x5 max-pools for multi-scale context."""
    hidden = out_filters // 2
    x  = conv_bn_silu(x, hidden, kernel_size=1, strides=1)
    p1 = layers.MaxPooling2D(pool_size=5, strides=1, padding="same")(x)
    p2 = layers.MaxPooling2D(pool_size=5, strides=1, padding="same")(p1)
    p3 = layers.MaxPooling2D(pool_size=5, strides=1, padding="same")(p2)
    merged = layers.Concatenate(axis=-1)([x, p1, p2, p3])
    return conv_bn_silu(merged, out_filters, kernel_size=1, strides=1)

# Assemble the YOLO26n-cls network graph
yolo_in = layers.Input(shape=(32, 32, 3), name="yolo_input")
x = conv_bn_silu(yolo_in, 16, kernel_size=3, strides=2)  # Stem: 32x32x3  -> 16x16x16
x = conv_bn_silu(x, 32, kernel_size=3, strides=2)        # Stage 1: 16x16 -> 8x8x32
x = c3k2_block(x, 32, num_repeats=1, shortcut=True)      # C3k2 refinement at 8x8
x = conv_bn_silu(x, 64, kernel_size=3, strides=2)        # Stage 2: 8x8   -> 4x4x64
x = c3k2_block(x, 64, num_repeats=1, shortcut=True)      # C3k2 refinement at 4x4
x = sppf_block(x, 64)                                    # Multi-scale pooling at 4x4

# YOLO26 Classification Head: 1x1 feature expansion -> GlobalAveragePool -> 10-class Softmax
x = conv_bn_silu(x, 128, kernel_size=1, strides=1)
x = layers.GlobalAveragePooling2D()(x)
yolo_out = layers.Dense(10, activation="softmax", name="yolo_probs")(x)

yolo26_model = keras.Model(yolo_in, yolo_out, name="MNIST_YOLO26n_cls")
yolo26_model.compile(
    optimizer="adam",
    loss="sparse_categorical_crossentropy",
    metrics=["accuracy"]
)

print("\n--- Training YOLO26n-cls on PyTorch Backend ---")
yolo26_model.fit(x_train_yolo, y_train, epochs=3, batch_size=64, validation_split=0.1)
_, yolo_acc = yolo26_model.evaluate(x_test_yolo, y_test, verbose=0)
print(f"YOLO26n-cls Test Accuracy: {yolo_acc * 100:.2f}%")

# Save full architecture + trained weights
yolo26_model.save("mnist_yolo26.keras")
```

---

## Part 2: Run Inference on PC in Keras (PyTorch Backend)

### How `2_infer_pc_keras.py` Works
1. **Model Deserialization:** Calls `keras.saving.load_model()` with `KERAS_BACKEND="torch"`, reconstructing the exact PyTorch computation graph and trained weights from `mnist_cnn.keras` and `mnist_yolo26.keras`.
2. **Warmup Execution:** Runs one untimed `model.predict()` call first. PyTorch lazily initializes memory allocators and operator kernels (such as cuDNN or MKL-DNN) on the very first forward pass; warming up ensures the latency timer reflects true steady-state inference time.
3. **Prediction & Decoding:** Executes a high-resolution timed forward pass (`time.perf_counter()`), extracts the 10-element probability vector, selects the index of highest probability via `np.argmax()`, and compares it against the saved ground-truth label.

### PC Inference Program (`2_infer_pc_keras.py`)

```python
import os
# Ensure Keras uses the PyTorch backend for inference
os.environ["KERAS_BACKEND"] = "torch"

import time
import numpy as np
import keras

def run_pc_inference(model_file, sample_file, label_file, tag):
    """Loads a saved .keras model on PC and benchmarks single-sample MNIST inference."""
    # 1. Reconstruct the trained Keras model and load the saved single test image (batch=1)
    model = keras.saving.load_model(model_file)
    sample = np.load(sample_file)
    ground_truth = int(np.load(label_file)[0])

    # 2. Perform one untimed warmup pass to initialize PyTorch kernels/caches
    _ = model.predict(sample, verbose=0)

    # 3. Measure steady-state single-frame inference latency
    t0 = time.perf_counter()
    probs = model.predict(sample, verbose=0)[0]  # Shape: (10,) float32 probabilities
    latency_ms = (time.perf_counter() - t0) * 1000.0

    # 4. Find the class index (0..9) with maximum Softmax probability
    pred_digit = int(np.argmax(probs))
    confidence = float(probs[pred_digit]) * 100.0

    print(f"[{tag} - PC Keras (PyTorch Backend)]")
    print(f"  Input Tensor Shape : {sample.shape}")
    print(f"  Ground Truth Digit : {ground_truth}")
    print(f"  Predicted Digit    : {pred_digit} ({confidence:.2f}% confidence)")
    print(f"  Inference Latency  : {latency_ms:.2f} ms\n")

if __name__ == "__main__":
    run_pc_inference("mnist_cnn.keras", "mnist_cnn_test_sample.npy", "mnist_test_label.npy", "CNN")
    run_pc_inference("mnist_yolo26.keras", "mnist_yolo26_test_sample.npy", "mnist_test_label.npy", "YOLO26")
```

---

## Part 3: Export Keras Models to ONNX & Deploy to STM32MP257F-DK

### How `3_export_and_quantize_pc.py` and `stedgeai` Work
1. **Static ONNX Graph Tracing (`model.export`):**
   * By default, deep learning models leave the batch dimension dynamic (`None`). Embedded NPUs require static tensor dimensions at compile time so SRAM buffers can be laid out deterministically.
   * Passing `input_signature=[keras.InputSpec(shape=(1, H, W, C), dtype="float32")]` to `model.export(..., format="onnx", opset_version=13)` locks the batch size to `1` and folds BatchNormalization layers into adjacent Conv2D weights.
2. **Graph Pre-Processing (`quant_pre_process`):**
   * Runs ONNX symbolic shape inference and constant folding so the quantizer knows the exact shape of every intermediate activation tensor.
3. **8-Bit Per-Tensor QDQ Calibration (`quantize_static`):**
   * `NumpyCalibrationReader` feeds our 200 real MNIST samples through the FP32 ONNX graph. ONNX Runtime records the minimum and maximum activation values observed at every layer and inserts `QuantizeLinear` / `DeQuantizeLinear` (`QDQ`) node pairs configured with `QuantType.QUInt8` and `per_channel=False`.
4. **Offline NPU Compilation (`stedgeai generate`):**
   * STEdgeAI-Core reads the QDQ ONNX file, strips the simulated QDQ wrappers, maps the integer weights and scales directly onto **STM32MP25 NPU Tensor Engine** hardware instructions, and emits a precompiled OpenVX Network Binary Graph (`.nb`) plus a layer-by-layer execution report (`*_generate_report.txt`).

### Step 3A: PC Export & Quantization Program (`3_export_and_quantize_pc.py`)

```python
import os
os.environ["KERAS_BACKEND"] = "torch"

import numpy as np
import keras
import onnx
from onnxruntime.quantization import (
    CalibrationDataReader,
    QuantFormat,
    QuantType,
    quantize_static,
    quant_pre_process
)

class NumpyCalibrationReader(CalibrationDataReader):
    """Streams saved MNIST samples one by one into ONNX Runtime to calibrate INT8 activation ranges."""
    def __init__(self, npy_path, input_name):
        self.data = np.load(npy_path)
        self.input_name = input_name
        # Each yielded item maps the ONNX input node name to a (1, H, W, C) float32 array
        self.iterator = iter([
            {self.input_name: sample[np.newaxis, ...]} for sample in self.data
        ])

    def get_next(self):
        # Returns None once all 200 calibration samples have been processed
        return next(self.iterator, None)

def export_and_quantize(keras_path, static_input_shape, calib_npy, prefix):
    """Exports a .keras model to static FP32 ONNX and quantizes it to 8-bit per-tensor QDQ ONNX."""
    model = keras.saving.load_model(keras_path)
    fp32_onnx = f"{prefix}_fp32.onnx"
    prep_onnx = f"{prefix}_prep.onnx"
    qdq_onnx  = f"{prefix}_int8_qdq.onnx"

    # 1. Export Keras model (PyTorch backend) to FP32 ONNX with fixed batch=1
    signature = [keras.InputSpec(shape=static_input_shape, dtype="float32")]
    model.export(fp32_onnx, format="onnx", input_signature=signature, opset_version=13)
    print(f"[{prefix}] Exported static FP32 ONNX -> {fp32_onnx}")

    # 2. Run ONNX shape inference & graph optimization required before static quantization
    quant_pre_process(input_model_path=fp32_onnx, output_model_path=prep_onnx)

    # Inspect the ONNX graph to retrieve the exact input tensor name automatically
    onnx_proto = onnx.load(prep_onnx)
    input_name = onnx_proto.graph.input[0].name

    # 3. Perform 8-bit Per-Tensor Asymmetric QDQ Static Quantization
    calib_reader = NumpyCalibrationReader(calib_npy, input_name=input_name)
    quantize_static(
        model_input=prep_onnx,
        model_output=qdq_onnx,
        calibration_data_reader=calib_reader,
        quant_format=QuantFormat.QDQ,       # QDQ node format expected by STEdgeAI-Core
        activation_type=QuantType.QUInt8,   # Asymmetric 8-bit unsigned activations
        weight_type=QuantType.QUInt8,       # Asymmetric 8-bit unsigned weights
        per_channel=False                   # MUST be False to run on STM32MP25 NPU (avoids GPU fallback)
    )
    print(f"[{prefix}] Saved NPU-ready INT8 QDQ ONNX -> {qdq_onnx}\n")

if __name__ == "__main__":
    export_and_quantize("mnist_cnn.keras",    (1, 28, 28, 1), "mnist_cnn_calib.npy",    "mnist_cnn")
    export_and_quantize("mnist_yolo26.keras", (1, 32, 32, 3), "mnist_yolo26_calib.npy", "mnist_yolo26")
```

### Step 3B: Compile to `.nb` & Transfer to the STM32MP257F-DK

1. **On your PC/WSL terminal**, compile both quantized ONNX models for `stm32mp25` using **STEdgeAI-Core** (and transfer the `.nb` binaries + test arrays to the board):
   ```bash
   # Compile quantized ONNX graphs into OpenVX Network Binary Graphs (.nb)
   stedgeai generate -m mnist_cnn_int8_qdq.onnx --target stm32mp25 --output ./npu_cnn_out
   stedgeai generate -m mnist_yolo26_int8_qdq.onnx --target stm32mp25 --output ./npu_yolo26_out

   # Copy compiled .nb binaries and test samples to the STM32MP257F-DK over SSH
   scp ./npu_cnn_out/mnist_cnn_int8_qdq.nb \
       ./npu_yolo26_out/mnist_yolo26_int8_qdq.nb \
       mnist_cnn_test_sample.npy \
       mnist_yolo26_test_sample.npy \
       mnist_test_label.npy \
       root@<board-ip>:/home/root/
   ```
   *(Tip: Check `./npu_*_out/*_generate_report.txt` to confirm all convolution layers list `NPU` rather than `GPU`/`Shader`).*

2. **On the STM32MP257F-DK terminal**, ensure the X-LINUX-AI unified Python API and OpenVX NPU backend are installed:
   ```bash
   apt-get update
   apt-get install x-linux-ai-tool python3-numpy python3-opencv v4l-utils
   x-linux-ai -i python3-libstai-mpu stai-mpu-ovx
   ```

---

## Part 4: Repeat Dataset Inference (Part 2) on the STM32MP257F-DK NPU

### How `4_infer_board_npu.py` Works
This program runs on the STM32MP257F-DK's Cortex-A35 Linux environment and replicates `2_infer_pc_keras.py` while offloading neural network execution to the NPU:
1. **Hardware Initialization (`stai_mpu_network`):** Passing `use_hw_acceleration=True` loads the `.nb` binary through the `stai-mpu-ovx` plugin directly into the `galcore` OpenVX NPU driver.
2. **Layout & Input Quantization (`prepare_npu_input`):** Queries the `.nb` model's expected shape and data type (`uint8` or `float32`). If the compiler arranged tensors in `NCHW` instead of `NHWC`, it transposes the axes automatically. If the `.nb` input port expects `uint8`, it converts the `[0.0, 1.0]` float image using the port's exact hardware quantization parameters:
   $$x_{\text{uint8}} = \text{clip}\!\left(\text{round}\!\left(\frac{x_{\text{float}}}{S_{\text{in}}}\right) + Z_{\text{in}},\, 0,\, 255\right)$$
3. **NPU Execution & Output Dequantization (`dequantize_npu_output`):** Calls `model.set_input(0, ...)` and `model.run()` to trigger DMA transfer and NPU MAC execution, then converts the raw 8-bit output vector back into floating-point probabilities via $(y_{\text{uint8}} - Z_{\text{out}}) \cdot S_{\text{out}}$.

### Board Dataset Inference Program (`4_infer_board_npu.py`)

```python
import time
import numpy as np
from stai_mpu import stai_mpu_network

def prepare_npu_input(sample_float, input_info):
    """Aligns tensor axis order (NHWC vs NCHW) and quantizes float32 input to match NPU port specs."""
    in_shape = tuple(input_info.get_shape())
    in_dtype = input_info.get_dtype()
    tensor = sample_float.copy()

    # Transpose between NHWC (1, H, W, C) and NCHW (1, C, H, W) if required by compiled .nb
    if in_shape != tensor.shape and len(in_shape) == 4:
        if in_shape[1] == tensor.shape[3]:      # NHWC -> NCHW
            tensor = np.transpose(tensor, (0, 3, 1, 2))
        elif in_shape[3] == tensor.shape[1]:    # NCHW -> NHWC
            tensor = np.transpose(tensor, (0, 2, 3, 1))

    # Apply affine quantization if the compiled .nb expects integer input tensors
    if in_dtype != np.float32:
        qp = input_info.get_qparams()
        scale, zp = qp.get_scale(), qp.get_zero_point()
        tensor = np.clip(np.round(tensor / scale) + zp, 0, 255).astype(in_dtype)

    return tensor

def dequantize_npu_output(raw_out, output_info):
    """Converts integer NPU output scores back into floating-point probabilities."""
    if output_info.get_dtype() != np.float32:
        qp = output_info.get_qparams()
        return (raw_out.astype(np.float32) - qp.get_zero_point()) * qp.get_scale()
    return raw_out.astype(np.float32)

def run_board_npu_inference(nb_file, sample_file, label_file, tag):
    """Loads a precompiled .nb model onto the STM32MP257F-DK NPU and classifies the MNIST sample."""
    # 1. Initialize STAI MPU session with NPU hardware acceleration enabled (True)
    model = stai_mpu_network(nb_file, True)
    in_info  = model.get_input_infos()[0]
    out_info = model.get_output_infos()[0]

    # 2. Load the exact same MNIST test sample evaluated on PC in Part 2
    sample = np.load(sample_file)
    ground_truth = int(np.load(label_file)[0])
    npu_tensor = prepare_npu_input(sample, in_info)

    # 3. Warmup pass on the NPU so OpenVX graph buffers are resident in SRAM/DDR
    model.set_input(0, npu_tensor)
    model.run()

    # 4. Timed NPU inference pass
    t0 = time.perf_counter()
    model.set_input(0, npu_tensor)
    model.run()
    probs = dequantize_npu_output(model.get_output(0), out_info).flatten()
    latency_ms = (time.perf_counter() - t0) * 1000.0

    pred_digit = int(np.argmax(probs))
    confidence = float(probs[pred_digit]) * 100.0

    print(f"[{tag} - STM32MP257F-DK NPU]")
    print(f"  NPU Tensor Shape   : {tuple(in_info.get_shape())} ({in_info.get_dtype()})")
    print(f"  Ground Truth Digit : {ground_truth}")
    print(f"  Predicted Digit    : {pred_digit} ({confidence:.2f}% confidence)")
    print(f"  NPU Latency        : {latency_ms:.2f} ms\n")

if __name__ == "__main__":
    run_board_npu_inference(
        "/home/root/mnist_cnn_int8_qdq.nb",
        "/home/root/mnist_cnn_test_sample.npy",
        "/home/root/mnist_test_label.npy",
        "CNN"
    )
    run_board_npu_inference(
        "/home/root/mnist_yolo26_int8_qdq.nb",
        "/home/root/mnist_yolo26_test_sample.npy",
        "/home/root/mnist_test_label.npy",
        "YOLO26"
    )
```

*(Optional raw C++ NPU benchmark without Python overhead: `/usr/local/x-linux-ai/benchmark/stai_mpu_benchmark -m /home/root/mnist_yolo26_int8_qdq.nb`).*

---

## Part 5: Live Logitech StreamCam Inference + LVDS & HDMI Screen Display

### Step 5.1: Connecting the Logitech StreamCam
1. **Board Power (`CN21` — ST-LINK / `PWR_IN` USB-C):** Power the board with a **5V / 3A (15W) USB-PD supply**. The Logitech StreamCam can draw up to ~4.5W; powering `CN21` from a standard 500 mA PC USB port risks voltage brownouts when both the camera and NPU initialize.
2. **Camera Data (`CN15` — `USB3DRD` USB-C):** Plug the Logitech StreamCam's built-in USB-C cable directly into **`CN15`** (or use a USB-C-female to USB-A-male adapter on one of the two stacked USB 2.0 Type-A host ports).
3. **Find the Video Node:** Because internal STM32MP25 video devices (DCMIPP and hardware codecs) claim `/dev/video0`..`/dev/video2`, run:
   ```bash
   v4l2-ctl --list-devices
   ```
   Note the **first** `/dev/videoX` node listed under `Logitech StreamCam` (typically `/dev/video3`).

---

### Step 5.2: Displaying on Both the LVDS Touchscreen and an HDMI Screen

OpenSTLinux uses the **Wayland / Weston** graphical compositor (`/etc/xdg/weston/weston.ini`) atop the Linux DRM/KMS display subsystem (`modetest -M stm`):

1. **How LVDS (`LVDS-1`) and HDMI (`HDMI-A-1`) Are Routed on the STM32MP257F-DK:**
   * **LVDS Touchscreen (`LVDS-1`):** Connected to the STM32MP25's 4-lane LVDS serializer (active by default when booting `stm32mp257f-dk.dtb`).
   * **HDMI Monitor (`HDMI-A-1`):** Connected via the onboard `ADV7535` MIPI-DSI-to-HDMI bridge chip.
   * Check which display connectors are currently active in your loaded Device Tree by running:
     ```bash
     modetest -M stm | grep -E "LVDS|HDMI"
     ```
2. **Switching Between LVDS and HDMI (Single-CRTC Default Boot Images):**
   * Because the STM32MP257F contains a single LTDC display controller scanout pipeline (CRTC), standard OpenSTLinux boot configurations drive either the LVDS panel *or* the HDMI bridge depending on the Device Tree selected in `/mmc0_extlinux/extlinux.conf` at U-Boot startup.
   * **Zero Code Changes Needed:** Because our Python program renders to a standard Wayland client window via OpenCV (`cv2.imshow`), Weston automatically displays the live window on whichever physical screen (`LVDS-1` or `HDMI-A-1`) is active.
3. **Simultaneous Dual-Screen Mirroring (`same-as` Clone Mode in Weston):**
   * Whenever two display connectors (e.g., `LVDS-1` + `HDMI-A-1` in a dual-pipe configuration, or `LVDS-1` + a USB DisplayLink HDMI output) are simultaneously exposed to Weston, configure `/etc/xdg/weston/weston.ini` to **clone** the LVDS output onto the HDMI screen simultaneously:
     ```ini
     [output]
     name=LVDS-1
     mode=preferred

     [output]
     name=HDMI-A-1
     mode=1280x720
     same-as=LVDS-1
     ```
   * Apply the configuration immediately by restarting Weston:
     ```bash
     systemctl restart weston-graphical-session
     ```
4. **Automatic Wayland Socket Binding Over SSH:**
   * Launching a GUI script from an SSH terminal normally fails with `cannot open display` because `WAYLAND_DISPLAY` and `XDG_RUNTIME_DIR` are only set inside the local desktop session. Our script below automatically scans `/run/user/*/wayland-*` at startup and attaches directly to Weston's active display socket.

---

### Step 5.3: How `5_streamcam_npu_display.py` Works

1. **Widescreen Capture $\rightarrow$ Square `320x320` Camera Input:**
   * Captures `640x480` MJPG frames from the Logitech StreamCam using V4L2 (`cv2.CAP_V4L2`), crops the central `480x480` square (preventing aspect-ratio stretching), and resizes it to **`320x320`**.
2. **Observed Number Detection & Polarity Inversion (`detect_and_extract_digit`):**
   * Handwritten digits drawn with a dark marker on white paper have the **opposite contrast polarity** of MNIST (which uses white digits `255` on a black `0` background).
   * The function blurs lighting noise, applies **Otsu binary inverse thresholding** (`cv2.THRESH_BINARY_INV + cv2.THRESH_OTSU`) so dark ink becomes `255` and white paper becomes `0`, and searches for external contours (`cv2.findContours`) inside the central ROI.
   * It filters out tiny dust specks and full-frame shadows, locates the bounding box `(x, y, w, h)` of the observed number, and centers the cropped digit inside a square black canvas with a 20% border margin (matching MNIST's spatial proportions).
3. **NPU Classification & Three-Part Visual Overlay:**
   * Resizes the extracted digit canvas to the compiled `.nb` model's spatial dimensions (`28x28` for CNN or `32x32` for YOLO26, or `320x320` if compiled natively at `320x320`), quantizes it using `in_info.get_qparams()`, executes `model.run()` on the NPU, and dequantizes the 10 class probabilities.
   * Renders all three requested elements onto the Weston window (visible on **LVDS** and/or **HDMI**):
     1. **Live Camera Input:** The `320x320` real-time color video stream.
     2. **Detection of the Observed Number:** A green bounding box drawn tightly around the detected handwritten number on the camera feed, plus a $56 \times 56$ top-right inset showing the binary MNIST-normalized digit fed to the NPU.
     3. **Classification Result:** Both a floating label above the bounding box and a bottom HUD bar displaying the active model (`CNN` or `YOLO26`), predicted digit (`0–9`), confidence percentage, and NPU latency in milliseconds.

### Live Camera Detection, NPU Classification & Display Program (`5_streamcam_npu_display.py`)

```python
import os
import sys
import glob
import time

# =====================================================================
# 0. Auto-Attach to OpenSTLinux Weston Wayland Socket (LVDS & HDMI)
# =====================================================================
# Allows launching this GUI script over SSH as root while rendering directly
# onto the physical LVDS touchscreen and/or HDMI monitor managed by Weston.
if "WAYLAND_DISPLAY" not in os.environ:
    wayland_sockets = [
        s for s in glob.glob("/run/user/*/wayland-*") if not s.endswith(".lock")
    ]
    if wayland_sockets:
        os.environ["XDG_RUNTIME_DIR"] = os.path.dirname(wayland_sockets[0])
        os.environ["WAYLAND_DISPLAY"] = os.path.basename(wayland_sockets[0])
        print(f"Attached to Weston Wayland display socket: {wayland_sockets[0]}")

import cv2
import numpy as np
from stai_mpu import stai_mpu_network

# =====================================================================
# 1. Parse CLI Arguments & Initialize Selected Model on the NPU
# =====================================================================
# Usage: python3 5_streamcam_npu_display.py [cnn|yolo26] [/dev/videoX]
MODE = sys.argv[1].lower() if len(sys.argv) > 1 else "yolo26"
VIDEO_DEVICE = sys.argv[2] if len(sys.argv) > 2 else "/dev/video3"

MODEL_PATH = (
    "/home/root/mnist_cnn_int8_qdq.nb"
    if MODE == "cnn"
    else "/home/root/mnist_yolo26_int8_qdq.nb"
)

# Load .nb binary onto the STM32MP257F-DK NPU (use_hw_acceleration=True)
model = stai_mpu_network(MODEL_PATH, True)
in_info  = model.get_input_infos()[0]
out_info = model.get_output_infos()[0]
in_shape = tuple(in_info.get_shape())
in_dtype = in_info.get_dtype()

# Automatically deduce expected channel count (1 for CNN, 3 for YOLO26),
# memory layout (NCHW vs NHWC), and spatial height/width from the .nb header
expected_c = 1 if MODE == "cnn" else 3
is_nchw  = (in_shape[1] == expected_c)
target_h = in_shape[2] if is_nchw else in_shape[1]
target_w = in_shape[3] if is_nchw else in_shape[2]
print(f"[{MODE.upper()} NPU Ready] Input Tensor: {in_shape} | Dtype: {in_dtype}")

# =====================================================================
# 2. Configure Logitech StreamCam V4L2 Capture & Wayland GUI Window
# =====================================================================
cap = cv2.VideoCapture(VIDEO_DEVICE, cv2.CAP_V4L2)
# Request hardware MJPEG compression to minimize USB bandwidth & CPU decoding load
cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)

if not cap.isOpened():
    raise RuntimeError(f"Could not open Logitech StreamCam at {VIDEO_DEVICE}")

win_name = f"STM32MP257F-DK NPU ({MODE.upper()}) - Live StreamCam"
cv2.namedWindow(win_name, cv2.WINDOW_NORMAL)
# Scale display window to 600x600 so it fits comfortably on both LVDS (1024x600) and HDMI
cv2.resizeWindow(win_name, 600, 600)

# =====================================================================
# 3. Helper: Detect Handwritten Number & Normalize to MNIST Canvas
# =====================================================================
def detect_and_extract_digit(frame_320):
    """
    Locates a dark handwritten digit on bright paper inside the 320x320 camera frame.
    Returns:
      - bbox: (x, y, w, h) bounding box in 320x320 coordinates (or None if no digit found)
      - canvas: Square uint8 binary image (white digit=255 on black=0) padded like MNIST
    """
    # Convert BGR camera image to grayscale and smooth high-frequency sensor noise
    gray = cv2.cvtColor(frame_320, cv2.COLOR_BGR2GRAY)
    blur = cv2.GaussianBlur(gray, (5, 5), 0)

    # Invert polarity so dark marker ink becomes white (255) and white paper becomes black (0)
    _, binary = cv2.threshold(blur, 0, 255, cv2.THRESH_BINARY_INV + cv2.THRESH_OTSU)

    # Mask out a 15-pixel outer border so edge shadows/paper borders aren't mistaken for digits
    roi_mask = np.zeros_like(binary)
    roi_mask[15:305, 15:305] = binary[15:305, 15:305]

    # Find connected foreground contours representing candidate numbers
    contours, _ = cv2.findContours(roi_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    candidates = []
    for cnt in contours:
        x, y, w, h = cv2.boundingRect(cnt)
        area = cv2.contourArea(cnt)
        # Filter out small noise specks (<150 px^2) and huge background regions
        if 150 < area < 50000 and 20 < h < 280 and w < 260:
            candidates.append((area, (x, y, w, h)))

    if not candidates:
        return None, None

    # Select the largest valid contour in view as the observed number
    _, (x, y, w, h) = max(candidates, key=lambda item: item[0])
    digit_crop = binary[y:y + h, x:x + w]

    # Embed the cropped digit centered inside a square black canvas with ~20% margin
    # (replicates MNIST's 20x20 digit centered inside a 28x28 box)
    side = int(max(w, h) * 1.4)
    canvas = np.zeros((side, side), dtype=np.uint8)
    y_off = (side - h) // 2
    x_off = (side - w) // 2
    canvas[y_off:y_off + h, x_off:x_off + w] = digit_crop

    return (x, y, w, h), canvas

# =====================================================================
# 4. Main Real-Time Capture, Detection, NPU Inference & Display Loop
# =====================================================================
print("Live loop started! Point the StreamCam at a handwritten digit (press 'q' or Ctrl+C to exit).")

try:
    while True:
        ret, frame = cap.read()
        if not ret:
            continue

        # Step A: Center-crop 480x480 square from 640x480 frame and resize to 320x320 input
        fh, fw, _ = frame.shape
        side_len = min(fh, fw)
        y0, x0 = (fh - side_len) // 2, (fw - side_len) // 2
        square_crop = frame[y0:y0 + side_len, x0:x0 + side_len]
        display_320 = cv2.resize(square_crop, (320, 320), interpolation=cv2.INTER_AREA)

        # Step B: Detect the observed number inside the 320x320 camera input
        bbox, digit_canvas = detect_and_extract_digit(display_320)

        if bbox is not None:
            bx, by, bw, bh = bbox

            # Overlay 1: Draw green detection bounding box around the observed number
            cv2.rectangle(display_320, (bx, by), (bx + bw, by + bh), (0, 255, 0), 2)

            # Overlay 2: Draw 56x56 top-right inset showing the binary digit sent to the NPU
            inset = cv2.resize(digit_canvas, (56, 56), interpolation=cv2.INTER_AREA)
            display_320[8:64, 256:312] = cv2.cvtColor(inset, cv2.COLOR_GRAY2BGR)
            cv2.rectangle(display_320, (256, 8), (312, 64), (255, 255, 0), 1)

            # Step C: Format & quantize extracted digit tensor for the NPU
            resized = cv2.resize(digit_canvas, (target_w, target_h), interpolation=cv2.INTER_AREA)
            norm = resized.astype(np.float32) / 255.0

            if expected_c == 3:
                # Replicate grayscale digit across 3 channels for YOLO26
                norm_3c = np.repeat(norm[..., np.newaxis], 3, axis=-1)
                tensor = (
                    np.transpose(norm_3c, (2, 0, 1))[np.newaxis, ...]
                    if is_nchw
                    else norm_3c[np.newaxis, ...]
                )
            else:
                # 1-channel tensor for Custom CNN
                tensor = (
                    norm[np.newaxis, np.newaxis, :, :]
                    if is_nchw
                    else norm[np.newaxis, :, :, np.newaxis]
                )

            if in_dtype != np.float32:
                qp = in_info.get_qparams()
                tensor = np.clip(
                    np.round(tensor / qp.get_scale()) + qp.get_zero_point(), 0, 255
                ).astype(in_dtype)

            # Step D: Run hardware-accelerated classification on the STM32MP257F-DK NPU
            t0 = time.perf_counter()
            model.set_input(0, tensor)
            model.run()
            npu_ms = (time.perf_counter() - t0) * 1000.0

            # Step E: Dequantize output scores and extract predicted digit + confidence
            raw_out = model.get_output(0)
            if out_info.get_dtype() != np.float32:
                oqp = out_info.get_qparams()
                probs = ((raw_out.astype(np.float32) - oqp.get_zero_point()) * oqp.get_scale()).flatten()
            else:
                probs = raw_out.flatten()

            pred_digit = int(np.argmax(probs))
            conf = float(probs[pred_digit]) * 100.0

            # Overlay 3A: Draw classification result directly above the green detection box
            cv2.putText(
                display_320,
                f"Pred: {pred_digit} ({conf:.0f}%)",
                (bx, max(20, by - 8)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.55,
                (0, 255, 0),
                2
            )
            hud_text = f"[{MODE.upper()} NPU] Digit: {pred_digit} ({conf:.1f}%) | {npu_ms:.2f} ms"
        else:
            hud_text = f"[{MODE.upper()} NPU] Point camera at a handwritten digit..."

        # Overlay 3B: Draw bottom status HUD bar with model name, classification & NPU latency
        cv2.rectangle(display_320, (0, 290), (320, 320), (20, 20, 20), -1)
        cv2.putText(
            display_320,
            hud_text,
            (8, 310),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.42,
            (0, 255, 255),
            1,
            cv2.LINE_AA
        )

        # Render frame to Wayland/Weston window (displayed on LVDS and/or HDMI)
        cv2.imshow(win_name, display_320)
        if cv2.waitKey(1) & 0xFF == ord("q"):
            break

except KeyboardInterrupt:
    print("\nStopped by user.")
finally:
    cap.release()
    cv2.destroyAllWindows()
```

### Run on the STM32MP257F-DK

```bash
# Live StreamCam -> Custom CNN on NPU (displayed on LVDS / HDMI):
python3 5_streamcam_npu_display.py cnn /dev/video3

# Live StreamCam -> YOLO26 on NPU (displayed on LVDS / HDMI):
python3 5_streamcam_npu_display.py yolo26 /dev/video3
```
