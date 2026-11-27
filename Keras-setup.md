# Keras-setup: Setting Up a Shared Keras + PyTorch Environment on Debian WSL (CPU, CUDA & ROCm)

This guide walks through installing Python on Debian WSL and creating a shared virtual environment under `/opt` configured with **Keras 3**, **PyTorch**, and **ONNX** tooling that every user on the system can access across CPU, NVIDIA CUDA, and AMD ROCm backends.

---

## Step 1: Install Python 3, `venv`, and `pip` on Debian WSL

Update your package index and install Python 3 along with its virtual environment and package manager modules:

```bash
sudo apt update
sudo apt -y install python3 python3-venv python3-pip
```

Verify the installed Python version:

```bash
python3 --version
```

---

## Variant A: Complete Setup for CPU-Only (`/opt/keras-cpu`)

Follow Steps 2A through 5A below if you want a lightweight, CPU-only installation.

### Step 2A: Create the Shared Virtual Environment in `/opt/keras-cpu`

```bash
sudo mkdir -p /opt/keras-cpu
sudo python3 -m venv /opt/keras-cpu
```

### Step 3A: Install PyTorch (CPU), Keras 3, and ONNX Tools

> [!TIP]
> Installing PyTorch from the official PyTorch CPU wheel repository avoids downloading ~2.5 GB of NVIDIA CUDA/cuDNN libraries.

```bash
# 1. Upgrade pip, setuptools, and wheel inside the venv
sudo /opt/keras-cpu/bin/pip install --upgrade pip setuptools wheel

# 2. Install CPU-only PyTorch and Torchvision
sudo /opt/keras-cpu/bin/pip install torch torchvision --index-url https://download.pytorch.org/whl/cpu

# 3. Install Keras 3 + ONNX export/quantization tools
sudo /opt/keras-cpu/bin/pip install keras onnx onnxscript onnxruntime numpy

# 4. Configure Keras to automatically use the PyTorch backend upon activation
echo 'export KERAS_BACKEND="torch"' | sudo tee -a /opt/keras-cpu/bin/activate
```

### Step 4A: Set Permissions So Every User Can Access `/opt/keras-cpu`

Grant read and execute permissions to all users so every user can activate the environment and run scripts, while only `sudo` administrators can install or upgrade packages:

```bash
sudo chmod -R a+rX /opt/keras-cpu
```

### Step 5A: Make It Easy for Every User to Activate (`/opt/keras-cpu`)

Any user on the system can activate the environment directly by running:

```bash
source /opt/keras-cpu/bin/activate
```

To provide a convenient global shortcut command (`keras-cpu-env`) for **all users** on the Debian WSL instance, add a profile script under `/etc/profile.d/`:

```bash
sudo tee /etc/profile.d/keras-cpu-env.sh > /dev/null << 'EOF'
# Shortcut for any user to activate the shared Keras + PyTorch CPU environment
alias keras-cpu-env="source /opt/keras-cpu/bin/activate"
EOF

sudo chmod +r /etc/profile.d/keras-cpu-env.sh
```

#### Verify the CPU Installation
Open a new terminal (or run `source /etc/profile.d/keras-cpu-env.sh`), activate the environment, and verify your setup:

```bash
keras-cpu-env
python -c "import keras, torch; print('Keras:', keras.__version__, '| Backend:', keras.backend.backend(), '| PyTorch:', torch.__version__, '| CUDA Available:', torch.cuda.is_available())"
```

Expected output:
```text
Keras: 3.x.x | Backend: torch | PyTorch: 2.x.x+cpu | CUDA Available: False
```

---

## Variant B: Complete Setup for GPU / NVIDIA CUDA (`/opt/keras-cuda`)

Follow Steps 2B through 5B below if you have an NVIDIA GPU and want hardware-accelerated training and inference in WSL2.

> [!NOTE]
> **WSL2 GPU Prerequisite:** You only need the **NVIDIA GPU driver installed on your Windows host** (do *not* install a separate Linux display driver inside Debian WSL). WSL2 automatically exposes `/dev/dxg` and `nvidia-smi` to Debian.
> Because Keras 3 uses PyTorch as its backend when `KERAS_BACKEND="torch"`, installing the CUDA-enabled build of PyTorch automatically gives **both PyTorch and Keras** full GPU acceleration!

### Step 2B: Create the Shared Virtual Environment in `/opt/keras-cuda`

```bash
sudo mkdir -p /opt/keras-cuda
sudo python3 -m venv /opt/keras-cuda
```

### Step 3B: Install PyTorch (CUDA), Keras 3, and ONNX GPU Tools

```bash
# 1. Upgrade pip, setuptools, and wheel inside the venv
sudo /opt/keras-cuda/bin/pip install --upgrade pip setuptools wheel

# 2. Install CUDA-enabled PyTorch and Torchvision (default PyPI wheels include CUDA 12.x runtime & cuDNN)
sudo /opt/keras-cuda/bin/pip install torch torchvision

# (Optional) If you need a specific CUDA version such as CUDA 12.4 explicitly:
# sudo /opt/keras-cuda/bin/pip install torch torchvision --index-url https://download.pytorch.org/whl/cu124

# 3. Install Keras 3 + ONNX tools (using onnxruntime-gpu for CUDA-accelerated ONNX Runtime)
sudo /opt/keras-cuda/bin/pip install keras onnx onnxscript onnxruntime-gpu numpy

# 4. Configure Keras to automatically use the PyTorch backend upon activation
echo 'export KERAS_BACKEND="torch"' | sudo tee -a /opt/keras-cuda/bin/activate
```

### Step 4B: Set Permissions So Every User Can Access `/opt/keras-cuda`

Grant read and execute permissions to all users so every user can activate the environment and run scripts, while only `sudo` administrators can install or upgrade packages:

```bash
sudo chmod -R a+rX /opt/keras-cuda
```

### Step 5B: Make It Easy for Every User to Activate (`/opt/keras-cuda`)

Any user on the system can activate the environment directly by running:

```bash
source /opt/keras-cuda/bin/activate
```

To provide a convenient global shortcut command (`keras-cuda-env`) for **all users** on the Debian WSL instance, add a profile script under `/etc/profile.d/`:

```bash
sudo tee /etc/profile.d/keras-cuda-env.sh > /dev/null << 'EOF'
# Shortcut for any user to activate the shared Keras + PyTorch GPU environment
alias keras-cuda-env="source /opt/keras-cuda/bin/activate"
EOF

sudo chmod +r /etc/profile.d/keras-cuda-env.sh
```

#### Verify the GPU Installation
Open a new terminal (or run `source /etc/profile.d/keras-cuda-env.sh`), activate the environment, and verify that CUDA is detected:

```bash
keras-cuda-env
python -c "import keras, torch; print('Keras:', keras.__version__, '| Backend:', keras.backend.backend(), '| PyTorch:', torch.__version__, '| CUDA Available:', torch.cuda.is_available())"
```

Expected output:
```text
Keras: 3.x.x | Backend: torch | PyTorch: 2.x.x+cu124 | CUDA Available: True
```

---

## Variant C: Complete Setup for GPU / AMD ROCm (`/opt/keras-rocm`)

Follow the steps below if you have a supported AMD Radeon or Instinct GPU and want hardware-accelerated training and inference in WSL2 via **AMD ROCm**.

> [!NOTE]
> **WSL2 AMD ROCm Architecture & Prerequisites:**
> 1. **Windows Host Driver:** Ensure the latest **AMD Software: Adrenalin Edition** (version 24.6.1 or newer) is installed on your Windows host. WSL2 automatically exposes your GPU via `/dev/dxg`.
> 2. **WSL2 Runtime Bridge (`hsa-runtime-rocr4wsl-amdgpu`):** Unlike bare-metal Linux which uses `/dev/kfd`, WSL2 requires AMD's user-space WSL bridge to communicate across `/dev/dxg`. Install this runtime in Debian WSL before configuring the Python environment:
>    ```bash
>    # Add AMD ROCm repository key & package
>    sudo apt update && sudo apt -y install wget gnupg2
>    sudo mkdir -p --mode=0755 /etc/apt/keyrings
>    wget https://repo.radeon.com/rocm/rocm.gpg.key -O - | gpg --dearmor | sudo tee /etc/apt/keyrings/rocm.gpg > /dev/null
>    wget https://repo.radeon.com/amdgpu-install/6.2.3/ubuntu/noble/amdgpu-install_6.2.60203-1_all.deb
>    sudo apt -y install ./amdgpu-install_6.2.60203-1_all.deb
>    sudo apt update
>
>    # Install WSL runtime bridge (--no-dkms is mandatory to avoid compiling bare-metal kernel modules)
>    sudo amdgpu-install -y --usecase=wsl,rocm --no-dkms
>    ```
>    Verify GPU visibility with `/opt/rocm/bin/rocminfo`.
> 3. **HIP Translation:** PyTorch for ROCm uses HIP to expose the standard `torch.cuda` API, so setting `KERAS_BACKEND="torch"` automatically gives **both PyTorch and Keras 3** full AMD GPU acceleration!

### Step 2C: Create the Shared Virtual Environment in `/opt/keras-rocm`

```bash
sudo mkdir -p /opt/keras-rocm
sudo python3 -m venv /opt/keras-rocm
```

### Step 3C: Install PyTorch (ROCm), Keras 3, ONNX Tools & Bridge Runtime

```bash
# 1. Upgrade pip, setuptools, and wheel inside the venv
sudo /opt/keras-rocm/bin/pip install --upgrade pip setuptools wheel

# 2. Install ROCm-enabled PyTorch and Torchvision from the official PyTorch ROCm repository
sudo /opt/keras-rocm/bin/pip install torch torchvision --index-url https://download.pytorch.org/whl/rocm6.2

# 3. Replace PyTorch's bundled bare-metal libhsa-runtime64.so with the WSL2-compatible version
TORCH_LIB=$(sudo /opt/keras-rocm/bin/python -c "import torch, os; print(os.path.join(os.path.dirname(torch.__file__), 'lib'))")
sudo rm -f "${TORCH_LIB}"/libhsa-runtime64.so*
sudo cp /opt/rocm/lib/libhsa-runtime64.so.1.2 "${TORCH_LIB}/libhsa-runtime64.so"

# 4. Install Keras 3 + ONNX export/quantization tools
sudo /opt/keras-rocm/bin/pip install keras onnx onnxscript onnxruntime numpy

# 5. Configure Keras to automatically use the PyTorch backend upon activation
echo 'export KERAS_BACKEND="torch"' | sudo tee -a /opt/keras-rocm/bin/activate
```

### Step 4C: Set Permissions So Every User Can Access `/opt/keras-rocm`

Grant read and execute permissions to all users so every user can activate the environment and run scripts, while only `sudo` administrators can install or upgrade packages:

```bash
sudo chmod -R a+rX /opt/keras-rocm
```

### Step 5C: Make It Easy for Every User to Activate (`/opt/keras-rocm`)

Any user on the system can activate the environment directly by running:

```bash
source /opt/keras-rocm/bin/activate
```

To provide a convenient global shortcut command (`keras-rocm-env`) for **all users** on the Debian WSL instance, add a profile script under `/etc/profile.d/`:

```bash
sudo tee /etc/profile.d/keras-rocm-env.sh > /dev/null << 'EOF'
# Shortcut for any user to activate the shared Keras + PyTorch AMD ROCm environment
alias keras-rocm-env="source /opt/keras-rocm/bin/activate"
EOF

sudo chmod +r /etc/profile.d/keras-rocm-env.sh
```

#### Verify the AMD ROCm Installation
Open a new terminal (or run `source /etc/profile.d/keras-rocm-env.sh`), activate the environment, and verify that ROCm/HIP is detected (note that PyTorch exposes ROCm devices via `torch.cuda.is_available()` and `torch.version.hip`):

```bash
keras-rocm-env
python -c "import keras, torch; print('Keras:', keras.__version__, '| Backend:', keras.backend.backend(), '| PyTorch:', torch.__version__, '| ROCm HIP:', torch.version.hip, '| GPU Available:', torch.cuda.is_available())"
```

Expected output:
```text
Keras: 3.x.x | Backend: torch | PyTorch: 2.x.x+rocm6.2 | ROCm HIP: 6.2.x | GPU Available: True
```
