# aurovas-ml: aurovas:humble + the Python side (segmentation + imitation learning) on the Jetson GPU.
#
#   cd ~/Code/Aurovas/liralab_kinova/docker
#   docker build -f Dockerfile.ml -t aurovas-ml:humble .        # ~20 min the first time (PyTorch)
#
# Versions: torch 2.10.0 + cu130 as on the lab PC (ACT/requirements.txt). The image has Python 3.10 (Ubuntu
# 22.04 / Humble), and lerobot 0.4.4 is the last release for Python 3.10 (0.5+ needs 3.12); it already has
# the policies.* / make_pre_post_processors API used by ACT/liralab.
FROM aurovas:humble

ENV PIP_NO_CACHE_DIR=1

# PyTorch for JetPack 7 (CUDA 13): official cu130 aarch64 wheels
RUN pip3 install torch==2.10.0 torchvision==0.25.0 --index-url https://download.pytorch.org/whl/cu130

# pip of Ubuntu 22.04 (22.0) cannot build evdev (pynput, a lerobot dependency): newer pip first
RUN python3 -m pip install -U pip wheel

# lerobot and the segmentation libraries, never replacing the torch above
RUN echo "torch==2.10.0+cu130\ntorchvision==0.25.0+cu130" > /tmp/torch.txt \
 && pip3 install -c /tmp/torch.txt "lerobot==0.4.4" "albumentations==2.0.8" "segmentation-models-pytorch==0.5.0" \
        monai timm scipy matplotlib \
 && pip3 install "setuptools==65.7.0"

# Build-time check (no GPU while building: CUDA False here)
RUN python3 -c "import torch, torchvision, lerobot, albumentations, monai, segmentation_models_pytorch, cv2, numpy; \
from lerobot.policies.act.modeling_act import ACTPolicy; \
print('OK torch', torch.__version__, '| lerobot', lerobot.__version__ if hasattr(lerobot,'__version__') else '0.4.4', \
'| cv2', cv2.__version__, '| numpy', numpy.__version__)"
