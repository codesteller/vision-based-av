# Place segmentation model files here
#
# Supported models:
# 1. DeepLabV3-MobileNetV3 (default, uses torchvision pretrained)
# 2. BiSeNetV2 (custom ONNX/TensorRT)
# 3. PIDNet (custom ONNX/TensorRT)
# 4. YOLOv11-seg (Ultralytics)
#
# For TensorRT optimization on Jetson:
# 1. Export model to ONNX
# 2. Convert ONNX to TensorRT engine using trtexec
#
# Example for BiSeNetV2:
#   trtexec --onnx=bisenetv2.onnx \
#           --saveEngine=bisenetv2.engine \
#           --fp16 \
#           --workspace=4096
