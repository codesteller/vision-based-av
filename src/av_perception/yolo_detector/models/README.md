# Place YOLO model files here
# 
# For TensorRT optimization on Jetson AGX Orin:
# 1. Place yolov11s.pt here
# 2. The node will automatically export to TensorRT on first run
# 3. After export, yolov11s.engine will be created for faster inference
#
# Download YOLOv11s:
#   wget https://github.com/ultralytics/assets/releases/download/v8.2.0/yolov11s.pt
#
# Or export manually:
#   from ultralytics import YOLO
#   model = YOLO('yolov11s.pt')
#   model.export(format='engine', device=0, half=True)
