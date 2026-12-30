N8RO_ROOT = r"C:\N8RO"  # laboratuvardaki sabit N8RO kurulum yolu
N8RO_LENS_SDK_ROOT = r"C:\N8RO-Lens\sdk"
SENSOR_FILE = N8RO_ROOT + r"\data\lens\n8ro\sensors\Sample Day Camera.json"

# Lens SDK baglanti ayarlari (None = varsayilan sharedMemory segmenti)
LENS_CONNECTION = None
LENS_SENSOR_ID = 1
DEFAULT_SOURCE = "sdk"  # "sdk" veya "mss"

HFOV_DEG = 60.0
TARGET_H_M = 1.75

PLUGIN_HOST = "127.0.0.1"
PLUGIN_PORT = 47010
SEND_RATE_HZ = 15.0

CAPTURE_REGION = {
    "left": 0,
    "top": 0,
    "width": 1280,
    "height": 720,
}

SMOOTHING_WINDOW = 5
MIN_CONFIDENCE = 0.25

AIM_TOLERANCE_DEG = 5.0
MAX_FIRE_RANGE_M = 15.0