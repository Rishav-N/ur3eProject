from pathlib import Path

CAMERA_MATRIX_PATH = Path(__file__).with_name('config') / 'logitech_webcam_640x480.yaml'
PERSPECTIVE_MATRIX_PATH = Path.home() / '.ros' / 'ur3e_enme480' / 'perspective_matrix.npy'
