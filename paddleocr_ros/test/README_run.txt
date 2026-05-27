Install command:
python3 -m pip install paddleocr
python3 -m pip install "numpy<2" paddlepaddle

Import test command:
python3 -c "from paddleocr import PaddleOCR; print('PaddleOCR import OK')"

Dataset paths explored:
/home/asmr/Desktop/kaist_urban_datasets/urban30-gangnam
/home/asmr/Desktop/kaist_urban_datasets/urban30-gangnam/urban30-gangnam_img/urban30-gangnam/image
/home/asmr/Desktop/kaist_urban_datasets/urban30-gangnam/urban30-gangnam_img/urban30-gangnam/image/stereo_left
/home/asmr/Desktop/kaist_urban_datasets/urban30-gangnam/urban30-gangnam_img/urban30-gangnam/image/stereo_right

Source images used for OCR test:
sample1.png <= /home/asmr/Desktop/kaist_urban_datasets/urban30-gangnam/urban30-gangnam_img/urban30-gangnam/image/stereo_left/1544676739429751143.png
sample2.png <= /home/asmr/Desktop/kaist_urban_datasets/urban30-gangnam/urban30-gangnam_img/urban30-gangnam/image/stereo_left/1544676859330804657.png
sample3.png <= /home/asmr/Desktop/kaist_urban_datasets/urban30-gangnam/urban30-gangnam_img/urban30-gangnam/image/stereo_left/1544676979332535794.png

Copied test images:
/home/asmr/paddleocr_test/sample1.png
/home/asmr/paddleocr_test/sample2.png
/home/asmr/paddleocr_test/sample3.png

Run command:
python3 /home/asmr/paddleocr_scripts/test_korean_ocr.py

Result JSON location:
/home/asmr/paddleocr_results/sample1.json
/home/asmr/paddleocr_results/sample2.json
/home/asmr/paddleocr_results/sample3.json

Visualization image location:
/home/asmr/paddleocr_results/sample1_vis.png
/home/asmr/paddleocr_results/sample2_vis.png
/home/asmr/paddleocr_results/sample3_vis.png

Model storage location:
Requested base dir:
/home/asmr/paddleocr_models
Actual PaddleX cache dir used by PaddleOCR 3.4 script:
/home/asmr/paddleocr_models
Downloaded official models are expected under:
/home/asmr/paddleocr_models/official_models

Environment variables:
PADDLE_OCR_BASE_DIR=/home/asmr/paddleocr_models
PADDLE_PDX_CACHE_HOME=/home/asmr/paddleocr_models
PADDLE_PDX_DISABLE_MODEL_SOURCE_CHECK=True

OpenRatSLAM2-friendly output format:
Each detection record is saved close to:
{text, bbox, conf, image_path}

Meaning:
text: recognized string
bbox: polygon points for the detected text region
conf: recognition confidence
image_path: image file used for that detection
