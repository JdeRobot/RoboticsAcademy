import cv2
import os
import json

MODEL = os.path.join("/resources", "models", "yolo26n.onnx")
LABELS = os.path.join("/resources", "models", "coco80.json")
SIZE = 640


class BoundingBox:
    def __init__(self, identifier, class_id, score, xmin, ymin, xmax, ymax):
        self.id = identifier
        self.class_id = class_id
        self.score = score
        self.xmin = xmin
        self.ymin = ymin
        self.xmax = xmax
        self.ymax = ymax

    def __str__(self):
        s = "[id:{}\nclass:{}\nscore:{}\nxmin:{}\nymin:{}\nxmax:{}\nymax:{}\n".format(
            self.id,
            self.class_id,
            self.score,
            self.xmin,
            self.ymin,
            self.xmax,
            self.ymax,
        )
        return s


class NeuralNetwork:
    def __init__(self):
        self.net = cv2.dnn.readNetFromONNX(MODEL)

        with open(LABELS) as stream:
            self.classes = json.load(stream)

    def detect(self, img):
        height, width = img.shape[:2]
        gain = min(SIZE / width, SIZE / height)
        new_width, new_height = round(width * gain), round(height * gain)
        resized = cv2.resize(img, (new_width, new_height))
        left, top = (SIZE - new_width) // 2, (SIZE - new_height) // 2
        padded = cv2.copyMakeBorder(
            resized,
            top,
            SIZE - new_height - top,
            left,
            SIZE - new_width - left,
            cv2.BORDER_CONSTANT,
            value=(114, 114, 114),
        )

        self.net.setInput(
            cv2.dnn.blobFromImage(
                padded,
                scalefactor=1.0 / 255,
                size=(SIZE, SIZE),
                swapRB=True,
                crop=False,
            )
        )
        output = self.net.forward()

        detections = output[0][output[0, :, 4] >= 0.35].copy()
        detections[:, [0, 2]] = (detections[:, [0, 2]] - left) / gain
        detections[:, [1, 3]] = (detections[:, [1, 3]] - top) / gain
        detections[:, [0, 2]] = detections[:, [0, 2]].clip(0, width)
        detections[:, [1, 3]] = detections[:, [1, 3]].clip(0, height)

        return detections

    # Get bounding boxes function
    def getBoundingBoxes(self, img):
        rows = img.shape[0]
        cols = img.shape[1]
        detections = self.detect(img)
        bounding_boxes = []

        for x1, y1, x2, y2, score, class_id in detections:
            bounding_box = BoundingBox(
                int(class_id),
                self.classes[int(class_id)],
                float(score),
                int(round(x1)),
                int(round(y1)),
                int(round(x2)),
                int(round(y2)),
            )
            bounding_boxes.append(bounding_box)

        return bounding_boxes
