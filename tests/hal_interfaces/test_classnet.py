import unittest
import numpy as np
from unittest.mock import MagicMock, mock_open, patch

from hal_interfaces.general.classnet import BoundingBox, NeuralNetwork


class TestBoundingBox(unittest.TestCase):
    """Test the BoundingBox class functionality"""

    def setUp(self):
        """Set up a sample bounding box for tests"""
        self.bbox = BoundingBox(
            identifier=1,  # ID
            class_id=1,  # Person class
            score=0.95,  # 95% confidence
            xmin=100.0,  # Left boundary
            ymin=150.0,  # Top boundary
            xmax=300.0,  # Right boundary
            ymax=400.0,  # Bottom boundary
        )

    def test_initialization(self):
        """Test that BoundingBox initializes with correct values"""
        self.assertEqual(self.bbox.id, 1)
        self.assertEqual(self.bbox.class_id, 1)
        self.assertEqual(self.bbox.score, 0.95)
        self.assertEqual(self.bbox.xmin, 100.0)
        self.assertEqual(self.bbox.ymin, 150.0)
        self.assertEqual(self.bbox.xmax, 300.0)
        self.assertEqual(self.bbox.ymax, 400.0)

    def test_string_representation(self):
        """Test the string representation of BoundingBox"""
        bbox_str = str(self.bbox)
        self.assertIn("id:1", bbox_str)
        self.assertIn("class:1", bbox_str)
        self.assertIn("score:0.95", bbox_str)
        self.assertIn("xmin:100.0", bbox_str)
        self.assertIn("ymin:150.0", bbox_str)
        self.assertIn("xmax:300.0", bbox_str)
        self.assertIn("ymax:400.0", bbox_str)


class TestNeuralNetworkMocked(unittest.TestCase):
    """Test NeuralNetwork class with mocked OpenCV DNN"""

    @patch(
        "builtins.open",
        mock_open(read_data='["person", "bicycle", "car"]'),
    )
    @patch("hal_interfaces.general.classnet.cv2.dnn.readNetFromONNX")
    def setUp(self, mock_read_net):
        """Set up a NeuralNetwork with mocked OpenCV ONNX DNN"""
        self.mock_net = MagicMock()
        mock_read_net.return_value = self.mock_net

        # Test camera image: height=480, width=640, 3 color channels
        self.test_img = np.ones((480, 640, 3), dtype=np.uint8) * 128

        # Fake YOLO output rows: [x1, y1, x2, y2, score, class_id]
        # Note: 640x480 padded to 640x640 adds top=80px gray bar
        self.raw_detections = np.array(
            [
                [100.0, 180.0, 300.0, 480.0, 0.95, 0.0],  # person (kept)
                [50.0, 100.0, 200.0, 300.0, 0.20, 2.0],  # car (dropped < 0.35)
                [350.0, 200.0, 700.0, 600.0, 0.80, 1.0],  # bicycle (kept, clipped)
            ]
        )

        self.neural_network = NeuralNetwork()

    def test_detect_method(self):
        """Test detect filters low scores and removes letterbox padding"""
        # Shape (1, 3, 6) matches YOLO ONNX output
        self.mock_net.forward.return_value = np.array([self.raw_detections])

        result = self.neural_network.detect(self.test_img)

        self.mock_net.setInput.assert_called_once()
        self.mock_net.forward.assert_called_once()

        expected = np.array(
            [
                [100.0, 100.0, 300.0, 400.0, 0.95, 0.0],
                [350.0, 120.0, 640.0, 480.0, 0.80, 1.0],
            ]
        )
        np.testing.assert_allclose(result, expected)

    def test_get_bounding_boxes(self):
        """Test getBoundingBoxes converts detections into BoundingBox objects"""
        self.mock_net.forward.return_value = np.array([self.raw_detections])

        boxes = self.neural_network.getBoundingBoxes(self.test_img)

        self.assertEqual(len(boxes), 2)

        # First box: person (y shifted up by 80px gray bar)
        self.assertEqual(boxes[0].id, 0)
        self.assertEqual(boxes[0].class_id, "person")
        self.assertAlmostEqual(boxes[0].score, 0.95)
        self.assertEqual(boxes[0].xmin, 100)
        self.assertEqual(boxes[0].ymin, 100)
        self.assertEqual(boxes[0].xmax, 300)
        self.assertEqual(boxes[0].ymax, 400)

        # Second box: bicycle (clipped to 640x480 image bounds)
        self.assertEqual(boxes[1].id, 1)
        self.assertEqual(boxes[1].class_id, "bicycle")
        self.assertAlmostEqual(boxes[1].score, 0.80)
        self.assertEqual(boxes[1].xmin, 350)
        self.assertEqual(boxes[1].ymin, 120)
        self.assertEqual(boxes[1].xmax, 640)
        self.assertEqual(boxes[1].ymax, 480)


if __name__ == "__main__":
    unittest.main()
