"""vision_hand: reads the JPEG frames vision_face publishes in HAND mode, finds the hand with MediaPipe, classifies it with the
scikit-learn model and publishes one JSON per frame on vision_face/hand:
    {"stamp":12.3,"present":true,"label":"Kertas","confidence":0.97,"probs":{...}}   or   {"stamp":12.4,"present":false}
It never drives anything. vision_face turns "Kertas held for 0.7 s" into the trigger (hand_trigger_.hpp)."""
import json
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String

from vision_hand.classifier import DEFAULT_CLASS_NAMES, HandClassifier, normalize_landmarks, pick_largest


class HandNode(Node):
    def __init__(self):
        super().__init__('hand_node')
        model_path = self.declare_parameter('model_path', '~/Documents/project/handpose/hand_model.pkl').value
        names = list(self.declare_parameter('class_names', DEFAULT_CLASS_NAMES).value)
        frame_topic = self.declare_parameter('frame_topic', 'vision_face/hand_frame').value
        out_topic = self.declare_parameter('out_topic', 'vision_face/hand').value
        self.mirror = bool(self.declare_parameter('mirror', True).value)
        max_hands = int(self.declare_parameter('max_hands', 2).value)       # several hands in view: the biggest one counts (pick_largest)
        det = float(self.declare_parameter('min_detection_confidence', 0.7).value)
        trk = float(self.declare_parameter('min_tracking_confidence', 0.5).value)

        self.classifier = HandClassifier(model_path, names)
        import mediapipe as mp                    # imported late: the unit tests do not need it
        self.hands = mp.solutions.hands.Hands(static_image_mode=False, max_num_hands=max_hands,
                                              min_detection_confidence=det, min_tracking_confidence=trk)
        self.pub = self.create_publisher(String, out_topic, 10)
        self.create_subscription(CompressedImage, frame_topic, self.on_frame, qos_profile_sensor_data)
        self.n = 0
        self.t_log = time.time()
        self.get_logger().info('hand_node: model %s, classes %s, frames from %s -> %s' % (model_path, names, frame_topic, out_topic))

    def on_frame(self, msg):
        img = cv2.imdecode(np.frombuffer(bytes(msg.data), np.uint8), cv2.IMREAD_COLOR)
        if img is None:
            return
        if self.mirror:
            img = cv2.flip(img, 1)
        res = self.hands.process(cv2.cvtColor(img, cv2.COLOR_BGR2RGB))
        out = {'stamp': round(time.time(), 3), 'present': False}
        if res.multi_hand_landmarks:
            boxes = [(max(p.y for p in h.landmark) - min(p.y for p in h.landmark), max(p.x for p in h.landmark) - min(p.x for p in h.landmark))
                     for h in res.multi_hand_landmarks]
            lm = res.multi_hand_landmarks[pick_largest(boxes)].landmark
            label, conf, probs = self.classifier.predict(normalize_landmarks([(p.x, p.y) for p in lm]))
            out.update(present=True, label=label, confidence=round(conf, 3), probs={k: round(v, 3) for k, v in probs.items()})
        m = String()
        m.data = json.dumps(out)
        self.pub.publish(m)
        self.n += 1
        if time.time() - self.t_log > 5.0:
            self.get_logger().info('%.1f frames/s, last: %s' % (self.n / (time.time() - self.t_log), m.data))
            self.n = 0
            self.t_log = time.time()


def main():
    rclpy.init()
    node = HandNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
