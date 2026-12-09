"""PestDetectorNode: the pest_detector ROS node, camera in, located detections out."""
from __future__ import absolute_import, division

import cv2
import message_filters
import numpy as np
import rospy
import tf2_ros
from cv_bridge import CvBridge
from sensor_msgs.msg import CameraInfo, CompressedImage, Image
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose

from pest_detector.labels import LABELS
from pest_detector.vision import DepthCamera, RuleBasedDetector, SignLocator, TubeCheck, Viewpoint
from pest_detector.vision.annotate import draw


class PestDetectorNode(object):
    """Runs the detector (RuleBasedDetector, or anything else with the Detector interface)
    on the colour camera a few times a second, and works out where each sign is in 3D
    from the depth image (SignLocator). Signs in the wrong place are dropped.

    Subscribes to camera/rgb/image_raw, camera/depth/image_raw and camera/rgb/camera_info,
    and needs TF from the camera to ~ground_frame and ~level_frame. Publishes:

      /pest_detection/detections        vision_msgs/Detection2DArray, header = the image's.
                                        results[0].id = class (1 termite_mud_tube,
                                        2 rodent_droppings, 3 rodent_burrow), .score,
                                        .pose = 3D position in the camera frame
      /pest_detection/image/compressed  the camera frame with detections drawn on it (JPEG)"""

    def __init__(self):
        p = rospy.get_param
        self.detector = RuleBasedDetector()
        self.period = 1.0 / p("~rate", 3.0)  # detection runs this often (Hz), not every frame
        self.ground_frame = p("~ground_frame", "base_footprint")
        self.level_frame = p("~level_frame", "odom")  # gravity-aligned, for heights
        self.camera = DepthCamera(p("~min_depth", 0.6), p("~max_depth", 8.0))
        self.locator = SignLocator(self.camera, TubeCheck(self.camera, p("~tube_min_width", 0.007)))  # m
        self.bridge = CvBridge()
        self.last = 0.0
        self.tf = tf2_ros.Buffer()
        tf2_ros.TransformListener(self.tf)

        self.det_pub = rospy.Publisher("pest_detection/detections", Detection2DArray, queue_size=5)
        self.img_pub = rospy.Publisher("pest_detection/image/compressed", CompressedImage, queue_size=2)
        rospy.Subscriber("camera/rgb/camera_info", CameraInfo, self.on_info, queue_size=1)
        rgb = message_filters.Subscriber("camera/rgb/image_raw", Image, queue_size=2, buff_size=2 ** 24)
        depth = message_filters.Subscriber("camera/depth/image_raw", Image, queue_size=2, buff_size=2 ** 24)
        message_filters.ApproximateTimeSynchronizer([rgb, depth], 4, 0.05).registerCallback(self.on_images)

    def on_info(self, msg):
        self.camera.set_intrinsics(msg.K[0], msg.K[4], msg.K[2], msg.K[5])

    def on_images(self, rgb_msg, depth_msg):
        now = rospy.get_time()
        if not self.camera.ready or now - self.last < self.period:
            return
        self.last = now
        bgr = self.bridge.imgmsg_to_cv2(rgb_msg, "bgr8")
        depth = self.bridge.imgmsg_to_cv2(depth_msg).astype(np.float32)
        if depth_msg.encoding == "16UC1":  # millimetres on the real Astra
            depth /= 1000.0
        view = self.viewpoint(rgb_msg.header)
        if view is None:
            return

        out = Detection2DArray(header=rgb_msg.header)
        for det in self.detector.detect(bgr):
            point = self.locator.locate(det, depth, view)
            if point is None:
                continue
            out.detections.append(self.message(det, point, rgb_msg.header))
            draw(bgr, det)
        self.det_pub.publish(out)
        jpeg = CompressedImage(header=rgb_msg.header, format="jpeg")
        jpeg.data = cv2.imencode(".jpg", bgr, [cv2.IMWRITE_JPEG_QUALITY, 75])[1].tobytes()
        self.img_pub.publish(jpeg)

    def viewpoint(self, header):
        """Where the camera was when the frame was taken (Viewpoint), or None if TF doesn't
        have it."""
        def lookup(target, source):
            return self.tf.lookup_transform(target, source, header.stamp, rospy.Duration(0.1))
        try:
            return Viewpoint.from_transforms(lookup(self.ground_frame, header.frame_id),
                                             lookup(self.level_frame, header.frame_id),
                                             lookup(self.level_frame, self.ground_frame))
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException):
            return None

    @staticmethod
    def message(det, point, header):
        """A located detection as a vision_msgs/Detection2D."""
        d = Detection2D(header=header)
        x, y, w, h = det.box
        d.bbox.center.x, d.bbox.center.y, d.bbox.size_x, d.bbox.size_y = x + w / 2.0, y + h / 2.0, w, h
        hyp = ObjectHypothesisWithPose(id=LABELS.index(det.label) + 1, score=det.score)
        hyp.pose.pose.position.x, hyp.pose.pose.position.y, hyp.pose.pose.position.z = point
        hyp.pose.pose.orientation.w = 1.0
        d.results.append(hyp)
        return d
