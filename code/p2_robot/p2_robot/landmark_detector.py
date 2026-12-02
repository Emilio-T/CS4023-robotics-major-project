"""Detect tour stop markers with a webcam or a TurtleBot ROS camera topic."""

import argparse

import cv2


STOP_NAMES = {
    0: 'Stop 1',
    1: 'Stop 2',
    2: 'Stop 3',
    3: 'Stop 4',
    4: 'Stop 5',
}


def detect_landmarks(frame, detector):
    """Return each marker's ID, stop name, and corners."""
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    corners, ids, _ = detector.detectMarkers(gray)
    landmarks = []

    if ids is None:
        return landmarks

    ids = ids.flatten()
    for index in range(len(ids)):
        marker_id = int(ids[index])
        name = STOP_NAMES.get(marker_id, 'Unknown stop')
        landmarks.append({
            'id': marker_id,
            'name': name,
            'corners': corners[index],
        })

    return landmarks


def draw_landmarks(frame, landmarks):
    """Draw the marker borders and stop names on the image."""
    for landmark in landmarks:
        points = landmark['corners'].reshape(4, 2).astype(int)
        cv2.polylines(frame, [points], True, (0, 255, 0), 2)

        x = int(points[0][0])
        y = max(25, int(points[0][1]) - 10)
        label = f"{landmark['name']} (ID {landmark['id']})"
        cv2.putText(frame, label, (x, y), cv2.FONT_HERSHEY_SIMPLEX,
                    0.7, (0, 255, 0), 2)


def run_robot_camera(topic, detector):
    import numpy as np
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CompressedImage

    rclpy.init(args=[])
    node = rclpy.create_node('tour_marker_camera_test')
    quit_requested = False

    def on_frame(msg):
        nonlocal quit_requested
        if not msg.data:
            return
        frame = cv2.imdecode(np.frombuffer(msg.data, dtype=np.uint8), cv2.IMREAD_COLOR)
        if frame is None:
            node.get_logger().warning('Could not decode camera frame.', throttle_duration_sec=5.0)
            return
        draw_landmarks(frame, detect_landmarks(frame, detector))
        cv2.imshow('Landmark detection', frame)
        quit_requested = cv2.waitKey(1) & 0xFF == ord('q')

    node.create_subscription(CompressedImage, topic, on_frame, qos_profile_sensor_data)
    print(f'Waiting for camera frames on {topic}. Press q in the video window to quit.', flush=True)
    try:
        while rclpy.ok() and not quit_requested:
            rclpy.spin_once(node, timeout_sec=0.25)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
        cv2.destroyAllWindows()


def main():
    """Read webcam frames until q is pressed."""
    parser = argparse.ArgumentParser(description='Detect tour stop markers.')
    parser.add_argument('--camera', type=int, default=0,
                        help='Camera number, starting at 0.')
    parser.add_argument('--ros-topic', help='ROS compressed color image topic.')
    args = parser.parse_args()

    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    if hasattr(cv2.aruco, 'ArucoDetector'):
        detector = cv2.aruco.ArucoDetector(dictionary)
    else:
        # Older OpenCV releases expose detection as a module function.
        from functools import partial
        from types import SimpleNamespace
        detector = SimpleNamespace(detectMarkers=partial(cv2.aruco.detectMarkers, dictionary=dictionary))
    if args.ros_topic:
        run_robot_camera(args.ros_topic, detector)
        return
    camera = cv2.VideoCapture(args.camera)

    try:
        if not camera.isOpened():
            raise SystemExit('Could not open the camera. Try --camera 1.')

        print('Press q in the camera window to quit.')
        while True:
            success, frame = camera.read()
            if not success:
                raise SystemExit('Could not read a frame from the camera.')

            landmarks = detect_landmarks(frame, detector)
            draw_landmarks(frame, landmarks)
            cv2.imshow('Landmark detection', frame)

            if cv2.waitKey(1) & 0xFF == ord('q'):
                break
    finally:
        camera.release()
        cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
