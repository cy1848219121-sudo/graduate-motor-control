import cv2
import threading
import time
import numpy as np


class CameraReader:
    def __init__(self, device, width=640, height=480, fps=30):
        self.device = device
        self.width = width
        self.height = height
        self.fps = fps

        self.cap = cv2.VideoCapture(device, cv2.CAP_V4L2)

        # 使用 MJPG 可以明显降低 USB 带宽压力
        fourcc = cv2.VideoWriter_fourcc(*"MJPG")
        self.cap.set(cv2.CAP_PROP_FOURCC, fourcc)
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        self.cap.set(cv2.CAP_PROP_FPS, fps)
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)

        if not self.cap.isOpened():
            raise RuntimeError(f"无法打开摄像头: {device}")

        self.frame = None
        self.running = True
        self.lock = threading.Lock()

        self.thread = threading.Thread(target=self.update, daemon=True)

    def start(self):
        self.thread.start()

    def update(self):
        while self.running:
            ret, frame = self.cap.read()
            if ret:
                with self.lock:
                    self.frame = frame
            else:
                time.sleep(0.01)

    def read(self):
        with self.lock:
            if self.frame is None:
                return None
            return self.frame.copy()

    def stop(self):
        self.running = False
        self.thread.join(timeout=1)
        self.cap.release()


def make_blank(width, height, text):
    img = np.zeros((height, width, 3), dtype=np.uint8)
    cv2.putText(
        img,
        text,
        (30, height // 2),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.8,
        (255, 255, 255),
        2
    )
    return img


def add_label(frame, label):
    cv2.putText(
        frame,
        label,
        (20, 40),
        cv2.FONT_HERSHEY_SIMPLEX,
        1.0,
        (0, 255, 0),
        2
    )
    return frame

def main():
    # 根据你的实际设备修改这里
    camera_devices = [
        "/dev/video10",   # 左摄像头
        "/dev/video3",    # 中摄像头
        "/dev/video5"     # 右摄像头
    ]

    width = 640
    height = 480
    fps = 30

    labels = ["Operation", "laryngoscope", "bronchoscope"]

    cameras = []

    # 录制相关变量
    is_recording = False
    video_writer = None

    # 三路画面横向拼接后的尺寸
    output_width = width * 3
    output_height = height

    try:
        for dev in camera_devices:
            cam = CameraReader(dev, width, height, fps)
            cam.start()
            cameras.append(cam)
            print(f"已打开摄像头: {dev}")

        time.sleep(1)

        print("按 r 开始/停止录制")
        print("按 s 保存当前截图")
        print("按 q 退出程序")

        while True:
            frames = []

            for i, cam in enumerate(cameras):
                frame = cam.read()

                if frame is None:
                    frame = make_blank(width, height, f"{labels[i]} NO SIGNAL")
                else:
                    frame = cv2.resize(frame, (width, height))
                    frame = add_label(frame, f"{labels[i]}")

                frames.append(frame)

            # 三路画面横向拼接
            combined = np.hstack(frames)

            # 如果正在录制，在画面左上角加 REC 标志
            if is_recording:
                cv2.putText(
                    combined,
                    "REC",
                    (20, 40),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    1.2,
                    (0, 0, 255),
                    3
                )

                if video_writer is not None:
                    video_writer.write(combined)

            cv2.imshow("Three Cameras: Operation | laryngoscope | bronchoscope", combined)

            key = cv2.waitKey(1) & 0xFF

            # 按 q 退出
            if key == ord("q"):
                break

            # 按 s 保存当前三路截图
            if key == ord("s"):
                filename = f"three_cameras_{int(time.time())}.jpg"
                cv2.imwrite(filename, combined)
                print(f"已保存截图: {filename}")

            # 按 r 开始/停止录制
            if key == ord("r"):
                if not is_recording:
                    # 开始录制
                    filename = time.strftime("three_cameras_%Y%m%d_%H%M%S.avi")

                    # MJPG 编码 CPU 压力相对小，但文件会比较大
                    fourcc = cv2.VideoWriter_fourcc(*"MJPG")

                    video_writer = cv2.VideoWriter(
                        filename,
                        fourcc,
                        fps,
                        (output_width, output_height)
                    )

                    if not video_writer.isOpened():
                        print("录像文件创建失败")
                        video_writer = None
                    else:
                        is_recording = True
                        print(f"开始录制: {filename}")

                else:
                    # 停止录制
                    is_recording = False

                    if video_writer is not None:
                        video_writer.release()
                        video_writer = None

                    print("停止录制")

    finally:
        if video_writer is not None:
            video_writer.release()

        for cam in cameras:
            cam.stop()

        cv2.destroyAllWindows()

if __name__ == "__main__":
    main()