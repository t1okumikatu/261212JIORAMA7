import cv2, time, numpy as np

URL = "http://192.168.3.1/stream"
WIN = "ESP32-S3 CAM"
RETRY = 0.5       # 秒: STOP中の再接続間隔
TIMEOUT_MS = 800  # 接続待ち・映像待ちのタイムアウト

cv2.namedWindow(WIN, cv2.WINDOW_NORMAL)
cv2.resizeWindow(WIN, 320, 240)


def show_stop(msg="STOP: no stream"):
    img = np.zeros((240, 320, 3), np.uint8)
    cv2.putText(img, msg, (10, 120), cv2.FONT_HERSHEY_SIMPLEX,
                0.7, (0, 0, 255), 2)
    cv2.imshow(WIN, img)
    return cv2.waitKey(1) & 0xFF


def stop_wait():
    """STOP表示を RETRY 秒続ける。qで終了"""
    t = time.time()
    while time.time() - t < RETRY:
        if show_stop() == ord("q"):
            cv2.destroyAllWindows()
            raise SystemExit


while True:
    cap = cv2.VideoCapture(
        URL, cv2.CAP_FFMPEG,
        [cv2.CAP_PROP_OPEN_TIMEOUT_MSEC, TIMEOUT_MS,
         cv2.CAP_PROP_READ_TIMEOUT_MSEC, TIMEOUT_MS])

    # STOP: 接続できない間は赤い画面で再試行
    if not cap.isOpened():
        cap.release()
        stop_wait()
        continue

    # GO: 映像が来ている間は表示
    while True:
        ok, frame = cap.read()
        if not ok:
            break                       # 途切れたらSTOPへ
        cv2.imshow(WIN, frame)
        if cv2.waitKey(1) & 0xFF == ord("q"):
            cap.release()
            cv2.destroyAllWindows()
            raise SystemExit

    cap.release()
    stop_wait()                         # 途切れた直後もSTOP表示してから再接続