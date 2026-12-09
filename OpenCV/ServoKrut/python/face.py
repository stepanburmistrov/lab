"""Выбираем самое крупное лицо в кадре."""
import csv
import time
from datetime import datetime
from pathlib import Path

import cv2
import serial
from serial.tools import list_ports
import mediapipe as mp

# Настройки этого примера. Запустите файл обычной кнопкой Run.
CAMERA = 0             # номер камеры
PORT = None            # автопоиск платы или, например, "COM5"
DEMO = False           # True — не открывать порты, только показывать углы
SAVE_CSV = False       # True — записывать координаты и команды рядом со скриптом
DIRECTIONS = [-1, 1]   # знаки поворота и наклона
LIMITS = [(60, 120), (70, 110)]
DEAD = 0.10            # размер зоны покоя относительно половины кадра
GAIN = 42              # скорость изменения команды у края кадра


# Поиск объекта в кадре
class Face:
    def __init__(self):
        self.model = mp.solutions.face_detection.FaceDetection(min_detection_confidence=.6)

    def detect(self, frame):
        result = self.model.process(cv2.cvtColor(frame, cv2.COLOR_BGR2RGB))
        if not result.detections:
            return
        boxes = [d.location_data.relative_bounding_box for d in result.detections]
        b = max(boxes, key=lambda box: box.width * box.height)
        h, w = frame.shape[:2]
        x, y = round(b.xmin*w), round(b.ymin*h)
        width, height = round(b.width*w), round(b.height*h)
        cv2.rectangle(frame, (x, y), (x+width, y+height), (30, 230, 255), 2)
        return x+width//2, y+height//2


# Обмен с Arduino и расчёт углов
def connect(port=None):
    ports = [port] if port else [p.device for p in list_ports.comports()]
    for name in ports:
        print("PING ->", name, flush=True)
        board = None
        found = False
        try:
            board = serial.Serial(name, 9600, timeout=.12, write_timeout=.5)
            # При открытии порта Nano может перезагрузиться.
            board.reset_input_buffer()
            for _ in range(8):
                board.write(b'PING;\n')
                end = time.monotonic() + .36
                while time.monotonic() < end:
                    if board.readline().strip() == b'I am servokrut':
                        print(name, "I am servokrut")
                        found = True
                        return board
        except (OSError, ValueError) as e:
            print(name, e)
        finally:
            if board is not None and not found:
                board.close()
    print("Плата не найдена. Режим DEMO. Проверьте USB и прошивку, закройте монитор порта и перезапустите программу.")
    return None


def send(board, angles):
    command = f'SERVO|{angles[0]}|{angles[1]};'
    board.write(command.encode('ascii'))
    end = time.monotonic() + .4
    while time.monotonic() < end:
        reply = board.readline().strip()
        if reply == b'OK':
            return
        if reply == b'ERR':
            break
    raise RuntimeError(f'Нет OK для {command}. Проверьте связь и перезапустите программу.')


def step(angles, error, dt, signs):
    result = []
    for a, e, sign, (lo, hi) in zip(angles, error, signs, LIMITS):
        if abs(e) > DEAD:
            a += sign * max(-1, min(1, e)) * GAIN * min(dt, .10)
        result.append(max(lo, min(hi, a)))
    return result


# Чтение камеры и управление
def main():
    title = 'FACE'
    detector = Face()
    cap = cv2.VideoCapture(CAMERA)
    board = log = None
    window = 'ServoKrut'
    try:
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        if not cap.isOpened():
            raise RuntimeError('Камера недоступна. Попробуйте CAMERA = 1.')
        if not DEMO:
            board = connect(PORT)
        demo = board is None
        if board is not None:
            send(board, (90, 90))
        angles = [90., 90.]
        last = (90, 90)
        active = False
        cv2.namedWindow(window)
        raw = None

        if SAVE_CSV:
            name = datetime.now().strftime('face' + '_%Y%m%d_%H%M%S_%f.csv')
            name = Path(__file__).with_name(name)
            log = open(name, 'x', newline='', encoding='utf-8')
            writer = csv.writer(log)
            writer.writerow(['seconds','width','height','x','y','pan_cmd','tilt_cmd','active','demo'])
            print(name)
        start = tick = time.monotonic()
        while True:
            ok, raw = cap.read()
            if not ok:
                raise RuntimeError('Камера перестала отдавать кадры.')
            frame = raw.copy()
            point = detector.detect(frame)
            h, w = frame.shape[:2]
            cx, cy = w//2, h//2
            dx, dy = round(cx*DEAD), round(cy*DEAD)
            cv2.rectangle(frame, (cx-dx, cy-dy), (cx+dx, cy+dy), (110, 240, 140), 1)
            cv2.drawMarker(frame, (cx, cy), (255, 255, 255), cv2.MARKER_CROSS, 16)
            now = time.monotonic()
            dt = now - tick
            if point is not None:
                x, y = point
                cv2.line(frame, (cx, cy), point, (255, 190, 30), 2)
                cv2.circle(frame, point, 6, (0, 255, 255), -1)
                if active and dt >= .05:
                    angles = step(angles, ((x-cx)/cx, (y-cy)/cy), dt, DIRECTIONS)
                    target = tuple(map(round, angles))
                    if board and target != last:
                        send(board, target)
                    last = target
            if dt >= .05 or point is None or not active:
                tick = now
            if log:
                writer.writerow([round(now-start, 4), w, h, *(point or ('', '')),
                                 *last, int(active), int(demo)])
            status = 'FOLLOW' if active else 'PAUSE'
            if point is None:
                status += ' / NO OBJECT'
            lines = [title, ('DEMO ' if demo else '') + status,
                     f'SERVO|{last[0]}|{last[1]};    SPACE: run/pause   H: home   Q: quit']
            for y, label in zip((24, 48, h-12), lines):
                for color, width in [((0, 0, 0), 4), ((255, 255, 255), 1)]:
                    cv2.putText(frame, label, (10, y), cv2.FONT_HERSHEY_SIMPLEX,
                                .55, color, width, cv2.LINE_AA)
            cv2.imshow(window, frame)
            key = cv2.waitKey(1) & 255
            if key in (27, ord('q')) or cv2.getWindowProperty(window, cv2.WND_PROP_VISIBLE) < 1:
                break
            if key == 32:
                active = not active
            if key == ord('h'):
                active = False
                angles, last = [90., 90.], (90, 90)
                if board:
                    send(board, last)
    except (RuntimeError, OSError) as e:
        raise SystemExit(str(e)) from e
    finally:
        if log:
            log.close()
        cap.release()
        if board:
            board.close()
        detector.model.close()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
