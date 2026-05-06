## Codigo empleado
```python
import sys, os, re, math, time
from PyQt5 import QtWidgets, QtCore, QtGui, uic
# Librerías de PyQt para hacer la interfaz gráfica

from PyQt5.QtCore  import Qt, QTimer, QThread, pyqtSignal
# QThread sirve para correr cosas en paralelo (para que no se congele la interfaz)

from PyQt5.QtGui   import QPixmap, QImage, QPainter, QPen, QColor
from PyQt5.QtWidgets import QFileDialog, QMessageBox

# Intento importar la librería del robot
try:
    from xarm.wrapper import XArmAPI
    XARM_AVAILABLE = True
except ImportError:
    # Si no está instalada, se trabaja en modo simulación
    XARM_AVAILABLE = False
    print("xarm-python no instalado. Modo Simulación activo.")

# Intento importar OpenCV para la cámara
try:
    import cv2, numpy as np
    CV2_AVAILABLE = True
except ImportError:
    # Si no está, no se usa la parte de visión
    CV2_AVAILABLE = False
    print("OpenCV no instalado. Visión desactivada.")


class RobotWorker(QThread):

    # Señales para mandar info a la interfaz
    log_sig  = pyqtSignal(str, str)
    prog_sig = pyqtSignal(str, int)
    done_sig = pyqtSignal(str)

    def __init__(self, task, params, arm=None):
        super().__init__()
        self.task = task      # qué tarea va a hacer
        self.params = params  # parámetros de esa tarea
        self.arm = arm        # conexión al robot
        self._stop = False    # para detener el proceso

    def stop(self):
        # sirve para parar el robot si se necesita
        self._stop = True

    def move_robot(self, x, y, z, speed):
        # función base para mover el robot
        if self.arm:
            ret = self.arm.set_position(x=x, y=y, z=z,
                                        roll=180, pitch=0, yaw=0,
                                        speed=speed, wait=True)
            # si hay error intenta recuperarse
            if ret == 1:
                self.arm.clean_error()
                self.arm.set_state(0)
                time.sleep(0.1)
                self.arm.set_position(x=x, y=y, z=z,
                                       roll=180, pitch=0, yaw=0,
                                       speed=speed, wait=True)
        else:
            # si no hay robot, solo simula
            time.sleep(0.02)

    def run(self):
        # aquí se ejecuta la tarea dependiendo del tipo
        try:
            if self.task == 'move_xyz':
                p = self.params
                self.move_robot(p['x'], p['y'], p['z'], p['speed'])
                self.log_sig.emit('manual', f"Movido a X:{p['x']} Y:{p['y']} Z:{p['z']}")

            elif self.task == 'draw_manual_shape':
                self.execute_shape_drawing('figura')

            elif self.task == 'vision_trace':
                self.execute_shape_drawing('camara')

            elif self.task == 'run_gcode':
                self.execute_gcode()

        except Exception as e:
            self.log_sig.emit('all', f"Error Worker: {str(e)}")

    def execute_shape_drawing(self, log_target):
        p = self.params

        # centro de la figura (puede venir manual o de la cámara)
        cx = p.get('ox') if p.get('ox') is not None else p.get('rx')
        cy = p.get('oy') if p.get('oy') is not None else p.get('ry')

        # genera los puntos de la figura
        points = self.generate_points(p['shape'], cx, cy, 40.0)

        # primero sube para no chocar
        self.move_robot(cx, cy, p['z_lift'], p['speed'])

        for i, (px, py) in enumerate(points):
            if self._stop: break

            if i == 0:
                # baja el lápiz en el primer punto
                self.move_robot(px, py, p['z_lift'], p['speed'])
                self.move_robot(px, py, p['z_draw'], p['speed'])
            else:
                # ya dibuja normal
                self.move_robot(px, py, p['z_draw'], p['speed'])

            # actualizar progreso
            self.prog_sig.emit(log_target, int((i+1)/len(points)*100))

        # levanta el lápiz al final
        self.move_robot(px, py, p['z_lift'], p['speed'])
        self.log_sig.emit(log_target, f"Trazado de {p['shape']} finalizado.")

    def execute_gcode(self):
        p = self.params
        lines = p['lines']

        for i, line in enumerate(lines):
            if self._stop: break

            # busca coordenadas en el texto del G-code
            mx = re.search(r'X\s*([-\d.]+)', line, re.I)
            my = re.search(r'Y\s*([-\d.]+)', line, re.I)

            if mx and my:
                tx = float(mx.group(1)) * p['scale'] + p['off_x']
                ty = float(my.group(1)) * p['scale'] + p['off_y']

                # G0 es movimiento sin dibujar
                z_target = p['z_draw'] + (15 if 'G0' in line.upper() else 0)

                self.move_robot(tx, ty, z_target, 60)

            self.prog_sig.emit('gcode', int((i+1)/len(lines)*100))

    def generate_points(self, shape, ox, oy, size):
        pts = []

        if shape == 'triangle':
            h = size * 0.866
            pts = [(ox, oy - h*0.6),
                   (ox + size/2, oy + h*0.3),
                   (ox - size/2, oy + h*0.3),
                   (ox, oy - h*0.6)]

        elif shape == 'square':
            d = size/2
            pts = [(ox-d, oy-d),
                   (ox+d, oy-d),
                   (ox+d, oy+d),
                   (ox-d, oy+d),
                   (ox-d, oy-d)]

        else:
            # círculo usando varios puntos
            for a in range(0, 361, 20):
                rad = math.radians(a)
                pts.append((ox + (size/2)*math.cos(rad),
                            oy + (size/2)*math.sin(rad)))

        return pts

class Lite6MainWindow(QtWidgets.QMainWindow):
    def __init__(self):
        super().__init__()

        # carga la interfaz hecha en Qt Designer
        uic.loadUi(os.path.join(os.path.dirname(__file__), 'lite6_interface.ui'), self)

        self.arm = None
        self.worker = None
        self.cam_thread = None
        self._dets = {}
        self._pos = [300.0, 0.0, 200.0, 180.0, 0.0, 0.0]

        self.init_ui_signals()

        # timer para actualizar la posición del robot
        self.tmr = QTimer()
        self.tmr.timeout.connect(self.update_status)
        self.tmr.start(500)

    def init_ui_signals(self):
        # conecta botones con funciones
        self.btnConnect.clicked.connect(self.connect_robot)
        self.btnEmStop.clicked.connect(self.stop_all)

        self.btnXPos.clicked.connect(lambda: self.jog('x', 1))
        self.btnXNeg.clicked.connect(lambda: self.jog('x', -1))
        self.btnYPos.clicked.connect(lambda: self.jog('y', 1))
        self.btnYNeg.clicked.connect(lambda: self.jog('y', -1))

        self.btnGoTriangle.clicked.connect(lambda: self.draw_manual('triangle'))
        self.btnGoSquare.clicked.connect(lambda: self.draw_manual('square'))
        self.btnGoCircle.clicked.connect(lambda: self.draw_manual('circle'))

        self.btnLoadGcode.clicked.connect(self.load_gcode)
        self.btnGcRun.clicked.connect(self.run_gcode)

        self.btnCamStart.clicked.connect(self.start_camera)

    def connect_robot(self):
        # conecta o desconecta el robot
        if self.arm:
            self.arm.disconnect()
            self.arm = None
            self.lblConnStatus.setText("DESCONECTADO")
        else:
            ip = self.txtIP.text().strip()
            if XARM_AVAILABLE and ip:
                self.arm = XArmAPI(ip)
                self.arm.clean_error()
                self.arm.motion_enable(True)
                self.arm.set_mode(0)
                self.arm.set_state(0)
                self.lblConnStatus.setText("CONECTADO")
            else:
                self.lblConnStatus.setText("MODO SIMULACIÓN")

    def stop_all(self):
        # paro de emergencia
        if self.worker: self.worker.stop()
        if self.arm: self.arm.emergency_stop()

    def update_status(self):
        # actualiza la posición en pantalla
        if self.arm:
            r, p = self.arm.get_position()
            if r == 0:
                self._pos = list(p)
                self.lblCurX.setText(f"{p[0]:.1f}")
                self.lblCurY.setText(f"{p[1]:.1f}")
                self.lblCurZ.setText(f"{p[2]:.1f}")


class CameraThread(QThread):
    frame_ready = pyqtSignal(QImage)
    detection_ready = pyqtSignal(dict)

    def __init__(self, s):
        super().__init__()
        self.s = s
        self.run_flag = True

    def stop(self):
        self.run_flag = False

    def run(self):
        cap = cv2.VideoCapture(self.s)

        while self.run_flag:
            ret, frame = cap.read()
            if not ret: break

            # procesamiento básico de imagen
            frame = cv2.resize(frame, (640, 480))
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            blur = cv2.GaussianBlur(gray, (5,5), 0)

            _, th = cv2.threshold(blur, 0, 255,
                                  cv2.THRESH_BINARY_INV + cv2.THRESH_OTSU)

            cnts, _ = cv2.findContours(th, cv2.RETR_EXTERNAL,
                                       cv2.CHAIN_APPROX_SIMPLE)

            dets = {}

            for c in cnts:
                if cv2.contourArea(c) < 1500: continue

                approx = cv2.approxPolyDP(c, 0.04 * cv2.arcLength(c, True), True)

                M = cv2.moments(c)
                if M["m00"] == 0: continue

                cx = int(M["m10"]/M["m00"])
                cy = int(M["m01"]/M["m00"])

                shape = "circle"
                if len(approx) == 3: shape = "triangle"
                elif len(approx) == 4: shape = "square"

                dets[shape] = (cx, cy)

                cv2.drawContours(frame, [approx], -1, (0,255,0), 2)

            self.detection_ready.emit(dets)

            rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
            qi = QImage(rgb.data, 640, 480, 640*3, QImage.Format_RGB888)
            self.frame_ready.emit(qi.scaled(580, 420, Qt.KeepAspectRatio))

            self.msleep(33)

        cap.release()

if __name__ == '__main__':
    app = QtWidgets.QApplication(sys.argv)
    win = Lite6MainWindow()
    win.show()
    sys.exit(app.exec_())
```